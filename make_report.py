#!/usr/bin/env python3
"""
Build CHANGE_REPORT.md from the original/ and patched/ trees.

Each hunk is rendered as ORIGINAL vs NEW with the surrounding context, so the
report can be reviewed without the ardupilot tree present.
"""
from __future__ import annotations

import difflib
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ORIG = ROOT / "original"
PATCHED = ROOT / "patched"

# Which spec target each file/hunk belongs to, keyed by a marker that appears
# in the added lines. First match wins.
TARGETS = [
    ("get_lateral_speed",              "F1", "Body-frame lateral speed measurement"),
    ("AR_ATTCONTROL_LAT_SPEED_P",      "F2", "Lateral speed controller"),
    ("get_lateral_out_speed",          "F2", "Lateral speed controller"),
    ("_lateral_speed_pid",             "F2", "Lateral speed controller"),
    ("_lat_cruise_speed",              "F2", "Lateral speed controller"),
    ("_LAT_CRZ_SPD",                   "F2", "Lateral speed controller"),
    ("get_steer_rate_max_rads",        "F5", "Turn rate from yaw error"),
    ("_LAT_TIMEOUT",                   "F9", "Independent yaw target"),
    ("_LAT_ENABLE",                    "F3", "Expose lateral speed from the position controller"),
    ("_desired_lat_speed",             "F3", "Expose lateral speed from the position controller"),
    ("lateral_active",                 "F4", "Gate the non-holonomic turn-speed floor"),
    ("get_turn_rate_from_heading",     "F5", "Turn rate from yaw error"),
    ("pivot_possible",                 "F6", "Suppress pivot turns while crabbing"),
    ("_pivot",                         "F6", "Suppress pivot turns while crabbing"),
    ("get_lat_speed",                  "F7", "Relay lateral speed through AR_WPNav"),
    ("calc_lateral",                   "F8", "Consume lateral in the vehicle layer"),
    ("set_desired_location_and_yaw",   "F9", "Independent yaw target"),
    ("update_lateral_and_yaw_target",  "F9", "Independent yaw target"),
    ("_have_yaw_target",               "F9", "Independent yaw target"),
    ("clear_desired_yaw",              "F9", "Independent yaw target"),
    ("set_lateral(0",                  "F10a", "Clear latched lateral output"),
    ("_lateral = 0.0f",                "F10a", "Clear latched lateral output"),
    ("slew_limit_lateral",             "F10b", "Slew-limit the lateral output"),
    ("_lat_slew_rate",                 "F10b", "Slew-limit the lateral output"),
    ("_lateral_prev",                  "F10b", "Slew-limit the lateral output"),
    ("LAT_SLEW",                       "F10b", "Slew-limit the lateral output"),
]

WHY = {
    "F1": "A speed controller needs a measurement. `get_forward_speed()` exists; its sway "
          "analogue does not. Critically this one has **no GPS fallback**: the forward "
          "version falls back to GPS ground speed *assuming the whole vector lies along the "
          "nose*, which is precisely the assumption that is false while crabbing. Returning "
          "`false` lets the caller drop to forward-only, which is the safe failure.",
    "F2": "`set_lateral()` takes a -100..100 *output*, not a speed. Something has to close "
          "the loop. Cloned from `get_throttle_out_speed()` with its own feed-forward pair, "
          "because sway drag on a hull is several times surge drag — the same output "
          "produces far less speed, so the throttle feed-forward gain is wrong by a large "
          "factor.",
    "F3": "**The core change.** `AR_PosControl::update()` already rotates its velocity target "
          "into the body frame, takes the forward component, and throws the lateral one "
          "away. That discarded value has already been speed-limited and passed through "
          "`AC_Avoid::adjust_velocity()` — full 2D fence and proximity correction. Capturing "
          "it is what gives lateral motion the same protection the forward axis has.",
    "F4": "The minimum-turn-speed floor is a **non-holonomic** concept: the slowest you can "
          "go and still round a corner of radius `_turn_radius`. While crabbing, forward "
          "speed is legitimately near zero and there is no corner. Left in place, it forces "
          "phantom forward creep on a pure-sway command.",
    "F5": "Turn rate was derived from `accel_target_FR.y`, the path-follower's cross-axis "
          "demand. If that same lateral demand is now served by *translation*, consuming it "
          "as a turn rate too applies the correction twice — the vehicle crabs **and** "
          "rotates to fix one error, then overshoots.",
    "F6": "**The blocker that silently destroys crabbing.** `have_skid_steering()` returns "
          "true for omni frames, so pivots are enabled by default on exactly the vehicles "
          "that want to crab. `AR_PivotTurn` activates whenever heading error exceeds "
          "`PIVOT_ANGLE` — and under an independent yaw target a large heading error against "
          "the path bearing is the *normal, intended* state. Left enabled, the vehicle enters "
          "a pivot nearly every iteration, zeroes its speed and spins in place. It presents "
          "as a controller tuning problem and is not one.",
    "F7": "Plumbing: `AR_WPNav` wraps `AR_PosControl` and is what the vehicle layer talks to, "
          "so the new output has to be relayed. Also zeroed inside the pivot branch so a "
          "suppressed-then-reactivated pivot cannot leak a stale sway command into a "
          "stationary rotation.",
    "F8": "The vehicle-layer consumer, mirroring `calc_throttle()`. Called from "
          "`navigate_to_waypoint()` right beside it, and for the same documented reason: "
          "avoidance already acted inside the position controller, which is the only place "
          "that can see the lateral component at all.",
    "F9": "**The largest item, and a genuinely new control path.** In stock 4.6.3 a position "
          "target and a yaw target are mutually exclusive: `packet.yaw` is parsed into "
          "`target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every "
          "yaw consumer sits in a later `else if` that a position target can never reach. "
          "Adds a combined setter, mode state, and a staleness timeout so a stalled companion "
          "computer cannot leave the vehicle crabbing on a frozen heading.",
    "F10a": "**The safety bug.** `_lateral` is a persistent member and, before autonomous "
            "modes could command it, the *only* thing that ever reset it was "
            "`ModeManual::_exit()`. `ModeGuided` has no `_exit()`, `ModeHold::update()` never "
            "touches lateral, and `AP_MotorsUGV::output()` zeroes `_throttle` on soft-disarm "
            "but not `_lateral`. Fence breach, RC/battery/GCS failsafe and crash check all "
            "switch to HOLD **while armed** — so a crabbing vehicle would keep crabbing "
            "indefinitely after the failsafe fired. Fixed in three places for defence in depth.",
    "F10b": "`MOT_SLEWRATE` is applied inside `slew_limit_throttle()` to `_throttle` only, so "
            "lateral was unrated and could step full-scale in one iteration.",
}


# Per-file marker rules. A hunk can legitimately belong to more than one target
# (e.g. ModeGuided::_exit() serves both F9 and F10a), so all matches are kept.
FILE_RULES = {
    "Rover/GCS_Mavlink.cpp":      [("set_desired_location_and_yaw", "F9"), ("clear_desired_yaw", "F9")],
    "Rover/Rover.cpp":            [("pivot_possible", "F6")],
    "Rover/mode.cpp":             [("calc_lateral", "F8")],
    "Rover/mode.h":               [("calc_lateral", "F8"),
                                   ("set_desired_location_and_yaw", "F9"),
                                   ("clear_desired_yaw", "F9"),
                                   ("update_lateral_and_yaw_target", "F9"),
                                   ("_have_yaw_target", "F9"),
                                   ("_exit() override", "F9")],
    "Rover/mode_guided.cpp":      [("set_lateral(0", "F10a"),
                                   ("update_lateral_and_yaw_target", "F9"),
                                   ("set_desired_location_and_yaw", "F9"),
                                   ("_have_yaw_target", "F9")],
    "Rover/mode_hold.cpp":        [("set_lateral(0", "F10a")],
    "libraries/APM_Control/AR_AttitudeControl.cpp": [("get_lateral_speed", "F1"),
                                                     ("get_lateral_out_speed", "F2"),
                                                     ("AR_ATTCONTROL_LAT_SPEED_P", "F2"),
                                                     ("_lateral_speed_pid", "F2"),
                                                     ("_LAT_CRZ_SPD", "F2")],
    "libraries/APM_Control/AR_AttitudeControl.h":   [("get_lateral_speed", "F1"),
                                                     ("get_steer_rate_max_rads", "F5"),
                                                     ("get_lateral_out_speed", "F2"),
                                                     ("_lateral_speed_pid", "F2"),
                                                     ("_lat_cruise_speed", "F2"),
                                                     ("_desired_lat_speed", "F2"),
                                                     ("_lateral_speed_pid_info", "F2")],
    "libraries/APM_Control/AR_PosControl.cpp":      [("_LAT_TIMEOUT", "F9"),
                                                     ("get_turn_rate_from_heading", "F5"),
                                                     ("lateral_active && !stopping", "F3"),
                                                     ("!stopping && !lateral_active", "F4"),
                                                     ("_LAT_ENABLE", "F3"),
                                                     ("_desired_lat_speed = 0.0f", "F3")],
    "libraries/APM_Control/AR_PosControl.h":        [("get_yaw_timeout", "F9"),
                                                     ("_lat_yaw_timeout", "F9"),
                                                     ("set_target_yaw_rad", "F9"),
                                                     ("_target_yaw_rad", "F9"),
                                                     ("get_desired_lat_speed", "F3"),
                                                     ("_desired_lat_speed", "F3"),
                                                     ("_lat_enable_param", "F3")],
    "libraries/AR_Motors/AP_MotorsUGV.cpp":         [("_lateral = 0.0f", "F10a"),
                                                     ("slew_limit_lateral", "F10b"),
                                                     ("LAT_SLEW", "F10b")],
    "libraries/AR_Motors/AP_MotorsUGV.h":           [("slew_limit_lateral", "F10b"),
                                                     ("_lat_slew_rate", "F10b"),
                                                     ("_lateral_prev", "F10b")],
    "libraries/AR_WPNav/AR_WPNav.cpp":              [("_pivot.active", "F6"),
                                                     ("_desired_lat_speed = 0.0f", "F6"),
                                                     ("get_desired_lat_speed", "F7")],
    "libraries/AR_WPNav/AR_WPNav.h":                [("set_lateral_enabled", "F7"),
                                                     ("get_lat_speed", "F7"),
                                                     ("_desired_lat_speed", "F7")],
}

TITLES = {
    "F1": "Body-frame lateral speed measurement",
    "F2": "Lateral speed controller",
    "F3": "Expose lateral speed from the position controller",
    "F4": "Gate the non-holonomic turn-speed floor",
    "F5": "Turn rate from yaw error",
    "F6": "Suppress pivot turns while crabbing",
    "F7": "Relay lateral speed through AR_WPNav",
    "F8": "Consume lateral in the vehicle layer",
    "F9": "Independent yaw target",
    "F10a": "Clear latched lateral output",
    "F10b": "Slew-limit the lateral output",
}


def classify(added_lines, relpath):
    blob = chr(10).join(added_lines)
    hits = []
    for marker, tid in FILE_RULES.get(relpath, []):
        if marker in blob and tid not in hits:
            hits.append(tid)
    if not hits:
        return "—", "supporting change"
    tid = "+".join(hits)
    title = " / ".join(TITLES[t] for t in hits)
    return tid, title


def render_hunk(a, b, i1, i2, j1, j2, ctx=3):
    """Render one changed region with context."""
    a_start = max(0, i1 - ctx)
    a_end = min(len(a), i2 + ctx)
    b_start = max(0, j1 - ctx)
    b_end = min(len(b), j2 + ctx)
    orig = a[a_start:a_end]
    new = b[b_start:b_end]
    return (a_start + 1, orig), (b_start + 1, new)


def main():
    files = sorted(p.relative_to(ORIG) for p in ORIG.rglob("*") if p.is_file())

    out = []
    w = out.append

    w("# ArduRover 4.6.3 — Lateral GUIDED Patch: Change Report\n")
    w("**Base:** `Rover-4.6.3`, commit `3fc7011a7d3dc047cbb17d8bd98ee94577d144c6` "
      "(tagged Rover/Plane/Tracker 4.6.3, 4 Nov 2025)  ")
    w("**Build status:** `./waf configure --board sitl && ./waf rover` — "
      "**succeeds**, `bin/ardurover` 3,832,817 B text  ")
    w("**Patch applies cleanly to a pristine 4.6.3 checkout** "
      "(`git apply --check` verified)\n")
    w("> Everything in this report was verified against the actual 4.6.3 tree, not "
      "`master`. That distinction mattered: in 4.6.3 the MAVLink handler lives in "
      "`Rover/GCS_Mavlink.cpp` (renamed to `GCS_MAVLink_Rover.cpp` later), and its guided "
      "target dispatch is an `if / else if` chain rather than the early-`return` form "
      "`master` uses. Line numbers throughout are 4.6.3's.\n")

    # --- summary table -----------------------------------------------------
    w("## Files changed\n")
    w("| File | Lines | Targets |")
    w("|---|---|---|")
    per_file = {}
    for rel in files:
        a = (ORIG / rel).read_text().splitlines()
        b = (PATCHED / rel).read_text().splitlines()
        sm = difflib.SequenceMatcher(None, a, b, autojunk=False)
        hunks = []
        tids = []
        for tag, i1, i2, j1, j2 in sm.get_opcodes():
            if tag == "equal":
                continue
            tid, title = classify(b[j1:j2], str(rel).replace("\\", "/"))
            tids.append(tid)
            hunks.append((tag, i1, i2, j1, j2, tid, title))
        per_file[str(rel)] = (a, b, hunks)
        seen = []
        for t in tids:
            if t not in seen:
                seen.append(t)
        w(f"| `{rel}` | {len(a)} → {len(b)} | {', '.join(seen)} |")
    w("")

    # --- target index ------------------------------------------------------
    w("## Targets\n")
    w("| ID | What | Severity |")
    w("|---|---|---|")
    sev = {
        "F1": "required", "F2": "required", "F3": "required — the core change",
        "F4": "required — silent misbehaviour if omitted",
        "F5": "required — silent misbehaviour if omitted",
        "F6": "**blocker** — crabbing does not work at all without it",
        "F7": "required", "F8": "required",
        "F9": "large — new control path",
        "F10a": "**safety** — runaway strafe on failsafe without it",
        "F10b": "safety",
    }
    titles = TITLES
    for tid in ["F1", "F2", "F3", "F4", "F5", "F6", "F7", "F8", "F9", "F10a", "F10b"]:
        w(f"| **{tid}** | {titles.get(tid, '')} | {sev.get(tid, '')} |")
    w("")

    # --- per-file detail ---------------------------------------------------
    w("---\n")
    w("## Change detail\n")
    for rel in files:
        a, b, hunks = per_file[str(rel)]
        if not hunks:
            continue
        w(f"### `{rel}`\n")
        for n, (tag, i1, i2, j1, j2, tid, title) in enumerate(hunks, 1):
            (ao, orig), (bo, new) = render_hunk(a, b, i1, i2, j1, j2)
            w(f"#### {rel.name} — change {n} of {len(hunks)} · **{tid}** · {title}\n")
            if tid in WHY:
                w(f"{WHY[tid]}\n")
            if tag == "insert":
                w(f"**ORIGINAL** (4.6.3, at line {i1 if i1 else 1}) — nothing here; "
                  f"{j2-j1} lines inserted after:\n")
            else:
                w(f"**ORIGINAL** (4.6.3, lines {ao}–{ao+len(orig)-1}):\n")
            w("```cpp")
            for k, line in enumerate(orig):
                w(line)
            w("```\n")
            w(f"**PATCHED** (lines {bo}–{bo+len(new)-1}):\n")
            w("```cpp")
            for line in new:
                w(line)
            w("```\n")
        w("---\n")

    text = "\n".join(out)
    (ROOT / "CHANGE_REPORT.md").write_text(text)
    print("wrote CHANGE_REPORT.md ({} bytes)".format(len(text)))


if __name__ == "__main__":
    main()
