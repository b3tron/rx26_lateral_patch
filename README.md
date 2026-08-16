# ArduRover 4.6.3 — Lateral GUIDED patch for OmniX

Adds lateral (sway) output to GUIDED mode on omnidirectional Rover frames, so a
fully-actuated vessel can **navigate to a position while holding an independent
heading** — i.e. crab — instead of turning to face wherever it is going.

**Base:** `Rover-4.6.3`, commit `3fc7011a7d3dc047cbb17d8bd98ee94577d144c6`
**Build:** verified — `./waf configure --board sitl && ./waf rover` succeeds
**Applies cleanly:** `git apply --check` against a pristine 4.6.3 checkout

---

## What's in here

| Path | What it is |
|---|---|
| `CHANGE_REPORT.md` | **Start here.** All 44 hunks with original 4.6.3 code, patched code, and why each change exists. |
| `ardurover-4.6.3-lateral-guided.patch` | Unified diff. 14 files, +510 / −14. |
| `original/` | The 14 touched files, pristine from tag `Rover-4.6.3`. |
| `patched/` | The same 14 files after the patch. Diff these against `original/` in any tool you like. |
| `apply_lateral_patch.py` | Regenerates the patch from a clean tree (stages F1–F8, F10). Every edit asserts its anchor matched exactly once, so it fails loudly on source drift rather than silently mis-patching. |
| `apply_lateral_patch_f9.py` | Stage 2 — the independent-yaw plumbing (F9). Run after stage 1. |
| `make_report.py` | Regenerates `CHANGE_REPORT.md` from `original/` + `patched/`. |

## Applying it

```bash
git clone --depth 1 --branch Rover-4.6.3 https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git submodule update --init --recursive
git apply /path/to/ardurover-4.6.3-lateral-guided.patch
./waf configure --board sitl && ./waf rover
```

Or regenerate from source, which is preferable if you have local changes:

```bash
python3 apply_lateral_patch.py && python3 apply_lateral_patch_f9.py
```

Build deps that were missing in a bare container, for reference:
`empy==3.3.4` (source install — the wheel build fails on modern setuptools),
`pexpect`, `future`, and the `modules/DroneCAN` submodule.

## The eleven targets

| ID | Change | Why it matters |
|---|---|---|
| F1 | `AR_AttitudeControl::get_lateral_speed()` | Body-frame sway measurement. **No GPS fallback** — the forward version's fallback assumes zero sway, which is the one assumption that is false while crabbing. |
| F2 | `AR_AttitudeControl::get_lateral_out_speed()` | Closes the loop from desired sway speed to motor output. Own feed-forward pair, because sway drag ≫ surge drag. |
| F3 | `AR_PosControl` exposes `_desired_lat_speed` | **The core change.** The value was already computed and discarded. It has already been through `AC_Avoid::adjust_velocity()`, so capturing it inherits fence + proximity protection. |
| F4 | Gate the minimum-turn-speed floor | A non-holonomic concept. Left in, it injects phantom forward creep on a pure-sway command. |
| F5 | Turn rate from yaw error, not path curvature | Otherwise the same lateral demand is served twice — crab *and* rotate — and overshoots. |
| F6 | Suppress pivot turns while crabbing | **Blocker.** `have_skid_steering()` is true for omni frames, and a large heading error is the *intended* state under independent yaw, so the vehicle would pivot-and-spin instead of translating. |
| F7 | Relay through `AR_WPNav` | Plumbing; also zeroes sway inside the pivot branch. |
| F8 | `Mode::calc_lateral()` | Vehicle-layer consumer, mirroring `calc_throttle()`. |
| F9 | Independent yaw target | Largest item. In stock 4.6.3, position and yaw targets are **mutually exclusive by construction**. Adds a combined setter, mode state, and a staleness timeout. |
| F10a | Clear latched `_lateral` | **Safety.** Fence breach / RC loss / battery failsafe all switch to HOLD *while armed*, and nothing cleared `_lateral` — a crabbing vehicle would keep crabbing forever. Fixed in three places. |
| F10b | `MOT_LAT_SLEW` | `MOT_SLEWRATE` covers throttle only; lateral could step full-scale in one loop. |

## New parameters

All confirmed present in the built binary.

| Parameter | Default | Notes |
|---|---|---|
| `PSC_LAT_ENABLE` | `0` | **Master enable. Off by default** — the patch is inert until you set this. |
| `PSC_LAT_TIMEOUT` | `2.0` s | Stale yaw target is discarded, reverting to path-tangent heading. |
| `ATC_LAT_P/I/D/FF/IMAX/FLTT/…` | P 0.20, I 0.20 | Lateral speed PID (standard `AC_PID` subgroup). |
| `ATC_LAT_CRZ_SPD` | `0.0` | Sway speed achieved at `ATC_LAT_CRZ_OUT`. **Measure this.** |
| `ATC_LAT_CRZ_OUT` | `0.0` | Output that achieves it. Both zero → feed-forward disabled, PID only. |
| `ATC_LAT_SPD_MAX` | `0.0` | Sway speed ceiling. Zero = no limit. Set from your measured envelope. |
| `MOT_LAT_SLEW` | `200` %/s | Lateral slew limit. |

Also relevant, not added by this patch: `FRAME_TYPE=2` (OmniX), and `GUID_OPTIONS`
bit 6 (=64) which selects S-curve navigation. Default `GUID_OPTIONS=0` uses
`set_desired_location_expect_fast_update()`, whose own comment says it does not
support object avoidance. **Test both** — it decides whether OA is live in Guided.

## Behaviour when disabled

With `PSC_LAT_ENABLE=0` (the default) the patch is a no-op:
`AR_PosControl::get_lateral_enabled()` returns false, `_desired_lat_speed` stays
zero, the turn-speed floor and lat-accel turn rate behave exactly as in stock
4.6.3, pivots are re-enabled, and `Mode::calc_lateral()` commands zero. The only
unconditional changes are the three safety clears (F10a) and the lateral slew
limit (F10b), all of which are strictly protective.

## Before you put this on the water

1. **SITL first, and confirm the bugs exist before fixing them.** Command lateral
   in GUIDED, trip a fence breach, and verify stock 4.6.3 keeps strafing. If it
   doesn't, my reading of the failsafe path was wrong and I'd want to know.
2. **Confirm the pivot blocker (F6)** the same way — stock behaviour should be
   spin-in-place, patched should be translate.
3. **Measure `ATC_LAT_CRZ_SPD` / `ATC_LAT_CRZ_OUT`** before trusting any tuning.
   Bollard-pull and coast-down in both surge and sway.
4. **`AVOID_ENABLE` gives zero sway protection** in the non-WP Guided submodes —
   `AC_Avoid::adjust_speed()` synthesises its velocity vector from heading alone
   and returns a scalar length, so sway is unrepresentable on input and discarded
   on output. This patch therefore only enables lateral in `SubMode::WP`, which is
   the only path that runs `AR_PosControl` and hence `adjust_velocity()`.

## Not verified here

- **No SITL run.** The patch compiles and links; it has not been flown, even in
  simulation. Nothing about the runtime behaviour of F4, F5, F6 or F9 is confirmed.
- The claim that stock 4.6.3 latches `_lateral` through a failsafe (F10a) and that
  pivots defeat crabbing (F6) are both **traced through source, not observed**.
- Not audited for interaction with: sailboat code, balance-bot pitch control,
  `AP_Follow`, `ModeDock` (which drives `AR_PosControl` directly and may want the
  same treatment), or scripting bindings.

## Upstreaming

[ArduPilot issue #9352](https://github.com/ArduPilot/ardupilot/issues/9352) proposes
exactly this architecture — lateral speed controller in `AR_AttitudeControl`,
`AR_WPNav` emitting lateral, vehicle code passing it to motors. Open since
September 2018 with no PRs or branches. Worth a draft PR early to get maintainer
input on `PSC_LAT_ENABLE` semantics before building further on it.
