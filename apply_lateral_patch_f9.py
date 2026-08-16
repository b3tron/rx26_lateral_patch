#!/usr/bin/env python3
"""F9 — independent yaw target plumbing. Run after apply_lateral_patch.py."""
import sys
from pathlib import Path

EDITS = []


def edit(path, anchor, replacement, label):
    EDITS.append((path, anchor, replacement, label))


# --- ModeGuided: public API ------------------------------------------------
edit("Rover/mode.h",
     """    // get or set desired location
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    bool set_desired_location(const Location &destination, Location next_destination = Location()) override WARN_IF_UNUSED;

    // set desired heading and speed
    void set_desired_heading_and_speed(float yaw_angle_cd, float target_speed);""",
     """    // get or set desired location
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    bool set_desired_location(const Location &destination, Location next_destination = Location()) override WARN_IF_UNUSED;

    // set desired location AND an independent absolute yaw target.
    //
    // This is the pairing that makes crabbing useful: the vehicle navigates to
    // `destination` while holding heading `yaw_cd`, so where it POINTS is
    // decoupled from where it is GOING.  Only meaningful on omni frames with
    // PSC_LAT_ENABLE set; on other frames the yaw target is ignored and this
    // behaves exactly like set_desired_location().
    //
    // The yaw target is deliberately stale-checked (see PSC_LAT_TIMEOUT): a
    // companion computer that stops publishing must not leave the vehicle
    // crabbing on a frozen heading forever.
    bool set_desired_location_and_yaw(const Location &destination, float yaw_cd) WARN_IF_UNUSED;

    // clear any independent yaw target, reverting to path-tangent heading
    void clear_desired_yaw();

    // set desired heading and speed
    void set_desired_heading_and_speed(float yaw_angle_cd, float target_speed);""",
     "F9 Rover/mode.h: set_desired_location_and_yaw + clear_desired_yaw")

edit("Rover/mode.h",
     """    bool _enter() override;

    // returns true if GUID_OPTIONS bit set to use scurve navigation instead of position controller input shaping
    // scurves provide path planning and object avoidance but cannot handle fast updates to the destination (for fast updates use position controller input shaping)
    bool use_scurves_for_navigation() const;""",
     """    bool _enter() override;
    void _exit() override;

    // returns true if GUID_OPTIONS bit set to use scurve navigation instead of position controller input shaping
    // scurves provide path planning and object avoidance but cannot handle fast updates to the destination (for fast updates use position controller input shaping)
    bool use_scurves_for_navigation() const;

    // push the independent yaw target (or its absence) down to the navigation
    // library.  Handles the staleness timeout.  Called once per iteration from
    // update() before navigate_to_waypoint().
    void update_lateral_and_yaw_target();""",
     "F9 Rover/mode.h: _exit + update_lateral_and_yaw_target")

edit("Rover/mode.h",
     """    float _desired_speed;       // desired speed used only in HeadingAndSpeed submode

    // direct steering and throttle control""",
     """    float _desired_speed;       // desired speed used only in HeadingAndSpeed submode

    // independent yaw target (used with lateral/sway control on omni frames)
    bool _have_yaw_target;      // true if _guided_yaw_cd holds a caller-supplied absolute yaw target
    uint32_t _yaw_target_ms;    // system time _guided_yaw_cd was last set (used for timeout)
    float _guided_yaw_cd;       // absolute yaw target in centi-degrees (0 = north, positive clockwise)

    // direct steering and throttle control""",
     "F9 Rover/mode.h: yaw target state")

# --- ModeGuided: implementation -------------------------------------------
edit("Rover/mode_guided.cpp",
     """void ModeGuided::update()
{
    switch (_guided_mode) {
        case SubMode::WP:
        {""",
     """// clear lateral output on exit from Guided.
//
// _lateral is a persistent member of AP_MotorsUGV and, before autonomous modes
// could command it, the only thing that ever reset it was ModeManual::_exit().
// Guided can now command it, so Guided must clear it.  This is the
// mode-specific half of the fix; AP_MotorsUGV::output() carries the
// mode-agnostic backstop for the case where the vehicle is disarmed, and
// ModeHold::update() covers the failsafe fallback mode.
void ModeGuided::_exit()
{
    g2.motors.set_lateral(0.0f);
    g2.wp_nav.clear_target_yaw();
    g2.wp_nav.set_lateral_enabled(false);
    _have_yaw_target = false;
}

// push the independent yaw target (or its absence) to the navigation library
void ModeGuided::update_lateral_and_yaw_target()
{
    // Lateral control requires an omni frame.  Everything below is a no-op on
    // other frames, but check explicitly so the intent is legible.
    if (!g2.motors.is_omni()) {
        g2.wp_nav.set_lateral_enabled(false);
        g2.wp_nav.clear_target_yaw();
        return;
    }

    // Expire a stale yaw target.
    //
    // Without this, a companion computer that crashes or loses its link leaves
    // the vehicle crabbing on a frozen heading indefinitely -- the vehicle
    // would still reach its waypoint, but pointing the wrong way and using the
    // slow axis to get there.  On timeout we revert to path-tangent heading,
    // which is the pre-existing, well-tested behaviour.
    const uint32_t timeout_ms = (uint32_t)(g2.pos_control.get_yaw_timeout() * 1000.0f);
    if (_have_yaw_target && (timeout_ms > 0) && ((AP_HAL::millis() - _yaw_target_ms) > timeout_ms)) {
        _have_yaw_target = false;
        gcs().send_text(MAV_SEVERITY_WARNING, "Guided: yaw target stale, reverting to track heading");
    }

    if (_have_yaw_target) {
        g2.wp_nav.set_lateral_enabled(true);
        g2.wp_nav.set_target_yaw_rad(radians(_guided_yaw_cd * 0.01f));
    } else {
        g2.wp_nav.set_lateral_enabled(false);
        g2.wp_nav.clear_target_yaw();
    }
}

void ModeGuided::update()
{
    // resolve the independent yaw target before navigating
    update_lateral_and_yaw_target();

    switch (_guided_mode) {
        case SubMode::WP:
        {""",
     "F9 Rover/mode_guided.cpp: _exit + yaw target resolution")

edit("Rover/mode_guided.cpp",
     """bool ModeGuided::_enter()
{""",
     """// set desired location and an independent absolute yaw target
bool ModeGuided::set_desired_location_and_yaw(const Location &destination, float yaw_cd)
{
    if (!set_desired_location(destination)) {
        return false;
    }
    _guided_yaw_cd = wrap_360_cd(yaw_cd);
    _yaw_target_ms = AP_HAL::millis();
    _have_yaw_target = true;
    return true;
}

// clear any independent yaw target, reverting to path-tangent heading
void ModeGuided::clear_desired_yaw()
{
    _have_yaw_target = false;
}

bool ModeGuided::_enter()
{
    // a fresh entry to Guided must not inherit a yaw target from a previous one
    _have_yaw_target = false;
""",
     "F9 Rover/mode_guided.cpp: implement the setter and clear-on-enter")

# --- AR_PosControl: the timeout parameter lives with the feature ------------
edit("libraries/APM_Control/AR_PosControl.h",
     """    void set_target_yaw_rad(float yaw_rad) { _target_yaw_rad = yaw_rad; _have_yaw_target = true; }
    void clear_target_yaw() { _have_yaw_target = false; }
    bool have_target_yaw() const { return _have_yaw_target; }""",
     """    void set_target_yaw_rad(float yaw_rad) { _target_yaw_rad = yaw_rad; _have_yaw_target = true; }
    void clear_target_yaw() { _have_yaw_target = false; }
    bool have_target_yaw() const { return _have_yaw_target; }

    // seconds after which an un-refreshed yaw target is discarded (PSC_LAT_TIMEOUT)
    float get_yaw_timeout() const { return _lat_yaw_timeout; }""",
     "F9 AR_PosControl.h: yaw timeout accessor")

edit("libraries/APM_Control/AR_PosControl.h",
     """    AP_Int8 _lat_enable_param;      // PSC_LAT_ENABLE: master enable for lateral output""",
     """    AP_Int8 _lat_enable_param;      // PSC_LAT_ENABLE: master enable for lateral output
    AP_Float _lat_yaw_timeout;      // PSC_LAT_TIMEOUT: seconds before a stale yaw target is discarded""",
     "F9 AR_PosControl.h: timeout member")

edit("libraries/APM_Control/AR_PosControl.cpp",
     """    AP_GROUPINFO("_LAT_ENABLE", 3, AR_PosControl, _lat_enable_param, 0),""",
     """    AP_GROUPINFO("_LAT_ENABLE", 3, AR_PosControl, _lat_enable_param, 0),

    // @Param: _LAT_TIMEOUT
    // @DisplayName: Lateral control yaw target timeout
    // @Description: Seconds after which an independent yaw target that has not been refreshed is discarded, reverting the vehicle to path-tangent heading. Prevents a stalled companion computer from leaving the vehicle crabbing on a frozen heading. Zero disables the timeout, which is not recommended.
    // @Units: s
    // @Range: 0 30
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("_LAT_TIMEOUT", 4, AR_PosControl, _lat_yaw_timeout, 2.0f),""",
     "F9 AR_PosControl.cpp: PSC_LAT_TIMEOUT parameter")

# --- MAVLink: consume yaw alongside a position target ----------------------
_MAV_OLD_GLOBAL = """    // set guided mode targets
    if (!pos_ignore) {
        // consume position target
        if (!rover.mode_guided.set_desired_location(target_loc)) {
            // GCS will just need to look at desired location
            // outputs to see if it having an effect.
        }
    } else if (!vel_ignore && acc_ignore && yaw_ignore && yaw_rate_ignore) {"""

_MAV_NEW_GLOBAL = """    // set guided mode targets
    if (!pos_ignore) {
        // consume position target, and an accompanying yaw target if one was supplied.
        //
        // Previously a position target consumed the position ONLY: the yaw
        // field was parsed above and then discarded, because every yaw consumer
        // sat in a later branch of this chain that a position target could
        // never reach.  Position and yaw were mutually exclusive by
        // construction.
        //
        // Vehicles that can translate laterally can honour both at once -- go
        // there, point that way -- so when yaw is supplied alongside a position
        // it is now passed through.  Frames that cannot strafe ignore the yaw
        // target downstream, preserving previous behaviour.
        if (!yaw_ignore) {
            if (!rover.mode_guided.set_desired_location_and_yaw(target_loc, target_yaw_cd)) {
                // GCS will just need to look at desired location
                // outputs to see if it having an effect.
            }
        } else {
            rover.mode_guided.clear_desired_yaw();
            if (!rover.mode_guided.set_desired_location(target_loc)) {
                // GCS will just need to look at desired location
                // outputs to see if it having an effect.
            }
        }
    } else if (!vel_ignore && acc_ignore && yaw_ignore && yaw_rate_ignore) {"""

# The LOCAL_NED handler carries the same logic with a differently-worded comment.
_MAV_OLD_LOCAL = _MAV_OLD_GLOBAL.replace(
    "            // GCS will just need to look at desired location\n            // outputs to see if it having an effect.",
    "            // GCS will need to monitor desired location to\n            // see if they are having an effect.")
_MAV_NEW_LOCAL = _MAV_NEW_GLOBAL.replace(
    "                // GCS will just need to look at desired location\n                // outputs to see if it having an effect.",
    "                // GCS will need to monitor desired location to\n                // see if they are having an effect.")


def _apply_mavlink(root):
    """SET_POSITION_TARGET_GLOBAL_INT and _LOCAL_NED carry the same logic with
    different comment wording; patch both."""
    p = root / "Rover/GCS_Mavlink.cpp"
    text = p.read_text()
    for old, new, which in ((_MAV_OLD_GLOBAL, _MAV_NEW_GLOBAL, "GLOBAL_INT"),
                            (_MAV_OLD_LOCAL, _MAV_NEW_LOCAL, "LOCAL_NED")):
        if text.count(old) != 1:
            return f"{which} block matched {text.count(old)} times, expected 1"
        text = text.replace(old, new, 1)
    p.write_text(text)
    return None


def main():
    root = Path(".").resolve()
    if not (root / "Rover" / "Rover.cpp").exists():
        print("ERROR: run from the ardupilot repo root", file=sys.stderr)
        return 1

    failed = []
    for path, anchor, replacement, label in EDITS:
        p = root / path
        text = p.read_text()
        if text.count(anchor) != 1:
            failed.append((label, path, f"anchor matched {text.count(anchor)} times"))
            continue
        p.write_text(text.replace(anchor, replacement, 1))
        print(f"  ok   {label}")

    err = _apply_mavlink(root)
    if err:
        failed.append(("F9 Rover/GCS_Mavlink.cpp: consume yaw with position", "Rover/GCS_Mavlink.cpp", err))
    else:
        print("  ok   F9 Rover/GCS_Mavlink.cpp: consume yaw with position (both handlers)")

    print(f"\napplied {len(EDITS) + (0 if err else 1) - len(failed)}/{len(EDITS)+1}")
    for label, path, why in failed:
        print(f"  FAIL {label}\n       {path}: {why}", file=sys.stderr)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
