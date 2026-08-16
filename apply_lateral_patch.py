#!/usr/bin/env python3
"""
Apply the lateral-GUIDED patch to an ArduRover 4.6.3 tree.

Every edit is an exact-string replacement that ASSERTS it matched. If ArduPilot
source drifts, this fails loudly instead of silently producing a wrong patch.

Run from the ardupilot repo root.
"""
import sys
from pathlib import Path

EDITS = []          # (path, anchor, replacement, label)


def edit(path, anchor, replacement, label):
    EDITS.append((path, anchor, replacement, label))


# ===========================================================================
# F1 + F2 — AR_AttitudeControl: lateral speed measurement + speed controller
# ===========================================================================

edit("libraries/APM_Control/AR_AttitudeControl.h",
     """    // get forward speed in m/s (earth-frame horizontal velocity but only along vehicle x-axis).  returns true on success
    bool get_forward_speed(float &speed) const;""",
     """    // get forward speed in m/s (earth-frame horizontal velocity but only along vehicle x-axis).  returns true on success
    bool get_forward_speed(float &speed) const;

    //
    // lateral (sway) speed controller -- omni frames only
    //

    // get lateral (sway) speed in m/s in the body frame.  positive is to starboard.
    // returns true on success.
    //
    // NOTE: unlike get_forward_speed() this deliberately has NO GPS FALLBACK.
    // That fallback assumes the entire ground-speed vector lies along the
    // vehicle's nose -- which is precisely the assumption that is false while
    // crabbing.  Returning false lets the caller disable lateral control and
    // fall back to forward-only motion, which is the safe failure.
    bool get_lateral_speed(float &speed) const;

    // return a lateral output from -1 to +1 given a desired lateral speed in m/s.
    // positive is to starboard.  dt should normally be the main loop rate.
    float get_lateral_out_speed(float desired_speed, bool motor_limit_low, bool motor_limit_high, float dt);

    // return true if the lateral speed controller has been called recently
    bool lateral_control_active() const;

    // get the acceleration-limited lateral speed target in m/s (for reporting)
    float get_desired_lat_speed() const { return _desired_lat_speed; }

    // maximum commandable lateral speed in m/s (ATC_LAT_SPD_MAX)
    float get_lat_speed_max() const { return _lat_speed_max; }

    // lateral speed controller PID info for logging
    const AP_PIDInfo& get_lateral_speed_pid_info() const { return _lateral_speed_pid_info; }

    // maximum steering rate in rad/s (ATC_STR_RAT_MAX).  Exposed so callers
    // driving get_turn_rate_from_heading() can bound the request the same way
    // the internal users do.
    float get_steer_rate_max_rads() const { return radians(_steer_rate_max); }""",
     "F1/F2 AR_AttitudeControl.h: declare lateral speed measurement + controller")

edit("libraries/APM_Control/AR_AttitudeControl.h",
     """    AC_PID   _throttle_speed_pid;   // throttle speed controller""",
     """    AC_PID   _throttle_speed_pid;   // throttle speed controller
    AC_PID   _lateral_speed_pid;    // lateral (sway) speed controller, omni frames only
    AP_Float _lat_cruise_speed;     // lateral speed at which _lat_cruise_out is achieved (feed-forward reference)
    AP_Float _lat_cruise_out;       // lateral output (0~1) achieved at _lat_cruise_speed
    AP_Float _lat_speed_max;        // maximum commandable lateral speed in m/s""",
     "F2 AR_AttitudeControl.h: PID + feed-forward params")

edit("libraries/APM_Control/AR_AttitudeControl.h",
     """    uint32_t _speed_last_ms;        // system time of last call to get_throttle_out_speed""",
     """    uint32_t _speed_last_ms;        // system time of last call to get_throttle_out_speed
    uint32_t _lat_speed_last_ms;    // system time of last call to get_lateral_out_speed
    float    _desired_lat_speed;    // last acceleration-limited lateral speed target in m/s""",
     "F2 AR_AttitudeControl.h: controller state")

edit("libraries/APM_Control/AR_AttitudeControl.h",
     """    AP_PIDInfo _throttle_speed_pid_info;   // local copy of throttle_speed controller's PID info to allow reporting of unusual FF""",
     """    AP_PIDInfo _throttle_speed_pid_info;   // local copy of throttle_speed controller's PID info to allow reporting of unusual FF
    AP_PIDInfo _lateral_speed_pid_info;    // local copy of lateral_speed controller's PID info""",
     "F2 AR_AttitudeControl.h: PID info")

# --- defaults --------------------------------------------------------------
edit("libraries/APM_Control/AR_AttitudeControl.cpp",
     """#define AR_ATTCONTROL_THR_SPEED_FILT    10.00f""",
     """#define AR_ATTCONTROL_THR_SPEED_FILT    10.00f
// Lateral (sway) speed controller defaults.  Deliberately softer than the
// throttle speed controller: on a displacement hull, sway drag is several times
// surge drag, so the same output produces far less speed and an aggressive gain
// here integrates into saturation quickly.  Tune on the water.
#define AR_ATTCONTROL_LAT_SPEED_P       0.20f
#define AR_ATTCONTROL_LAT_SPEED_I       0.20f
#define AR_ATTCONTROL_LAT_SPEED_D       0.00f
#define AR_ATTCONTROL_LAT_SPEED_IMAX    1.00f
#define AR_ATTCONTROL_LAT_SPEED_FILT    10.00f""",
     "F2 AR_AttitudeControl.cpp: lateral PID defaults")

edit("libraries/APM_Control/AR_AttitudeControl.cpp",
     """    _throttle_speed_pid(AR_ATTCONTROL_THR_SPEED_P, AR_ATTCONTROL_THR_SPEED_I, AR_ATTCONTROL_THR_SPEED_D, 0.0f, AR_ATTCONTROL_THR_SPEED_IMAX, 0.0f, AR_ATTCONTROL_THR_SPEED_FILT, 0.0f),""",
     """    _throttle_speed_pid(AR_ATTCONTROL_THR_SPEED_P, AR_ATTCONTROL_THR_SPEED_I, AR_ATTCONTROL_THR_SPEED_D, 0.0f, AR_ATTCONTROL_THR_SPEED_IMAX, 0.0f, AR_ATTCONTROL_THR_SPEED_FILT, 0.0f),
    _lateral_speed_pid(AR_ATTCONTROL_LAT_SPEED_P, AR_ATTCONTROL_LAT_SPEED_I, AR_ATTCONTROL_LAT_SPEED_D, 0.0f, AR_ATTCONTROL_LAT_SPEED_IMAX, 0.0f, AR_ATTCONTROL_LAT_SPEED_FILT, 0.0f),""",
     "F2 AR_AttitudeControl.cpp: construct lateral PID")

# --- parameters (indices 16-19; 1-15 in use) -------------------------------
edit("libraries/APM_Control/AR_AttitudeControl.cpp",
     """    AP_GROUPINFO("_BAL_LIM_THR", 15, AR_AttitudeControl, _pitch_limit_throttle_thresh, AR_ATTCONTROL_PITCH_LIM_THR_THRESH),""",
     """    AP_GROUPINFO("_BAL_LIM_THR", 15, AR_AttitudeControl, _pitch_limit_throttle_thresh, AR_ATTCONTROL_PITCH_LIM_THR_THRESH),

    // @Group: _LAT_
    // @Path: ../PID/AC_PID.cpp
    AP_SUBGROUPINFO(_lateral_speed_pid, "_LAT_", 16, AR_AttitudeControl, AC_PID),

    // @Param: _LAT_CRZ_SPD
    // @DisplayName: Lateral cruise speed
    // @Description: The lateral (sway) speed in m/s achieved at ATC_LAT_CRZ_OUT output. Used as the feed-forward reference for the lateral speed controller. This is NOT the same as the forward cruise speed: sway drag on a hull is typically several times surge drag, so the same output produces far less speed. Measure it (command a known lateral output, record steady sway speed) rather than guessing.
    // @Units: m/s
    // @Range: 0 10
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("_LAT_CRZ_SPD", 17, AR_AttitudeControl, _lat_cruise_speed, 0.0f),

    // @Param: _LAT_CRZ_OUT
    // @DisplayName: Lateral cruise output
    // @Description: The lateral output (0 to 1) that achieves ATC_LAT_CRZ_SPD. Set both to zero to disable lateral feed-forward and rely on the PID alone.
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("_LAT_CRZ_OUT", 18, AR_AttitudeControl, _lat_cruise_out, 0.0f),

    // @Param: _LAT_SPD_MAX
    // @DisplayName: Lateral speed maximum
    // @Description: Maximum commandable lateral (sway) speed in m/s. Set from the vessel's measured sway envelope, which is normally well below its forward maximum. Zero disables the limit.
    // @Units: m/s
    // @Range: 0 10
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("_LAT_SPD_MAX", 19, AR_AttitudeControl, _lat_speed_max, 0.0f),""",
     "F2 AR_AttitudeControl.cpp: ATC_LAT_* parameters")

# --- implementations -------------------------------------------------------
edit("libraries/APM_Control/AR_AttitudeControl.cpp",
     """float AR_AttitudeControl::get_decel_max() const""",
     """// get lateral (sway) speed in m/s in the body frame.  positive is to starboard.
// returns true on success.
//
// Deliberately has no GPS fallback -- see the header comment. If the EKF cannot
// give us a velocity we do not know our sway, and guessing zero while crabbing
// would leave the lateral PID blind and winding up.
bool AR_AttitudeControl::get_lateral_speed(float &speed) const
{
    Vector3f velocity;
    const AP_AHRS &_ahrs = AP::ahrs();
    if (!_ahrs.get_velocity_NED(velocity)) {
        return false;
    }
    // rotate earth-frame velocity into the body frame and take the y (starboard) component
    speed = -velocity.x*_ahrs.sin_yaw() + velocity.y*_ahrs.cos_yaw();
    return true;
}

// return true if the lateral speed controller has been called recently
bool AR_AttitudeControl::lateral_control_active() const
{
    if ((_lat_speed_last_ms == 0) || ((AP_HAL::millis() - _lat_speed_last_ms) > AR_ATTCONTROL_TIMEOUT_MS)) {
        return false;
    }
    return true;
}

// return a lateral output from -1 to +1 given a desired lateral speed in m/s.
// positive is to starboard.
//
// Structurally a clone of get_throttle_out_speed(): sanity-check dt, read the
// measured speed, reset the filter and I-term if the controller was not running,
// accel-limit the target, add feed-forward, then close the loop.
float AR_AttitudeControl::get_lateral_out_speed(float desired_speed, bool motor_limit_low, bool motor_limit_high, float dt)
{
    // sanity check dt
    dt = constrain_float(dt, 0.0f, 1.0f);

    // get lateral speed.  no valid estimate -> no lateral output at all.
    float speed;
    if (!get_lateral_speed(speed)) {
        _desired_lat_speed = 0.0f;
        return 0.0f;
    }

    // apply the configured lateral speed ceiling
    if (is_positive(_lat_speed_max)) {
        desired_speed = constrain_float(desired_speed, -_lat_speed_max, _lat_speed_max);
    }

    // if not called recently, reset input filter and desired speed to actual speed
    if (!lateral_control_active()) {
        _lateral_speed_pid.reset_filter();
        _lateral_speed_pid.reset_I();
        _desired_lat_speed = speed;
    }
    _lat_speed_last_ms = AP_HAL::millis();

    // acceleration limit the lateral target.  Reuse the throttle accel limits:
    // on an omni frame the same thrusters serve both axes, so the achievable
    // acceleration is of the same order.  MOT_LAT_SLEW provides the output-side
    // rate limit downstream of this.
    const float accel_max = get_accel_max();
    if (is_positive(accel_max) && is_positive(dt)) {
        const float speed_change_max = accel_max * dt;
        _desired_lat_speed = constrain_float(desired_speed,
                                             _desired_lat_speed - speed_change_max,
                                             _desired_lat_speed + speed_change_max);
    } else {
        _desired_lat_speed = desired_speed;
    }

    // calculate base lateral output from the feed-forward pair (protect against divide by zero)
    float lateral_base = 0.0f;
    if (is_positive(_lat_cruise_speed) && is_positive(_lat_cruise_out)) {
        lateral_base = _desired_lat_speed * (_lat_cruise_out / _lat_cruise_speed);
    }

    // calculate final output
    float lateral_out = _lateral_speed_pid.update_all(_desired_lat_speed, speed, dt, (motor_limit_low || motor_limit_high));
    lateral_out += _lateral_speed_pid.get_ff();
    lateral_out += lateral_base;

    // update PID info for reporting purposes
    _lateral_speed_pid_info = _lateral_speed_pid.get_pid_info();
    _lateral_speed_pid_info.FF += lateral_base;

    return constrain_float(lateral_out, -1.0f, 1.0f);
}

float AR_AttitudeControl::get_decel_max() const""",
     "F1/F2 AR_AttitudeControl.cpp: implement get_lateral_speed + get_lateral_out_speed")

# ===========================================================================
# F3/F4/F5 — AR_PosControl: expose lateral speed, fix speed floor, yaw-based turn rate
# ===========================================================================

edit("libraries/APM_Control/AR_PosControl.h",
     """    // get outputs for forward-back speed (in m/s), lateral speed (in m/s) and turn rate (in rad/sec)
    float get_desired_speed() const { return _desired_speed; }
    float get_desired_turn_rate_rads() const { return _desired_turn_rate_rads; }
    float get_desired_lat_accel() const { return _desired_lat_accel; }""",
     """    // get outputs for forward-back speed (in m/s), lateral speed (in m/s) and turn rate (in rad/sec)
    float get_desired_speed() const { return _desired_speed; }
    float get_desired_turn_rate_rads() const { return _desired_turn_rate_rads; }
    float get_desired_lat_accel() const { return _desired_lat_accel; }

    // get desired lateral (sway) speed in m/s.  positive is to starboard.
    // This is the body-frame y component of the velocity target -- the same
    // target that has already been speed limited and, when AP_AVOIDANCE is
    // enabled, corrected by AC_Avoid::adjust_velocity().  Consuming it here is
    // what gives lateral motion the same fence and proximity protection the
    // forward axis already has.
    float get_desired_lat_speed() const { return _desired_lat_speed; }

    // enable/disable lateral (sway) output.  When disabled the controller
    // behaves exactly as it did before lateral support was added.
    void set_lateral_enabled(bool enabled) { _lateral_enabled = enabled; }
    bool get_lateral_enabled() const { return _lateral_enabled && (_lat_enable_param > 0); }

    // set an absolute yaw target in radians (0 = north, positive clockwise).
    // Only meaningful while lateral output is enabled: it decouples where the
    // vehicle POINTS from where it is GOING.  Call every iteration; the caller
    // owns the staleness policy.
    void set_target_yaw_rad(float yaw_rad) { _target_yaw_rad = yaw_rad; _have_yaw_target = true; }
    void clear_target_yaw() { _have_yaw_target = false; }
    bool have_target_yaw() const { return _have_yaw_target; }""",
     "F3 AR_PosControl.h: lateral speed accessor + yaw target API")

edit("libraries/APM_Control/AR_PosControl.h",
     """    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)""",
     """    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_lat_speed;       // desired lateral (sway) speed in m/s, positive to starboard
    bool  _lateral_enabled;         // true if the caller wants lateral output this iteration
    bool  _have_yaw_target;         // true if _target_yaw_rad holds a valid absolute yaw target
    float _target_yaw_rad;          // absolute yaw target in radians (0=north, positive clockwise)
    AP_Int8 _lat_enable_param;      // PSC_LAT_ENABLE: master enable for lateral output""",
     "F3 AR_PosControl.h: lateral state members")

edit("libraries/APM_Control/AR_PosControl.cpp",
     """    AP_SUBGROUPINFO(_pid_vel, "_VEL_", 2, AR_PosControl, AC_PID_2D),""",
     """    AP_SUBGROUPINFO(_pid_vel, "_VEL_", 2, AR_PosControl, AC_PID_2D),

    // @Param: _LAT_ENABLE
    // @DisplayName: Position controller lateral output enable
    // @Description: Enables lateral (sway) output from the position controller on omnidirectional frames. When enabled the position controller resolves its velocity target into the body frame and commands BOTH forward and lateral motion, so the vehicle can translate sideways instead of turning to face its target. Has no effect on frames that cannot move laterally. Leave disabled unless the vehicle is an omni frame that has been tuned for lateral control.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("_LAT_ENABLE", 3, AR_PosControl, _lat_enable_param, 0),""",
     "F3 AR_PosControl.cpp: PSC_LAT_ENABLE parameter")

# F3b: zero the new state on the early-return path
edit("libraries/APM_Control/AR_PosControl.cpp",
     """        _desired_speed = _atc.get_desired_speed_accel_limited(0.0f, dt);
        _desired_lat_accel = 0.0f;
        _desired_turn_rate_rads = 0.0f;""",
     """        _desired_speed = _atc.get_desired_speed_accel_limited(0.0f, dt);
        _desired_lat_accel = 0.0f;
        _desired_turn_rate_rads = 0.0f;
        // A stale lateral target is exactly as dangerous as a stale throttle
        // target: without this the vehicle keeps crabbing after the position
        // controller has given up.
        _desired_lat_speed = 0.0f;""",
     "F3 AR_PosControl.cpp: zero lateral target on early return")

# F3a/F4/F5: the core block
edit("libraries/APM_Control/AR_PosControl.cpp",
     """    // rotate target velocity from earth-frame to body frame
    const Vector2f vel_target_FR = AP::ahrs().earth_to_body2D(_vel_target);

    // desired speed is normally the forward component (only) of the target velocity
    float des_speed = vel_target_FR.x;
    if (!stopping) {
        // do not let target speed fall below the minimum turn speed unless the vehicle is slowing down
        const float abs_des_speed_min = MIN(_vel_target.length(), turn_speed_min);
        if (_reversed != backing_up) {
            // if reversed or backing up desired speed will be negative
            des_speed = MIN(-abs_des_speed_min, vel_target_FR.x);
        } else {
            des_speed = MAX(abs_des_speed_min, vel_target_FR.x);
        }
    }
    _desired_speed = _atc.get_desired_speed_accel_limited(des_speed, dt);

    // calculate turn rate from desired lateral acceleration
    _desired_lat_accel = stopping ? 0 : accel_target_FR.y;
    _desired_turn_rate_rads = _atc.get_turn_rate_from_lat_accel(_desired_lat_accel, _desired_speed);""",
     """    // rotate target velocity from earth-frame to body frame
    const Vector2f vel_target_FR = AP::ahrs().earth_to_body2D(_vel_target);

    // ------------------------------------------------------------------
    // lateral (sway) output.  _vel_target has already been speed-limited
    // above and, when avoidance is compiled in, passed through
    // AC_Avoid::adjust_velocity() -- so its body-frame y component is a
    // fence- and proximity-corrected sway command.  Before this change the
    // component was computed and discarded.
    // ------------------------------------------------------------------
    const bool lateral_active = get_lateral_enabled();
    _desired_lat_speed = (lateral_active && !stopping) ? vel_target_FR.y : 0.0f;

    // desired speed is normally the forward component (only) of the target velocity
    float des_speed = vel_target_FR.x;
    if (!stopping && !lateral_active) {
        // do not let target speed fall below the minimum turn speed unless the vehicle is slowing down
        //
        // NOTE: this floor is a NON-HOLONOMIC concept -- it is the slowest the
        // vehicle can travel and still round a corner of radius _turn_radius.
        // With lateral control active there is no turn, and forward speed is
        // legitimately near zero while the vehicle crabs.  Applying the floor
        // then forces phantom forward motion, so it is skipped.
        const float abs_des_speed_min = MIN(_vel_target.length(), turn_speed_min);
        if (_reversed != backing_up) {
            // if reversed or backing up desired speed will be negative
            des_speed = MIN(-abs_des_speed_min, vel_target_FR.x);
        } else {
            des_speed = MAX(abs_des_speed_min, vel_target_FR.x);
        }
    }
    _desired_speed = _atc.get_desired_speed_accel_limited(des_speed, dt);

    // calculate turn rate
    _desired_lat_accel = stopping ? 0 : accel_target_FR.y;
    if (lateral_active && _have_yaw_target) {
        // Independent yaw: steer to the commanded heading rather than to the
        // path tangent.
        //
        // The path's cross-axis demand (accel_target_FR.y) is now being served
        // by TRANSLATION, so consuming it as a turn rate as well would apply
        // the same correction twice -- the vehicle would crab AND rotate to fix
        // one error, and overshoot.  _desired_lat_accel is still populated
        // above because it is reported in NAV_CONTROLLER_OUTPUT.
        _desired_turn_rate_rads = _atc.get_turn_rate_from_heading(_target_yaw_rad, _atc.get_steer_rate_max_rads());
    } else {
        _desired_turn_rate_rads = _atc.get_turn_rate_from_lat_accel(_desired_lat_accel, _desired_speed);
    }""",
     "F3/F4/F5 AR_PosControl.cpp: capture sway, gate the turn-speed floor, yaw-based turn rate")

# ===========================================================================
# F6/F7 — AR_WPNav: relay lateral, suppress pivot while crabbing
# ===========================================================================

edit("libraries/AR_WPNav/AR_WPNav.h",
     """    // get desired lateral acceleration (for reporting purposes only because will be zero during pivot turns)
    float get_lat_accel() const { return _desired_lat_accel; }""",
     """    // get desired lateral acceleration (for reporting purposes only because will be zero during pivot turns)
    float get_lat_accel() const { return _desired_lat_accel; }

    // return desired lateral (sway) speed in m/s.  positive is to starboard.
    float get_lat_speed() const { return _desired_lat_speed; }

    // enable/disable lateral output and set the absolute yaw target.
    // Passed straight through to the position controller.
    void set_lateral_enabled(bool enabled) { _pos_control.set_lateral_enabled(enabled); }
    void set_target_yaw_rad(float yaw_rad) { _pos_control.set_target_yaw_rad(yaw_rad); }
    void clear_target_yaw() { _pos_control.clear_target_yaw(); }
    bool lateral_enabled() const { return _pos_control.get_lateral_enabled(); }""",
     "F7 AR_WPNav.h: lateral accessor + pass-through")

edit("libraries/AR_WPNav/AR_WPNav.h",
     """    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_heading_cd;      // desired heading (back towards line between origin and destination)""",
     """    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_lat_speed;       // desired lateral (sway) speed in m/s, positive to starboard
    float _desired_heading_cd;      // desired heading (back towards line between origin and destination)
""",
     "F7 AR_WPNav.h: lateral state member")

edit("libraries/AR_WPNav/AR_WPNav.cpp",
     """        _desired_speed_limited = _pos_control.get_desired_speed();
        _desired_turn_rate_rads = _pos_control.get_desired_turn_rate_rads();
        _desired_lat_accel = _pos_control.get_desired_lat_accel();""",
     """        _desired_speed_limited = _pos_control.get_desired_speed();
        _desired_turn_rate_rads = _pos_control.get_desired_turn_rate_rads();
        _desired_lat_accel = _pos_control.get_desired_lat_accel();
        _desired_lat_speed = _pos_control.get_desired_lat_speed();""",
     "F7 AR_WPNav.cpp: relay lateral speed from the position controller")

edit("libraries/AR_WPNav/AR_WPNav.cpp",
     """    if (_pivot.active()) {
        // decelerate to zero
        _desired_speed_limited = _atc.get_desired_speed_accel_limited(0.0f, dt);""",
     """    if (_pivot.active()) {
        // decelerate to zero.
        // Also drop any lateral demand: a pivot is a stationary rotation, and
        // leaking a stale sway command into it would translate the vehicle
        // while it spins.
        _desired_lat_speed = 0.0f;
        _desired_speed_limited = _atc.get_desired_speed_accel_limited(0.0f, dt);""",
     "F6 AR_WPNav.cpp: zero lateral while pivoting")

# F6 — the pivot suppression itself.  set_turn_params() is called every loop
# from Rover::update_current_mode()'s caller, so gating it here is
# self-restoring: the moment lateral control is disabled, pivots come back.
edit("Rover/Rover.cpp",
     """    // send latest param values to wp_nav
    g2.wp_nav.set_turn_params(g2.turn_radius, g2.motors.have_skid_steering());
    g2.pos_control.set_turn_params(g2.turn_radius, g2.motors.have_skid_steering());""",
     """    // send latest param values to wp_nav
    //
    // Pivot turns must be suppressed while lateral (sway) control is active.
    // AR_PivotTurn activates whenever heading error exceeds PIVOT_ANGLE, and
    // with an independent yaw target a large heading error against the path
    // bearing is the NORMAL, INTENDED state -- it is what crabbing IS.  Left
    // enabled, the vehicle would enter a pivot almost every iteration, zero its
    // speed and spin in place instead of translating.
    //
    // Note AP_MotorsUGV::have_skid_steering() returns true for omni frames, so
    // pivots are enabled by default on exactly the vehicles that want to crab.
    const bool pivot_possible = g2.motors.have_skid_steering() && !g2.pos_control.get_lateral_enabled();
    g2.wp_nav.set_turn_params(g2.turn_radius, pivot_possible);
    g2.pos_control.set_turn_params(g2.turn_radius, pivot_possible);""",
     "F6 Rover/Rover.cpp: suppress pivot turns while lateral control is active")

# ===========================================================================
# F8 — Rover mode layer: consume lateral
# ===========================================================================

edit("Rover/mode.h",
     """    void calc_steering_from_turn_rate(float turn_rate);

    // calculate steering angle given a desired lateral acceleration
    void calc_steering_from_lateral_acceleration(float lat_accel, bool reversed = false);""",
     """    void calc_steering_from_turn_rate(float turn_rate);

    // calculate and send lateral (sway) output given a desired lateral speed in m/s.
    // positive is to starboard.  Omni frames only; a no-op on other frames.
    void calc_lateral(float target_lat_speed);

    // calculate steering angle given a desired lateral acceleration
    void calc_steering_from_lateral_acceleration(float lat_accel, bool reversed = false);""",
     "F8 Rover/mode.h: declare calc_lateral")

edit("Rover/mode.cpp",
     """// calculate steering output given a turn rate
// desired turn rate in radians/sec. Positive to the right.
void Mode::calc_steering_from_turn_rate(float turn_rate)""",
     """// calculate and send lateral (sway) output given a desired lateral speed in m/s.
// positive is to starboard.
//
// This is the lateral analogue of calc_throttle().  It is a no-op on frames
// that are not omni, and a no-op when the position controller has not been
// asked for lateral output, so it is safe to call unconditionally.
void Mode::calc_lateral(float target_lat_speed)
{
    if (!g2.motors.is_omni()) {
        return;
    }
    const float lateral_out = attitude_control.get_lateral_out_speed(target_lat_speed,
                                                                     g2.motors.limit.throttle_lower,
                                                                     g2.motors.limit.throttle_upper,
                                                                     rover.G_Dt);
    // AP_MotorsUGV::set_lateral() expects -100 to +100
    g2.motors.set_lateral(lateral_out * 100.0f);
}

// calculate steering output given a turn rate
// desired turn rate in radians/sec. Positive to the right.
void Mode::calc_steering_from_turn_rate(float turn_rate)""",
     "F8 Rover/mode.cpp: implement calc_lateral")

edit("Rover/mode.cpp",
     """    // pass desired speed to throttle controller
    // do not do simple avoidance because this is already handled in the position controller
    calc_throttle(g2.wp_nav.get_speed(), false);""",
     """    // pass desired speed to throttle controller
    // do not do simple avoidance because this is already handled in the position controller
    calc_throttle(g2.wp_nav.get_speed(), false);

    // pass desired lateral (sway) speed to the lateral controller.  Same
    // reasoning as the throttle call above: avoidance already acted on the
    // velocity target inside the position controller, which is the only place
    // it can see the lateral component at all.
    calc_lateral(g2.wp_nav.get_lat_speed());""",
     "F8 Rover/mode.cpp: call calc_lateral from navigate_to_waypoint")

# ===========================================================================
# F10a — safety: clear lateral on disarm and in HOLD
# ===========================================================================

edit("libraries/AR_Motors/AP_MotorsUGV.cpp",
     """    // soft-armed overrides passed in armed status
    if (!hal.util->get_soft_armed()) {
        armed = false;
        _throttle = 0.0f;
    }""",
     """    // soft-armed overrides passed in armed status
    if (!hal.util->get_soft_armed()) {
        armed = false;
        _throttle = 0.0f;
        // Clear lateral for the same reason throttle is cleared.
        //
        // This is the mode-agnostic backstop for a latched sway command.
        // _lateral is a persistent member and, before lateral control existed
        // in autonomous modes, the ONLY thing that ever reset it was
        // ModeManual::_exit().  A mode that commands lateral and is then
        // interrupted by a fence breach, failsafe or crash check switches to
        // HOLD *while still armed*, so relying on any single mode's exit hook
        // is not sufficient.
        _lateral = 0.0f;
    }""",
     "F10a AP_MotorsUGV.cpp: clear lateral on soft-disarm")

edit("Rover/mode_hold.cpp",
     """    // hold position - stop motors and center steering
    g2.motors.set_throttle(throttle);
    g2.motors.set_steering(0.0f);""",
     """    // hold position - stop motors and center steering
    g2.motors.set_throttle(throttle);
    g2.motors.set_steering(0.0f);
    // Stop lateral motion too.  HOLD is the mode every failsafe falls back to
    // (fence breach, RC loss, battery failsafe, crash check) and it is entered
    // while ARMED, so without this a vehicle that was crabbing would keep
    // crabbing indefinitely after the failsafe fired.
    g2.motors.set_lateral(0.0f);""",
     "F10a Rover/mode_hold.cpp: stop lateral motion in HOLD")

# ===========================================================================
# F10b — safety: slew-limit the lateral output
# ===========================================================================

edit("libraries/AR_Motors/AP_MotorsUGV.h",
     """    AP_Int16 _slew_rate; // slew rate expressed as a percentage / second""",
     """    AP_Int16 _slew_rate; // slew rate expressed as a percentage / second
    AP_Int16 _lat_slew_rate; // lateral slew rate as a percentage / second (MOT_SLEWRATE covers throttle only)""",
     "F10b AP_MotorsUGV.h: MOT_LAT_SLEW member")

edit("libraries/AR_Motors/AP_MotorsUGV.h",
     """    float   _throttle_prev; // throttle input from previous iteration""",
     """    float   _throttle_prev; // throttle input from previous iteration
    float   _lateral_prev;  // lateral input from previous iteration (for slew limiting)""",
     "F10b AP_MotorsUGV.h: lateral slew state")

edit("libraries/AR_Motors/AP_MotorsUGV.h",
     """    void slew_limit_throttle(float dt);""",
     """    void slew_limit_throttle(float dt);

    // slew limit lateral output for one iteration
    void slew_limit_lateral(float dt);""",
     "F10b AP_MotorsUGV.h: declare slew_limit_lateral")

edit("libraries/AR_Motors/AP_MotorsUGV.cpp",
     """    // slew limit throttle
    slew_limit_throttle(dt);""",
     """    // slew limit throttle
    slew_limit_throttle(dt);

    // slew limit lateral.  MOT_SLEWRATE deliberately does NOT cover lateral --
    // it is applied inside slew_limit_throttle() to _throttle only -- so an
    // unrated lateral command could step full-scale in a single iteration.
    slew_limit_lateral(dt);""",
     "F10b AP_MotorsUGV.cpp: apply lateral slew limit")

edit("libraries/AR_Motors/AP_MotorsUGV.cpp",
     """// set limits based on steering and throttle input
void AP_MotorsUGV::set_limits_from_input(bool armed, float steering, float throttle)""",
     """// slew limit lateral output for one iteration
void AP_MotorsUGV::slew_limit_lateral(float dt)
{
    // MOT_LAT_SLEW of zero disables the limit, matching MOT_SLEWRATE semantics.
    // Compare the AP_Int16 against 0 directly rather than via is_positive(),
    // which is float-only -- same pattern as get_slew_limited_throttle().
    if ((_lat_slew_rate <= 0) || !is_positive(dt)) {
        _lateral_prev = _lateral;
        return;
    }
    // _lat_slew_rate is in percent-per-second and _lateral is in percent
    const float max_change = static_cast<float>(_lat_slew_rate) * dt;
    _lateral = constrain_float(_lateral, _lateral_prev - max_change, _lateral_prev + max_change);
    _lateral_prev = _lateral;
}

// set limits based on steering and throttle input
void AP_MotorsUGV::set_limits_from_input(bool armed, float steering, float throttle)""",
     "F10b AP_MotorsUGV.cpp: implement slew_limit_lateral")

edit("libraries/AR_Motors/AP_MotorsUGV.cpp",
     """    AP_GROUPINFO("THST_ASYM", 14, AP_MotorsUGV, _thrust_asymmetry, 1.0f),""",
     """    AP_GROUPINFO("THST_ASYM", 14, AP_MotorsUGV, _thrust_asymmetry, 1.0f),

    // @Param: LAT_SLEW
    // @DisplayName: Lateral slew rate
    // @Description: Maximum rate of change of the lateral (sway) output on omnidirectional frames, in percent per second. MOT_SLEWRATE applies only to the throttle output and does not cover lateral. Zero disables the limit.
    // @Units: %/s
    // @Range: 0 1000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("LAT_SLEW", 15, AP_MotorsUGV, _lat_slew_rate, 200),""",
     "F10b AP_MotorsUGV.cpp: MOT_LAT_SLEW parameter")


def main():
    root = Path(".").resolve()
    if not (root / "Rover" / "Rover.cpp").exists():
        print("ERROR: run from the ardupilot repo root", file=sys.stderr)
        return 1

    applied, failed = 0, []
    for path, anchor, replacement, label in EDITS:
        p = root / path
        if not p.exists():
            failed.append((label, path, "file not found"))
            continue
        text = p.read_text()
        n = text.count(anchor)
        if n != 1:
            failed.append((label, path, f"anchor matched {n} times, expected 1"))
            continue
        p.write_text(text.replace(anchor, replacement, 1))
        applied += 1
        print(f"  ok   {label}")

    print(f"\napplied {applied}/{len(EDITS)}")
    for label, path, why in failed:
        print(f"  FAIL {label}\n       {path}: {why}", file=sys.stderr)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
