# ArduRover 4.6.3 — Lateral GUIDED Patch: Change Report

**Base:** `Rover-4.6.3`, commit `3fc7011a7d3dc047cbb17d8bd98ee94577d144c6` (tagged Rover/Plane/Tracker 4.6.3, 4 Nov 2025)  
**Build status:** `./waf configure --board sitl && ./waf rover` — **succeeds**, `bin/ardurover` 3,832,817 B text  
**Patch applies cleanly to a pristine 4.6.3 checkout** (`git apply --check` verified)

> Everything in this report was verified against the actual 4.6.3 tree, not `master`. That distinction mattered: in 4.6.3 the MAVLink handler lives in `Rover/GCS_Mavlink.cpp` (renamed to `GCS_MAVLink_Rover.cpp` later), and its guided target dispatch is an `if / else if` chain rather than the early-`return` form `master` uses. Line numbers throughout are 4.6.3's.

## Files changed

| File | Lines | Targets |
|---|---|---|
| `Rover/GCS_Mavlink.cpp` | 1225 → 1263 | F9 |
| `Rover/Rover.cpp` | 517 → 528 | F6 |
| `Rover/mode.cpp` | 569 → 594 | F8 |
| `Rover/mode.h` | 925 → 956 | F8, F9 |
| `Rover/mode_guided.cpp` | 447 → 520 | F9, F10a+F9 |
| `Rover/mode_hold.cpp` | 18 → 23 | F10a |
| `libraries/APM_Control/AR_AttitudeControl.cpp` | 1086 → 1216 | F2, F1+F2 |
| `libraries/APM_Control/AR_AttitudeControl.h` | 185 → 227 | F1+F5+F2, F2 |
| `libraries/APM_Control/AR_PosControl.cpp` | 441 → 490 | F9+F3, F3, F4, —, F5 |
| `libraries/APM_Control/AR_PosControl.h` | 133 → 163 | F9+F3 |
| `libraries/AR_Motors/AP_MotorsUGV.cpp` | 1180 → 1220 | F10b, F10a |
| `libraries/AR_Motors/AP_MotorsUGV.h` | 239 → 244 | F10b |
| `libraries/AR_WPNav/AR_WPNav.cpp` | 628 → 633 | F6, F7 |
| `libraries/AR_WPNav/AR_WPNav.h` | 195 → 207 | F7, — |

## Targets

| ID | What | Severity |
|---|---|---|
| **F1** | Body-frame lateral speed measurement | required |
| **F2** | Lateral speed controller | required |
| **F3** | Expose lateral speed from the position controller | required — the core change |
| **F4** | Gate the non-holonomic turn-speed floor | required — silent misbehaviour if omitted |
| **F5** | Turn rate from yaw error | required — silent misbehaviour if omitted |
| **F6** | Suppress pivot turns while crabbing | **blocker** — crabbing does not work at all without it |
| **F7** | Relay lateral speed through AR_WPNav | required |
| **F8** | Consume lateral in the vehicle layer | required |
| **F9** | Independent yaw target | large — new control path |
| **F10a** | Clear latched lateral output | **safety** — runaway strafe on failsafe without it |
| **F10b** | Slew-limit the lateral output | safety |

---

## Change detail

### `Rover/GCS_Mavlink.cpp`

#### GCS_Mavlink.cpp — change 1 of 2 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, lines 1029–1038):

```cpp

    // set guided mode targets
    if (!pos_ignore) {
        // consume position target
        if (!rover.mode_guided.set_desired_location(target_loc)) {
            // GCS will need to monitor desired location to
            // see if they are having an effect.
        }
    } else if (!vel_ignore && acc_ignore && yaw_ignore && yaw_rate_ignore) {
        // consume velocity
```

**PATCHED** (lines 1029–1057):

```cpp

    // set guided mode targets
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
                // GCS will need to monitor desired location to
                // see if they are having an effect.
            }
        } else {
            rover.mode_guided.clear_desired_yaw();
            if (!rover.mode_guided.set_desired_location(target_loc)) {
                // GCS will need to monitor desired location to
                // see if they are having an effect.
            }
        }
    } else if (!vel_ignore && acc_ignore && yaw_ignore && yaw_rate_ignore) {
        // consume velocity
```

#### GCS_Mavlink.cpp — change 2 of 2 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, lines 1130–1139):

```cpp

    // set guided mode targets
    if (!pos_ignore) {
        // consume position target
        if (!rover.mode_guided.set_desired_location(target_loc)) {
            // GCS will just need to look at desired location
            // outputs to see if it having an effect.
        }
    } else if (!vel_ignore && acc_ignore && yaw_ignore && yaw_rate_ignore) {
        // consume velocity
```

**PATCHED** (lines 1149–1177):

```cpp

    // set guided mode targets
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
    } else if (!vel_ignore && acc_ignore && yaw_ignore && yaw_rate_ignore) {
        // consume velocity
```

---

### `Rover/Rover.cpp`

#### Rover.cpp — change 1 of 1 · **F6** · Suppress pivot turns while crabbing

**The blocker that silently destroys crabbing.** `have_skid_steering()` returns true for omni frames, so pivots are enabled by default on exactly the vehicles that want to crab. `AR_PivotTurn` activates whenever heading error exceeds `PIVOT_ANGLE` — and under an independent yaw target a large heading error against the path bearing is the *normal, intended* state. Left enabled, the vehicle enters a pivot nearly every iteration, zeroes its speed and spins in place. It presents as a controller tuning problem and is not one.

**ORIGINAL** (4.6.3, lines 456–463):

```cpp
    set_likely_flying(hal.util->get_soft_armed());

    // send latest param values to wp_nav
    g2.wp_nav.set_turn_params(g2.turn_radius, g2.motors.have_skid_steering());
    g2.pos_control.set_turn_params(g2.turn_radius, g2.motors.have_skid_steering());
    g2.wheel_rate_control.set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());

#if AP_STATS_ENABLED
```

**PATCHED** (lines 456–474):

```cpp
    set_likely_flying(hal.util->get_soft_armed());

    // send latest param values to wp_nav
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
    g2.pos_control.set_turn_params(g2.turn_radius, pivot_possible);
    g2.wheel_rate_control.set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());

#if AP_STATS_ENABLED
```

---

### `Rover/mode.cpp`

#### mode.cpp — change 1 of 2 · **F8** · Consume lateral in the vehicle layer

The vehicle-layer consumer, mirroring `calc_throttle()`. Called from `navigate_to_waypoint()` right beside it, and for the same documented reason: avoidance already acted inside the position controller, which is the only place that can see the lateral component at all.

**ORIGINAL** (4.6.3, at line 442) — nothing here; 6 lines inserted after:

```cpp
    // do not do simple avoidance because this is already handled in the position controller
    calc_throttle(g2.wp_nav.get_speed(), false);

    float desired_heading_cd = g2.wp_nav.oa_wp_bearing_cd();
    if (g2.sailboat.use_indirect_route(desired_heading_cd)) {
        // sailboats use heading controller when tacking upwind
```

**PATCHED** (lines 440–451):

```cpp
    // do not do simple avoidance because this is already handled in the position controller
    calc_throttle(g2.wp_nav.get_speed(), false);

    // pass desired lateral (sway) speed to the lateral controller.  Same
    // reasoning as the throttle call above: avoidance already acted on the
    // velocity target inside the position controller, which is the only place
    // it can see the lateral component at all.
    calc_lateral(g2.wp_nav.get_lat_speed());

    float desired_heading_cd = g2.wp_nav.oa_wp_bearing_cd();
    if (g2.sailboat.use_indirect_route(desired_heading_cd)) {
        // sailboats use heading controller when tacking upwind
```

#### mode.cpp — change 2 of 2 · **F8** · Consume lateral in the vehicle layer

The vehicle-layer consumer, mirroring `calc_throttle()`. Called from `navigate_to_waypoint()` right beside it, and for the same documented reason: avoidance already acted inside the position controller, which is the only place that can see the lateral component at all.

**ORIGINAL** (4.6.3, at line 463) — nothing here; 19 lines inserted after:

```cpp
        // call turn rate steering controller
        calc_steering_from_turn_rate(desired_turn_rate_rads);
    }
}

// calculate steering output given a turn rate
```

**PATCHED** (lines 467–491):

```cpp
        // call turn rate steering controller
        calc_steering_from_turn_rate(desired_turn_rate_rads);
    }
}

// calculate and send lateral (sway) output given a desired lateral speed in m/s.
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
```

---

### `Rover/mode.h`

#### mode.h — change 1 of 5 · **F8** · Consume lateral in the vehicle layer

The vehicle-layer consumer, mirroring `calc_throttle()`. Called from `navigate_to_waypoint()` right beside it, and for the same documented reason: avoidance already acted inside the position controller, which is the only place that can see the lateral component at all.

**ORIGINAL** (4.6.3, at line 168) — nothing here; 4 lines inserted after:

```cpp
    // calculate steering output given a turn rate
    // desired turn rate in radians/sec. Positive to the right.
    void calc_steering_from_turn_rate(float turn_rate);

    // calculate steering angle given a desired lateral acceleration
    void calc_steering_from_lateral_acceleration(float lat_accel, bool reversed = false);
```

**PATCHED** (lines 166–175):

```cpp
    // calculate steering output given a turn rate
    // desired turn rate in radians/sec. Positive to the right.
    void calc_steering_from_turn_rate(float turn_rate);

    // calculate and send lateral (sway) output given a desired lateral speed in m/s.
    // positive is to starboard.  Omni frames only; a no-op on other frames.
    void calc_lateral(float target_lat_speed);

    // calculate steering angle given a desired lateral acceleration
    void calc_steering_from_lateral_acceleration(float lat_accel, bool reversed = false);
```

#### mode.h — change 2 of 5 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, at line 545) — nothing here; 16 lines inserted after:

```cpp
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    bool set_desired_location(const Location &destination, Location next_destination = Location()) override WARN_IF_UNUSED;

    // set desired heading and speed
    void set_desired_heading_and_speed(float yaw_angle_cd, float target_speed);

```

**PATCHED** (lines 547–568):

```cpp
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
    void set_desired_heading_and_speed(float yaw_angle_cd, float target_speed);

```

#### mode.h — change 3 of 5 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, at line 584) — nothing here; 1 lines inserted after:

```cpp
    };

    bool _enter() override;

    // returns true if GUID_OPTIONS bit set to use scurve navigation instead of position controller input shaping
    // scurves provide path planning and object avoidance but cannot handle fast updates to the destination (for fast updates use position controller input shaping)
```

**PATCHED** (lines 602–608):

```cpp
    };

    bool _enter() override;
    void _exit() override;

    // returns true if GUID_OPTIONS bit set to use scurve navigation instead of position controller input shaping
    // scurves provide path planning and object avoidance but cannot handle fast updates to the destination (for fast updates use position controller input shaping)
```

#### mode.h — change 4 of 5 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, at line 588) — nothing here; 5 lines inserted after:

```cpp
    // returns true if GUID_OPTIONS bit set to use scurve navigation instead of position controller input shaping
    // scurves provide path planning and object avoidance but cannot handle fast updates to the destination (for fast updates use position controller input shaping)
    bool use_scurves_for_navigation() const;

    SubMode _guided_mode;    // stores which GUIDED mode the vehicle is in

```

**PATCHED** (lines 607–617):

```cpp
    // returns true if GUID_OPTIONS bit set to use scurve navigation instead of position controller input shaping
    // scurves provide path planning and object avoidance but cannot handle fast updates to the destination (for fast updates use position controller input shaping)
    bool use_scurves_for_navigation() const;

    // push the independent yaw target (or its absence) down to the navigation
    // library.  Handles the staleness timeout.  Called once per iteration from
    // update() before navigate_to_waypoint().
    void update_lateral_and_yaw_target();

    SubMode _guided_mode;    // stores which GUIDED mode the vehicle is in

```

#### mode.h — change 5 of 5 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, at line 597) — nothing here; 5 lines inserted after:

```cpp
    float _desired_yaw_rate_cds;// target turn rate centi-degrees per second
    bool send_notification;     // used to send one time notification to ground station
    float _desired_speed;       // desired speed used only in HeadingAndSpeed submode

    // direct steering and throttle control
    bool _have_strthr;          // true if we have a valid direct steering and throttle inputs
```

**PATCHED** (lines 621–631):

```cpp
    float _desired_yaw_rate_cds;// target turn rate centi-degrees per second
    bool send_notification;     // used to send one time notification to ground station
    float _desired_speed;       // desired speed used only in HeadingAndSpeed submode

    // independent yaw target (used with lateral/sway control on omni frames)
    bool _have_yaw_target;      // true if _guided_yaw_cd holds a caller-supplied absolute yaw target
    uint32_t _yaw_target_ms;    // system time _guided_yaw_cd was last set (used for timeout)
    float _guided_yaw_cd;       // absolute yaw target in centi-degrees (0 = north, positive clockwise)

    // direct steering and throttle control
    bool _have_strthr;          // true if we have a valid direct steering and throttle inputs
```

---

### `Rover/mode_guided.cpp`

#### mode_guided.cpp — change 1 of 4 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, at line 1) — nothing here; 18 lines inserted after:

```cpp
#include "Rover.h"

bool ModeGuided::_enter()
{
```

**PATCHED** (lines 1–22):

```cpp
#include "Rover.h"

// set desired location and an independent absolute yaw target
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
```

#### mode_guided.cpp — change 2 of 4 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, at line 4) — nothing here; 3 lines inserted after:

```cpp

bool ModeGuided::_enter()
{
    // initialise submode to stop or loiter
    if (rover.is_boat()) {
        if (!start_loiter()) {
```

**PATCHED** (lines 20–28):

```cpp

bool ModeGuided::_enter()
{
    // a fresh entry to Guided must not inherit a yaw target from a previous one
    _have_yaw_target = false;

    // initialise submode to stop or loiter
    if (rover.is_boat()) {
        if (!start_loiter()) {
```

#### mode_guided.cpp — change 3 of 4 · **F10a+F9** · Clear latched lateral output / Independent yaw target

**ORIGINAL** (4.6.3, at line 21) — nothing here; 49 lines inserted after:

```cpp
    return true;
}

void ModeGuided::update()
{
    switch (_guided_mode) {
```

**PATCHED** (lines 40–94):

```cpp
    return true;
}

// clear lateral output on exit from Guided.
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
```

#### mode_guided.cpp — change 4 of 4 · **F9** · Independent yaw target

**The largest item, and a genuinely new control path.** In stock 4.6.3 a position target and a yaw target are mutually exclusive: `packet.yaw` is parsed into `target_yaw_cd`, but the `if (!pos_ignore)` branch consumes position only and every yaw consumer sits in a later `else if` that a position target can never reach. Adds a combined setter, mode state, and a staleness timeout so a stalled companion computer cannot leave the vehicle crabbing on a frozen heading.

**ORIGINAL** (4.6.3, at line 23) — nothing here; 3 lines inserted after:

```cpp

void ModeGuided::update()
{
    switch (_guided_mode) {
        case SubMode::WP:
        {
```

**PATCHED** (lines 91–99):

```cpp

void ModeGuided::update()
{
    // resolve the independent yaw target before navigating
    update_lateral_and_yaw_target();

    switch (_guided_mode) {
        case SubMode::WP:
        {
```

---

### `Rover/mode_hold.cpp`

#### mode_hold.cpp — change 1 of 1 · **F10a** · Clear latched lateral output

**The safety bug.** `_lateral` is a persistent member and, before autonomous modes could command it, the *only* thing that ever reset it was `ModeManual::_exit()`. `ModeGuided` has no `_exit()`, `ModeHold::update()` never touches lateral, and `AP_MotorsUGV::output()` zeroes `_throttle` on soft-disarm but not `_lateral`. Fence breach, RC/battery/GCS failsafe and crash check all switch to HOLD **while armed** — so a crabbing vehicle would keep crabbing indefinitely after the failsafe fired. Fixed in three places for defence in depth.

**ORIGINAL** (4.6.3, at line 17) — nothing here; 5 lines inserted after:

```cpp
    // hold position - stop motors and center steering
    g2.motors.set_throttle(throttle);
    g2.motors.set_steering(0.0f);
}
```

**PATCHED** (lines 15–23):

```cpp
    // hold position - stop motors and center steering
    g2.motors.set_throttle(throttle);
    g2.motors.set_steering(0.0f);
    // Stop lateral motion too.  HOLD is the mode every failsafe falls back to
    // (fence breach, RC loss, battery failsafe, crash check) and it is entered
    // while ARMED, so without this a vehicle that was crabbing would keep
    // crabbing indefinitely after the failsafe fired.
    g2.motors.set_lateral(0.0f);
}
```

---

### `libraries/APM_Control/AR_AttitudeControl.cpp`

#### AR_AttitudeControl.cpp — change 1 of 4 · **F2** · Lateral speed controller

`set_lateral()` takes a -100..100 *output*, not a speed. Something has to close the loop. Cloned from `get_throttle_out_speed()` with its own feed-forward pair, because sway drag on a hull is several times surge drag — the same output produces far less speed, so the throttle feed-forward gain is wrong by a large factor.

**ORIGINAL** (4.6.3, at line 36) — nothing here; 9 lines inserted after:

```cpp
#define AR_ATTCONTROL_THR_SPEED_IMAX    1.00f
#define AR_ATTCONTROL_THR_SPEED_D       0.00f
#define AR_ATTCONTROL_THR_SPEED_FILT    10.00f
#define AR_ATTCONTROL_PITCH_THR_P       1.80f
#define AR_ATTCONTROL_PITCH_THR_I       1.50f
#define AR_ATTCONTROL_PITCH_THR_D       0.03f
```

**PATCHED** (lines 34–48):

```cpp
#define AR_ATTCONTROL_THR_SPEED_IMAX    1.00f
#define AR_ATTCONTROL_THR_SPEED_D       0.00f
#define AR_ATTCONTROL_THR_SPEED_FILT    10.00f
// Lateral (sway) speed controller defaults.  Deliberately softer than the
// throttle speed controller: on a displacement hull, sway drag is several times
// surge drag, so the same output produces far less speed and an aggressive gain
// here integrates into saturation quickly.  Tune on the water.
#define AR_ATTCONTROL_LAT_SPEED_P       0.20f
#define AR_ATTCONTROL_LAT_SPEED_I       0.20f
#define AR_ATTCONTROL_LAT_SPEED_D       0.00f
#define AR_ATTCONTROL_LAT_SPEED_IMAX    1.00f
#define AR_ATTCONTROL_LAT_SPEED_FILT    10.00f
#define AR_ATTCONTROL_PITCH_THR_P       1.80f
#define AR_ATTCONTROL_PITCH_THR_I       1.50f
#define AR_ATTCONTROL_PITCH_THR_D       0.03f
```

#### AR_AttitudeControl.cpp — change 2 of 4 · **F2** · Lateral speed controller

`set_lateral()` takes a -100..100 *output*, not a speed. Something has to close the loop. Cloned from `get_throttle_out_speed()` with its own feed-forward pair, because sway drag on a hull is several times surge drag — the same output produces far less speed, so the throttle feed-forward gain is wrong by a large factor.

**ORIGINAL** (4.6.3, at line 566) — nothing here; 30 lines inserted after:

```cpp
    // @User: Standard
    AP_GROUPINFO("_BAL_LIM_THR", 15, AR_AttitudeControl, _pitch_limit_throttle_thresh, AR_ATTCONTROL_PITCH_LIM_THR_THRESH),

    AP_GROUPEND
};

```

**PATCHED** (lines 573–608):

```cpp
    // @User: Standard
    AP_GROUPINFO("_BAL_LIM_THR", 15, AR_AttitudeControl, _pitch_limit_throttle_thresh, AR_ATTCONTROL_PITCH_LIM_THR_THRESH),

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
    AP_GROUPINFO("_LAT_SPD_MAX", 19, AR_AttitudeControl, _lat_speed_max, 0.0f),

    AP_GROUPEND
};

```

#### AR_AttitudeControl.cpp — change 3 of 4 · **F2** · Lateral speed controller

`set_lateral()` takes a -100..100 *output*, not a speed. Something has to close the loop. Cloned from `get_throttle_out_speed()` with its own feed-forward pair, because sway drag on a hull is several times surge drag — the same output produces far less speed, so the throttle feed-forward gain is wrong by a large factor.

**ORIGINAL** (4.6.3, at line 573) — nothing here; 1 lines inserted after:

```cpp
    _steer_angle_p(AR_ATTCONTROL_STEER_ANG_P),
    _steer_rate_pid(AR_ATTCONTROL_STEER_RATE_P, AR_ATTCONTROL_STEER_RATE_I, AR_ATTCONTROL_STEER_RATE_D, AR_ATTCONTROL_STEER_RATE_FF, AR_ATTCONTROL_STEER_RATE_IMAX, 0.0f, AR_ATTCONTROL_STEER_RATE_FILT, 0.0f),
    _throttle_speed_pid(AR_ATTCONTROL_THR_SPEED_P, AR_ATTCONTROL_THR_SPEED_I, AR_ATTCONTROL_THR_SPEED_D, 0.0f, AR_ATTCONTROL_THR_SPEED_IMAX, 0.0f, AR_ATTCONTROL_THR_SPEED_FILT, 0.0f),
    _pitch_to_throttle_pid(AR_ATTCONTROL_PITCH_THR_P, AR_ATTCONTROL_PITCH_THR_I, AR_ATTCONTROL_PITCH_THR_D, 0.0f, AR_ATTCONTROL_PITCH_THR_IMAX, 0.0f, AR_ATTCONTROL_PITCH_THR_FILT, 0.0f),
    _sailboat_heel_pid(AR_ATTCONTROL_HEEL_SAIL_P, AR_ATTCONTROL_HEEL_SAIL_I, AR_ATTCONTROL_HEEL_SAIL_D, 0.0f, AR_ATTCONTROL_HEEL_SAIL_IMAX, 0.0f, AR_ATTCONTROL_HEEL_SAIL_FILT, 0.0f)
{
```

**PATCHED** (lines 610–616):

```cpp
    _steer_angle_p(AR_ATTCONTROL_STEER_ANG_P),
    _steer_rate_pid(AR_ATTCONTROL_STEER_RATE_P, AR_ATTCONTROL_STEER_RATE_I, AR_ATTCONTROL_STEER_RATE_D, AR_ATTCONTROL_STEER_RATE_FF, AR_ATTCONTROL_STEER_RATE_IMAX, 0.0f, AR_ATTCONTROL_STEER_RATE_FILT, 0.0f),
    _throttle_speed_pid(AR_ATTCONTROL_THR_SPEED_P, AR_ATTCONTROL_THR_SPEED_I, AR_ATTCONTROL_THR_SPEED_D, 0.0f, AR_ATTCONTROL_THR_SPEED_IMAX, 0.0f, AR_ATTCONTROL_THR_SPEED_FILT, 0.0f),
    _lateral_speed_pid(AR_ATTCONTROL_LAT_SPEED_P, AR_ATTCONTROL_LAT_SPEED_I, AR_ATTCONTROL_LAT_SPEED_D, 0.0f, AR_ATTCONTROL_LAT_SPEED_IMAX, 0.0f, AR_ATTCONTROL_LAT_SPEED_FILT, 0.0f),
    _pitch_to_throttle_pid(AR_ATTCONTROL_PITCH_THR_P, AR_ATTCONTROL_PITCH_THR_I, AR_ATTCONTROL_PITCH_THR_D, 0.0f, AR_ATTCONTROL_PITCH_THR_IMAX, 0.0f, AR_ATTCONTROL_PITCH_THR_FILT, 0.0f),
    _sailboat_heel_pid(AR_ATTCONTROL_HEEL_SAIL_P, AR_ATTCONTROL_HEEL_SAIL_I, AR_ATTCONTROL_HEEL_SAIL_D, 0.0f, AR_ATTCONTROL_HEEL_SAIL_IMAX, 0.0f, AR_ATTCONTROL_HEEL_SAIL_FILT, 0.0f)
{
```

#### AR_AttitudeControl.cpp — change 4 of 4 · **F1+F2** · Body-frame lateral speed measurement / Lateral speed controller

**ORIGINAL** (4.6.3, at line 997) — nothing here; 90 lines inserted after:

```cpp
    return true;
}

float AR_AttitudeControl::get_decel_max() const
{
    if (is_positive(_throttle_decel_max)) {
```

**PATCHED** (lines 1035–1130):

```cpp
    return true;
}

// get lateral (sway) speed in m/s in the body frame.  positive is to starboard.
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

float AR_AttitudeControl::get_decel_max() const
{
    if (is_positive(_throttle_decel_max)) {
```

---

### `libraries/APM_Control/AR_AttitudeControl.h`

#### AR_AttitudeControl.h — change 1 of 4 · **F1+F5+F2** · Body-frame lateral speed measurement / Turn rate from yaw error / Lateral speed controller

**ORIGINAL** (4.6.3, at line 111) — nothing here; 35 lines inserted after:

```cpp
    // get forward speed in m/s (earth-frame horizontal velocity but only along vehicle x-axis).  returns true on success
    bool get_forward_speed(float &speed) const;

    // get throttle/speed controller maximum acceleration (also used for deceleration)
    float get_accel_max() const { return MAX(_throttle_accel_max, 0.0f); }

```

**PATCHED** (lines 109–149):

```cpp
    // get forward speed in m/s (earth-frame horizontal velocity but only along vehicle x-axis).  returns true on success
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
    float get_steer_rate_max_rads() const { return radians(_steer_rate_max); }

    // get throttle/speed controller maximum acceleration (also used for deceleration)
    float get_accel_max() const { return MAX(_throttle_accel_max, 0.0f); }

```

#### AR_AttitudeControl.h — change 2 of 4 · **F2** · Lateral speed controller

`set_lateral()` takes a -100..100 *output*, not a speed. Something has to close the loop. Cloned from `get_throttle_out_speed()` with its own feed-forward pair, because sway drag on a hull is several times surge drag — the same output produces far less speed, so the throttle feed-forward gain is wrong by a large factor.

**ORIGINAL** (4.6.3, at line 146) — nothing here; 4 lines inserted after:

```cpp
    AC_P     _steer_angle_p;        // steering angle controller
    AC_PID   _steer_rate_pid;       // steering rate controller
    AC_PID   _throttle_speed_pid;   // throttle speed controller
    AC_PID   _pitch_to_throttle_pid;// balancebot pitch controller
    AP_Float _pitch_to_throttle_ff; // balancebot feed forward from current pitch angle
    AP_Float _pitch_limit_tc;       // balancebot pitch limit protection time constant
```

**PATCHED** (lines 179–188):

```cpp
    AC_P     _steer_angle_p;        // steering angle controller
    AC_PID   _steer_rate_pid;       // steering rate controller
    AC_PID   _throttle_speed_pid;   // throttle speed controller
    AC_PID   _lateral_speed_pid;    // lateral (sway) speed controller, omni frames only
    AP_Float _lat_cruise_speed;     // lateral speed at which _lat_cruise_out is achieved (feed-forward reference)
    AP_Float _lat_cruise_out;       // lateral output (0~1) achieved at _lat_cruise_speed
    AP_Float _lat_speed_max;        // maximum commandable lateral speed in m/s
    AC_PID   _pitch_to_throttle_pid;// balancebot pitch controller
    AP_Float _pitch_to_throttle_ff; // balancebot feed forward from current pitch angle
    AP_Float _pitch_limit_tc;       // balancebot pitch limit protection time constant
```

#### AR_AttitudeControl.h — change 3 of 4 · **F2** · Lateral speed controller

`set_lateral()` takes a -100..100 *output*, not a speed. Something has to close the loop. Cloned from `get_throttle_out_speed()` with its own feed-forward pair, because sway drag on a hull is several times surge drag — the same output produces far less speed, so the throttle feed-forward gain is wrong by a large factor.

**ORIGINAL** (4.6.3, at line 169) — nothing here; 2 lines inserted after:

```cpp

    // throttle control
    uint32_t _speed_last_ms;        // system time of last call to get_throttle_out_speed
    float    _desired_speed;        // last recorded desired speed
    uint32_t _stop_last_ms;         // system time the vehicle was at a complete stop
    bool     _throttle_limit_low;   // throttle output was limited from going too low (used to reduce i-term buildup)
```

**PATCHED** (lines 206–213):

```cpp

    // throttle control
    uint32_t _speed_last_ms;        // system time of last call to get_throttle_out_speed
    uint32_t _lat_speed_last_ms;    // system time of last call to get_lateral_out_speed
    float    _desired_lat_speed;    // last acceleration-limited lateral speed target in m/s
    float    _desired_speed;        // last recorded desired speed
    uint32_t _stop_last_ms;         // system time the vehicle was at a complete stop
    bool     _throttle_limit_low;   // throttle output was limited from going too low (used to reduce i-term buildup)
```

#### AR_AttitudeControl.h — change 4 of 4 · **F2** · Lateral speed controller

`set_lateral()` takes a -100..100 *output*, not a speed. Something has to close the loop. Cloned from `get_throttle_out_speed()` with its own feed-forward pair, because sway drag on a hull is several times surge drag — the same output produces far less speed, so the throttle feed-forward gain is wrong by a large factor.

**ORIGINAL** (4.6.3, at line 174) — nothing here; 1 lines inserted after:

```cpp
    bool     _throttle_limit_low;   // throttle output was limited from going too low (used to reduce i-term buildup)
    bool     _throttle_limit_high;  // throttle output was limited from going too high (used to reduce i-term buildup)
    AP_PIDInfo _throttle_speed_pid_info;   // local copy of throttle_speed controller's PID info to allow reporting of unusual FF

    // balancebot pitch control
    uint32_t _balance_last_ms = 0;  // system time that get_throttle_out_from_pitch was last called
```

**PATCHED** (lines 213–219):

```cpp
    bool     _throttle_limit_low;   // throttle output was limited from going too low (used to reduce i-term buildup)
    bool     _throttle_limit_high;  // throttle output was limited from going too high (used to reduce i-term buildup)
    AP_PIDInfo _throttle_speed_pid_info;   // local copy of throttle_speed controller's PID info to allow reporting of unusual FF
    AP_PIDInfo _lateral_speed_pid_info;    // local copy of lateral_speed controller's PID info

    // balancebot pitch control
    uint32_t _balance_last_ms = 0;  // system time that get_throttle_out_from_pitch was last called
```

---

### `libraries/APM_Control/AR_PosControl.cpp`

#### AR_PosControl.cpp — change 1 of 7 · **F9+F3** · Independent yaw target / Expose lateral speed from the position controller

**ORIGINAL** (4.6.3, at line 100) — nothing here; 17 lines inserted after:

```cpp
    // @User: Advanced
    AP_SUBGROUPINFO(_pid_vel, "_VEL_", 2, AR_PosControl, AC_PID_2D),

    AP_GROUPEND
};

```

**PATCHED** (lines 98–120):

```cpp
    // @User: Advanced
    AP_SUBGROUPINFO(_pid_vel, "_VEL_", 2, AR_PosControl, AC_PID_2D),

    // @Param: _LAT_ENABLE
    // @DisplayName: Position controller lateral output enable
    // @Description: Enables lateral (sway) output from the position controller on omnidirectional frames. When enabled the position controller resolves its velocity target into the body frame and commands BOTH forward and lateral motion, so the vehicle can translate sideways instead of turning to face its target. Has no effect on frames that cannot move laterally. Leave disabled unless the vehicle is an omni frame that has been tuned for lateral control.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("_LAT_ENABLE", 3, AR_PosControl, _lat_enable_param, 0),

    // @Param: _LAT_TIMEOUT
    // @DisplayName: Lateral control yaw target timeout
    // @Description: Seconds after which an independent yaw target that has not been refreshed is discarded, reverting the vehicle to path-tangent heading. Prevents a stalled companion computer from leaving the vehicle crabbing on a frozen heading. Zero disables the timeout, which is not recommended.
    // @Units: s
    // @Range: 0 30
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("_LAT_TIMEOUT", 4, AR_PosControl, _lat_yaw_timeout, 2.0f),

    AP_GROUPEND
};

```

#### AR_PosControl.cpp — change 2 of 7 · **F3** · Expose lateral speed from the position controller

**The core change.** `AR_PosControl::update()` already rotates its velocity target into the body frame, takes the forward component, and throws the lateral one away. That discarded value has already been speed-limited and passed through `AC_Avoid::adjust_velocity()` — full 2D fence and proximity correction. Capturing it is what gives lateral motion the same protection the forward axis has.

**ORIGINAL** (4.6.3, at line 123) — nothing here; 4 lines inserted after:

```cpp
        _desired_speed = _atc.get_desired_speed_accel_limited(0.0f, dt);
        _desired_lat_accel = 0.0f;
        _desired_turn_rate_rads = 0.0f;
        return;
    }

```

**PATCHED** (lines 138–147):

```cpp
        _desired_speed = _atc.get_desired_speed_accel_limited(0.0f, dt);
        _desired_lat_accel = 0.0f;
        _desired_turn_rate_rads = 0.0f;
        // A stale lateral target is exactly as dangerous as a stale throttle
        // target: without this the vehicle keeps crabbing after the position
        // controller has given up.
        _desired_lat_speed = 0.0f;
        return;
    }

```

#### AR_PosControl.cpp — change 3 of 7 · **F3** · Expose lateral speed from the position controller

**The core change.** `AR_PosControl::update()` already rotates its velocity target into the body frame, takes the forward component, and throws the lateral one away. That discarded value has already been speed-limited and passed through `AC_Avoid::adjust_velocity()` — full 2D fence and proximity correction. Capturing it is what gives lateral motion the same protection the forward axis has.

**ORIGINAL** (4.6.3, at line 198) — nothing here; 10 lines inserted after:

```cpp
    // rotate target velocity from earth-frame to body frame
    const Vector2f vel_target_FR = AP::ahrs().earth_to_body2D(_vel_target);

    // desired speed is normally the forward component (only) of the target velocity
    float des_speed = vel_target_FR.x;
    if (!stopping) {
```

**PATCHED** (lines 217–232):

```cpp
    // rotate target velocity from earth-frame to body frame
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
```

#### AR_PosControl.cpp — change 4 of 7 · **F4** · Gate the non-holonomic turn-speed floor

The minimum-turn-speed floor is a **non-holonomic** concept: the slowest you can go and still round a corner of radius `_turn_radius`. While crabbing, forward speed is legitimately near zero and there is no corner. Left in place, it forces phantom forward creep on a pure-sway command.

**ORIGINAL** (4.6.3, lines 198–204):

```cpp

    // desired speed is normally the forward component (only) of the target velocity
    float des_speed = vel_target_FR.x;
    if (!stopping) {
        // do not let target speed fall below the minimum turn speed unless the vehicle is slowing down
        const float abs_des_speed_min = MIN(_vel_target.length(), turn_speed_min);
        if (_reversed != backing_up) {
```

**PATCHED** (lines 229–235):

```cpp

    // desired speed is normally the forward component (only) of the target velocity
    float des_speed = vel_target_FR.x;
    if (!stopping && !lateral_active) {
        // do not let target speed fall below the minimum turn speed unless the vehicle is slowing down
        //
        // NOTE: this floor is a NON-HOLONOMIC concept -- it is the slowest the
```

#### AR_PosControl.cpp — change 5 of 7 · **—** · supporting change

**ORIGINAL** (4.6.3, at line 202) — nothing here; 6 lines inserted after:

```cpp
    float des_speed = vel_target_FR.x;
    if (!stopping) {
        // do not let target speed fall below the minimum turn speed unless the vehicle is slowing down
        const float abs_des_speed_min = MIN(_vel_target.length(), turn_speed_min);
        if (_reversed != backing_up) {
            // if reversed or backing up desired speed will be negative
```

**PATCHED** (lines 231–242):

```cpp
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
```

#### AR_PosControl.cpp — change 6 of 7 · **—** · supporting change

**ORIGINAL** (4.6.3, lines 210–216):

```cpp
    }
    _desired_speed = _atc.get_desired_speed_accel_limited(des_speed, dt);

    // calculate turn rate from desired lateral acceleration
    _desired_lat_accel = stopping ? 0 : accel_target_FR.y;
    _desired_turn_rate_rads = _atc.get_turn_rate_from_lat_accel(_desired_lat_accel, _desired_speed);
}
```

**PATCHED** (lines 247–253):

```cpp
    }
    _desired_speed = _atc.get_desired_speed_accel_limited(des_speed, dt);

    // calculate turn rate
    _desired_lat_accel = stopping ? 0 : accel_target_FR.y;
    if (lateral_active && _have_yaw_target) {
        // Independent yaw: steer to the commanded heading rather than to the
```

#### AR_PosControl.cpp — change 7 of 7 · **F5** · Turn rate from yaw error

Turn rate was derived from `accel_target_FR.y`, the path-follower's cross-axis demand. If that same lateral demand is now served by *translation*, consuming it as a turn rate too applies the correction twice — the vehicle crabs **and** rotates to fix one error, then overshoots.

**ORIGINAL** (4.6.3, lines 212–218):

```cpp

    // calculate turn rate from desired lateral acceleration
    _desired_lat_accel = stopping ? 0 : accel_target_FR.y;
    _desired_turn_rate_rads = _atc.get_turn_rate_from_lat_accel(_desired_lat_accel, _desired_speed);
}

// true if update has been called recently
```

**PATCHED** (lines 249–267):

```cpp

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
    }
}

// true if update has been called recently
```

---

### `libraries/APM_Control/AR_PosControl.h`

#### AR_PosControl.h — change 1 of 2 · **F9+F3** · Independent yaw target / Expose lateral speed from the position controller

**ORIGINAL** (4.6.3, at line 63) — nothing here; 24 lines inserted after:

```cpp
    float get_desired_speed() const { return _desired_speed; }
    float get_desired_turn_rate_rads() const { return _desired_turn_rate_rads; }
    float get_desired_lat_accel() const { return _desired_lat_accel; }

    // get position target
    const Vector2p& get_pos_target() const { return _pos_target; }
```

**PATCHED** (lines 61–90):

```cpp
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
    bool have_target_yaw() const { return _have_yaw_target; }

    // seconds after which an un-refreshed yaw target is discarded (PSC_LAT_TIMEOUT)
    float get_yaw_timeout() const { return _lat_yaw_timeout; }

    // get position target
    const Vector2p& get_pos_target() const { return _pos_target; }
```

#### AR_PosControl.h — change 2 of 2 · **F9+F3** · Independent yaw target / Expose lateral speed from the position controller

**ORIGINAL** (4.6.3, at line 129) — nothing here; 6 lines inserted after:

```cpp
    float _desired_speed;           // desired forward_back speed in m/s
    float _desired_turn_rate_rads;  // desired turn-rate in rad/sec (negative is counter clockwise, positive is clockwise)
    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)

    // ekf reset handling
    uint32_t _ekf_xy_reset_ms;      // system time of last recorded ekf xy position reset
```

**PATCHED** (lines 151–162):

```cpp
    float _desired_speed;           // desired forward_back speed in m/s
    float _desired_turn_rate_rads;  // desired turn-rate in rad/sec (negative is counter clockwise, positive is clockwise)
    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_lat_speed;       // desired lateral (sway) speed in m/s, positive to starboard
    bool  _lateral_enabled;         // true if the caller wants lateral output this iteration
    bool  _have_yaw_target;         // true if _target_yaw_rad holds a valid absolute yaw target
    float _target_yaw_rad;          // absolute yaw target in radians (0=north, positive clockwise)
    AP_Int8 _lat_enable_param;      // PSC_LAT_ENABLE: master enable for lateral output
    AP_Float _lat_yaw_timeout;      // PSC_LAT_TIMEOUT: seconds before a stale yaw target is discarded

    // ekf reset handling
    uint32_t _ekf_xy_reset_ms;      // system time of last recorded ekf xy position reset
```

---

### `libraries/AR_Motors/AP_MotorsUGV.cpp`

#### AP_MotorsUGV.cpp — change 1 of 4 · **F10b** · Slew-limit the lateral output

`MOT_SLEWRATE` is applied inside `slew_limit_throttle()` to `_throttle` only, so lateral was unrated and could step full-scale in one iteration.

**ORIGINAL** (4.6.3, at line 119) — nothing here; 9 lines inserted after:

```cpp
    // @Range: 1.0 10.0
    // @User: Advanced
    AP_GROUPINFO("THST_ASYM", 14, AP_MotorsUGV, _thrust_asymmetry, 1.0f),

    AP_GROUPEND
};
```

**PATCHED** (lines 117–131):

```cpp
    // @Range: 1.0 10.0
    // @User: Advanced
    AP_GROUPINFO("THST_ASYM", 14, AP_MotorsUGV, _thrust_asymmetry, 1.0f),

    // @Param: LAT_SLEW
    // @DisplayName: Lateral slew rate
    // @Description: Maximum rate of change of the lateral (sway) output on omnidirectional frames, in percent per second. MOT_SLEWRATE applies only to the throttle output and does not cover lateral. Zero disables the limit.
    // @Units: %/s
    // @Range: 0 1000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("LAT_SLEW", 15, AP_MotorsUGV, _lat_slew_rate, 200),

    AP_GROUPEND
};
```

#### AP_MotorsUGV.cpp — change 2 of 4 · **F10a** · Clear latched lateral output

**The safety bug.** `_lateral` is a persistent member and, before autonomous modes could command it, the *only* thing that ever reset it was `ModeManual::_exit()`. `ModeGuided` has no `_exit()`, `ModeHold::update()` never touches lateral, and `AP_MotorsUGV::output()` zeroes `_throttle` on soft-disarm but not `_lateral`. Fence breach, RC/battery/GCS failsafe and crash check all switch to HOLD **while armed** — so a crabbing vehicle would keep crabbing indefinitely after the failsafe fired. Fixed in three places for defence in depth.

**ORIGINAL** (4.6.3, at line 317) — nothing here; 10 lines inserted after:

```cpp
    if (!hal.util->get_soft_armed()) {
        armed = false;
        _throttle = 0.0f;
    }

    // clear limit flags
```

**PATCHED** (lines 324–339):

```cpp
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
    }

    // clear limit flags
```

#### AP_MotorsUGV.cpp — change 3 of 4 · **F10b** · Slew-limit the lateral output

`MOT_SLEWRATE` is applied inside `slew_limit_throttle()` to `_throttle` only, so lateral was unrated and could step full-scale in one iteration.

**ORIGINAL** (4.6.3, at line 328) — nothing here; 5 lines inserted after:

```cpp

    // slew limit throttle
    slew_limit_throttle(dt);

    // output for regular steering/throttle style frames
    output_regular(armed, ground_speed, _steering, _throttle);
```

**PATCHED** (lines 345–355):

```cpp

    // slew limit throttle
    slew_limit_throttle(dt);

    // slew limit lateral.  MOT_SLEWRATE deliberately does NOT cover lateral --
    // it is applied inside slew_limit_throttle() to _throttle only -- so an
    // unrated lateral command could step full-scale in a single iteration.
    slew_limit_lateral(dt);

    // output for regular steering/throttle style frames
    output_regular(armed, ground_speed, _steering, _throttle);
```

#### AP_MotorsUGV.cpp — change 4 of 4 · **F10b** · Slew-limit the lateral output

`MOT_SLEWRATE` is applied inside `slew_limit_throttle()` to `_throttle` only, so lateral was unrated and could step full-scale in one iteration.

**ORIGINAL** (4.6.3, at line 1073) — nothing here; 16 lines inserted after:

```cpp
    _throttle_prev = _throttle;
}

// set limits based on steering and throttle input
void AP_MotorsUGV::set_limits_from_input(bool armed, float steering, float throttle)
{
```

**PATCHED** (lines 1095–1116):

```cpp
    _throttle_prev = _throttle;
}

// slew limit lateral output for one iteration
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
void AP_MotorsUGV::set_limits_from_input(bool armed, float steering, float throttle)
{
```

---

### `libraries/AR_Motors/AP_MotorsUGV.h`

#### AP_MotorsUGV.h — change 1 of 3 · **F10b** · Slew-limit the lateral output

`MOT_SLEWRATE` is applied inside `slew_limit_throttle()` to `_throttle` only, so lateral was unrated and could step full-scale in one iteration.

**ORIGINAL** (4.6.3, at line 185) — nothing here; 3 lines inserted after:

```cpp
    // slew limit throttle for one iteration
    void slew_limit_throttle(float dt);

    // set limits based on steering and throttle input
    void set_limits_from_input(bool armed, float steering, float throttle);

```

**PATCHED** (lines 183–191):

```cpp
    // slew limit throttle for one iteration
    void slew_limit_throttle(float dt);

    // slew limit lateral output for one iteration
    void slew_limit_lateral(float dt);

    // set limits based on steering and throttle input
    void set_limits_from_input(bool armed, float steering, float throttle);

```

#### AP_MotorsUGV.h — change 2 of 3 · **F10b** · Slew-limit the lateral output

`MOT_SLEWRATE` is applied inside `slew_limit_throttle()` to `_throttle` only, so lateral was unrated and could step full-scale in one iteration.

**ORIGINAL** (4.6.3, at line 204) — nothing here; 1 lines inserted after:

```cpp
    AP_Int8 _pwm_freq;  // PWM output freq for brushed motors
    AP_Int8 _disarm_disable_pwm;    // disable PWM output while disarmed
    AP_Int16 _slew_rate; // slew rate expressed as a percentage / second
    AP_Int8 _throttle_min; // throttle minimum percentage
    AP_Int8 _throttle_max; // throttle maximum percentage
    AP_Float _thrust_curve_expo; // thrust curve exponent from -1 to +1 with 0 being linear
```

**PATCHED** (lines 205–211):

```cpp
    AP_Int8 _pwm_freq;  // PWM output freq for brushed motors
    AP_Int8 _disarm_disable_pwm;    // disable PWM output while disarmed
    AP_Int16 _slew_rate; // slew rate expressed as a percentage / second
    AP_Int16 _lat_slew_rate; // lateral slew rate as a percentage / second (MOT_SLEWRATE covers throttle only)
    AP_Int8 _throttle_min; // throttle minimum percentage
    AP_Int8 _throttle_max; // throttle maximum percentage
    AP_Float _thrust_curve_expo; // thrust curve exponent from -1 to +1 with 0 being linear
```

#### AP_MotorsUGV.h — change 3 of 3 · **F10b** · Slew-limit the lateral output

`MOT_SLEWRATE` is applied inside `slew_limit_throttle()` to `_throttle` only, so lateral was unrated and could step full-scale in one iteration.

**ORIGINAL** (4.6.3, at line 216) — nothing here; 1 lines inserted after:

```cpp
    float   _steering;  // requested steering as a value from -4500 to +4500
    float   _throttle;  // requested throttle as a value from -100 to 100
    float   _throttle_prev; // throttle input from previous iteration
    bool    _scale_steering = true; // true if we should scale steering by speed or angle
    float   _lateral;  // requested lateral input as a value from -100 to +100
    float   _roll;      // requested roll as a value from -1 to +1
```

**PATCHED** (lines 218–224):

```cpp
    float   _steering;  // requested steering as a value from -4500 to +4500
    float   _throttle;  // requested throttle as a value from -100 to 100
    float   _throttle_prev; // throttle input from previous iteration
    float   _lateral_prev;  // lateral input from previous iteration (for slew limiting)
    bool    _scale_steering = true; // true if we should scale steering by speed or angle
    float   _lateral;  // requested lateral input as a value from -100 to +100
    float   _roll;      // requested roll as a value from -1 to +1
```

---

### `libraries/AR_WPNav/AR_WPNav.cpp`

#### AR_WPNav.cpp — change 1 of 2 · **F6** · Suppress pivot turns while crabbing

**The blocker that silently destroys crabbing.** `have_skid_steering()` returns true for omni frames, so pivots are enabled by default on exactly the vehicles that want to crab. `AR_PivotTurn` activates whenever heading error exceeds `PIVOT_ANGLE` — and under an independent yaw target a large heading error against the path bearing is the *normal, intended* state. Left enabled, the vehicle enters a pivot nearly every iteration, zeroes its speed and spins in place. It presents as a controller tuning problem and is not one.

**ORIGINAL** (4.6.3, lines 512–518):

```cpp

    // handle pivot turns
    if (_pivot.active()) {
        // decelerate to zero
        _desired_speed_limited = _atc.get_desired_speed_accel_limited(0.0f, dt);
        _desired_heading_cd = _reversed ? wrap_360_cd(oa_wp_bearing_cd() + 18000) : oa_wp_bearing_cd();
        _desired_turn_rate_rads = is_zero(_desired_speed_limited) ? _pivot.get_turn_rate_rads(_desired_heading_cd * 0.01, dt) : 0;
```

**PATCHED** (lines 512–522):

```cpp

    // handle pivot turns
    if (_pivot.active()) {
        // decelerate to zero.
        // Also drop any lateral demand: a pivot is a stationary rotation, and
        // leaking a stale sway command into it would translate the vehicle
        // while it spins.
        _desired_lat_speed = 0.0f;
        _desired_speed_limited = _atc.get_desired_speed_accel_limited(0.0f, dt);
        _desired_heading_cd = _reversed ? wrap_360_cd(oa_wp_bearing_cd() + 18000) : oa_wp_bearing_cd();
        _desired_turn_rate_rads = is_zero(_desired_speed_limited) ? _pivot.get_turn_rate_rads(_desired_heading_cd * 0.01, dt) : 0;
```

#### AR_WPNav.cpp — change 2 of 2 · **F7** · Relay lateral speed through AR_WPNav

Plumbing: `AR_WPNav` wraps `AR_PosControl` and is what the vehicle layer talks to, so the new output has to be relayed. Also zeroed inside the pivot branch so a suppressed-then-reactivated pivot cannot leak a stale sway command into a stationary rotation.

**ORIGINAL** (4.6.3, at line 523) — nothing here; 1 lines inserted after:

```cpp
        _desired_speed_limited = _pos_control.get_desired_speed();
        _desired_turn_rate_rads = _pos_control.get_desired_turn_rate_rads();
        _desired_lat_accel = _pos_control.get_desired_lat_accel();
    }
}

```

**PATCHED** (lines 525–531):

```cpp
        _desired_speed_limited = _pos_control.get_desired_speed();
        _desired_turn_rate_rads = _pos_control.get_desired_turn_rate_rads();
        _desired_lat_accel = _pos_control.get_desired_lat_accel();
        _desired_lat_speed = _pos_control.get_desired_lat_speed();
    }
}

```

---

### `libraries/AR_WPNav/AR_WPNav.h`

#### AR_WPNav.h — change 1 of 3 · **F7** · Relay lateral speed through AR_WPNav

Plumbing: `AR_WPNav` wraps `AR_PosControl` and is what the vehicle layer talks to, so the new output has to be relayed. Also zeroed inside the pivot branch so a suppressed-then-reactivated pivot cannot leak a stale sway command into a stationary rotation.

**ORIGINAL** (4.6.3, at line 40) — nothing here; 10 lines inserted after:

```cpp

    // get desired lateral acceleration (for reporting purposes only because will be zero during pivot turns)
    float get_lat_accel() const { return _desired_lat_accel; }

    // set desired location and (optionally) next_destination
    // next_destination should be provided if known to allow smooth cornering
```

**PATCHED** (lines 38–53):

```cpp

    // get desired lateral acceleration (for reporting purposes only because will be zero during pivot turns)
    float get_lat_accel() const { return _desired_lat_accel; }

    // return desired lateral (sway) speed in m/s.  positive is to starboard.
    float get_lat_speed() const { return _desired_lat_speed; }

    // enable/disable lateral output and set the absolute yaw target.
    // Passed straight through to the position controller.
    void set_lateral_enabled(bool enabled) { _pos_control.set_lateral_enabled(enabled); }
    void set_target_yaw_rad(float yaw_rad) { _pos_control.set_target_yaw_rad(yaw_rad); }
    void clear_target_yaw() { _pos_control.clear_target_yaw(); }
    bool lateral_enabled() const { return _pos_control.get_lateral_enabled(); }

    // set desired location and (optionally) next_destination
    // next_destination should be provided if known to allow smooth cornering
```

#### AR_WPNav.h — change 2 of 3 · **F7** · Relay lateral speed through AR_WPNav

Plumbing: `AR_WPNav` wraps `AR_PosControl` and is what the vehicle layer talks to, so the new output has to be relayed. Also zeroed inside the pivot branch so a suppressed-then-reactivated pivot cannot leak a stale sway command into a stationary rotation.

**ORIGINAL** (4.6.3, at line 187) — nothing here; 1 lines inserted after:

```cpp
    float _desired_speed_limited;   // desired speed (above) but accel/decel limited
    float _desired_turn_rate_rads;  // desired turn-rate in rad/sec (negative is counter clockwise, positive is clockwise)
    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_heading_cd;      // desired heading (back towards line between origin and destination)
    float _wp_bearing_cd;           // heading to waypoint in centi-degrees
    float _cross_track_error;       // cross track error (in meters).  distance from current position to closest point on line between origin and destination
```

**PATCHED** (lines 195–201):

```cpp
    float _desired_speed_limited;   // desired speed (above) but accel/decel limited
    float _desired_turn_rate_rads;  // desired turn-rate in rad/sec (negative is counter clockwise, positive is clockwise)
    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_lat_speed;       // desired lateral (sway) speed in m/s, positive to starboard
    float _desired_heading_cd;      // desired heading (back towards line between origin and destination)

    float _wp_bearing_cd;           // heading to waypoint in centi-degrees
```

#### AR_WPNav.h — change 3 of 3 · **—** · supporting change

**ORIGINAL** (4.6.3, at line 188) — nothing here; 1 lines inserted after:

```cpp
    float _desired_turn_rate_rads;  // desired turn-rate in rad/sec (negative is counter clockwise, positive is clockwise)
    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_heading_cd;      // desired heading (back towards line between origin and destination)
    float _wp_bearing_cd;           // heading to waypoint in centi-degrees
    float _cross_track_error;       // cross track error (in meters).  distance from current position to closest point on line between origin and destination

```

**PATCHED** (lines 197–203):

```cpp
    float _desired_lat_accel;       // desired lateral acceleration (for reporting only)
    float _desired_lat_speed;       // desired lateral (sway) speed in m/s, positive to starboard
    float _desired_heading_cd;      // desired heading (back towards line between origin and destination)

    float _wp_bearing_cd;           // heading to waypoint in centi-degrees
    float _cross_track_error;       // cross track error (in meters).  distance from current position to closest point on line between origin and destination

```

---
