#ifndef SRC_FC_MANAGERS_ALTITUDE_ALTITUDEMANAGER_H_
#define SRC_FC_MANAGERS_ALTITUDE_ALTITUDEMANAGER_H_

#include <sys/_stdint.h>
#include "AltitudeCommon.h"

uint8_t initAltitudeManager(void);
float getAltitudeMaxVerticalSpeed(void);   // m/s, desired alt velocity from CALIB_PROP_ALT_HOLD_SPEED_ADDR
void doAltitudeManagement(void);
void resetAltitudeManager(void);

//Baro reading frequency
#define ALTITUDE_SENSOR_READ_FREQUENCY 200.0f
#define ALTITUDE_SENSOR_READ_PERIOD 1.0f/ALTITUDE_SENSOR_READ_FREQUENCY

#define ALTITUDE_MANAGEMENT_TASK_FREQUENCY 1000
#define ALTITUDE_MANAGEMENT_TASK_PERIOD 1.0f/ALTITUDE_MANAGEMENT_TASK_FREQUENCY

#define ALTITUDE_MANAGEMENT_VEL_TASK_FREQUENCY 800
#define ALTITUDE_MANAGEMENT_VEL_TASK_PERIOD 1.0f/ALTITUDE_MANAGEMENT_VEL_TASK_FREQUENCY

#define ALTITUDE_MANAGEMENT_ALT_TASK_FREQUENCY 100
#define ALTITUDE_MANAGEMENT_ALT_TASK_PERIOD 1.0f/ALTITUDE_MANAGEMENT_ALT_TASK_FREQUENCY

#define ALT_MGR_MANUAL_THROTTLE_SCALE        300.0f //throttle units per second at full stick (normalised -1..+1) when the stick drives the thrust directly



/* --------------------------------------------------------------------------
 * Hover-throttle learner
 * --------------------------------------------------------------------------
 * Liftoff throttle is measured in ground effect and does not track battery
 * sag, so it is used only as the SEED. In flight the true hover throttle is
 * learned from the actual mixed throttle whenever the vehicle is essentially
 * not climbing and not heavily tilted.
 *
 * IMPORTANT: the learner reads controlData.throttleControl, which INCLUDES
 * tiltCompThDelta and posBrakeCompThDelta. The lift-factor gate below is what
 * keeps tilt compensation out of the learned hover value - it is NOT
 * redundant with the velocity gate. Do not remove it.
 */
// [1] learn in flight | [0] stay on the liftoff seed forever
#define ALT_CONTROL_HOVER_LEARN_ENABLED        1
// Learner time constant, s. Long: this is a slow trim, not a tracker.
#define ALT_CONTROL_HOVER_LEARN_TAU            8.0f
// Only learn when |zVelocity| is below this (m/s) - i.e. hovering or at a steady climb/descent.
// The limit used is the larger of this and VEL_SPEED_FACTOR * the configured alt speed, so a steady
// move at the configured speed still teaches the learner (throttle there is only a few % above hover).
#define ALT_CONTROL_HOVER_LEARN_VEL_MAX        0.25f
#define ALT_CONTROL_HOVER_LEARN_VEL_SPEED_FACTOR 1.3f
// ... and only when the vertical acceleration (m/s^2) is below this: ramps up/down do not count.
#define ALT_CONTROL_HOVER_LEARN_ACC_MAX        0.3f
// Only learn when tilt lift factor cos(pitch)*cos(roll) is above this
// (~cos(12deg)); tilted flight needs extra throttle that is NOT hover thrust.
#define ALT_CONTROL_HOVER_LEARN_LIFT_MIN       0.978f
// Sanity band around the liftoff seed - the learner may never wander outside.
#define ALT_CONTROL_HOVER_LEARN_MIN_RATIO      0.60f
#define ALT_CONTROL_HOVER_LEARN_MAX_RATIO      1.60f

// =============================================================================
// Tilt compensation
// =============================================================================
// Compensates for the additional thrust required when the aircraft is tilted.
//
// The compensation is based on hoverThrottle rather than the instantaneous
// altitude-controller throttle output. This keeps tilt compensation decoupled
// from the altitude control loop and avoids feeding controller output back into
// the compensation itself.
//
// Compensation is enabled only above MIN_ANGLE and smoothly fades out when
// returning toward level flight. MAX_ANGLE limits the angle used for the
// compensation calculation. MAX_LIMIT provides an additional safety cap.
//
// Typical cruise tilt is around 5 degrees, so a 3-degree activation threshold
// provides a small deadband for normal attitude corrections while still
// allowing compensation during forward cruise.
// =============================================================================

#define ALT_MGR_TILT_COMP_MIN_ANGLE        0.5f    // Start compensation above this tilt angle (degrees)
#define ALT_MGR_TILT_COMP_MAX_ANGLE        45.0f   // Maximum tilt angle considered for compensation (degrees)
#define ALT_MGR_TILT_COMP_TAU_RISE         0.08f    // Rise time constant; allows compensation to build quickly
#define ALT_MGR_TILT_COMP_TAU_FADE         3.0f    // Fade time constant; removes compensation gradually
#define ALT_MGR_TILT_COMP_MAX_LIMIT        50.0f   // Maximum allowed tilt compensation throttle contribution
#define ALT_MGR_TILT_COMP_GAIN             2.0f    // Overall compensation gain; 1.0 = full calculated compensation
#define ALT_MGR_THROTTLE_THRESHOLD_PERIOD  0.50f
#define ALT_MGR_LANDED_MAX_VERTICAL_SPEED  0.5f     // m/s, low throttle counts as landed only below this: with the throttle cut in the air the aircraft passes it at once
#define ALT_MGR_LANDED_FALLBACK_PERIOD     3.0f     // s of low throttle that count as landed at any measured speed (a wrong speed estimate must not keep the motors on)
#define ALT_MGR_TERRAIN_SILENT_PERIOD      0.20f    // s without a terrain sensor frame before its last reading is dropped

#define ALT_MGR_MAX_ALT_DELTA 3.0f //This is a safety net , max alt delta in normal flying is expected to be within this limit.
#define ALT_MGR_LANDING_DELTA 5.0f //While landing , the target is set below the home altitude.

/* --------------------------------------------------------------------------
 * Vertical VELOCITY mode (active while flying): throttle stick and altitude commands
 * --------------------------------------------------------------------------
 * The throttle stick (or an altitude command) requests a climb/descent RATE. The request is
 * accel-limited and handed to the rate loop; altitudeRef stays on the aircraft while it moves.
 * Centred stick = smooth stop, then the altitude it stopped at is held. Direct-thrust stick
 * behaviour is kept only for pre-liftoff, touchdown and the throttle override.
 */
#define ALT_MGR_STICK_RANGE                (RC_CHANNEL_DELTA_VALUE / 2.0f)  // RC_EFFECTIVE_DATA throttle half-span (-500 .. +500); parenthesised: it is used as a divisor

/* The desired vertical speed (full stick / command cruise speed) is NOT fixed here: it is the
 * configured alt-hold speed (CALIB_PROP_ALT_HOLD_SPEED_ADDR, m/s, read at init, no limit in code).
 * See getAltitudeMaxVerticalSpeed(). */
#define ALT_MGR_MAX_ACCEL_PERMITTED                  1.5f    // m/s^2, the velocity request changes at most this fast (speeding up and slowing down)

// Direct thrust: the stick drives the thrust (no velocity / altitude-hold control) before lift-off, and whenever the stick is
// pushed to the bottom (an emergency cut that does not depend on any sensor). Anywhere above that the stick requests a velocity.
#define ALT_MGR_VEL_MODE_EXIT_STICK_THRESHOLD        0.90f   // normalised stick at/below -this

// Ceiling and base throttle
#define ALT_MGR_MAX_ALT_ABOVE_HOME         40.0f  // m, ceiling above home: a stick climb stops here and altitude commands are limited to it (set to your legal / operational limit)
#define ALT_MGR_BASE_REBASE_RATE_RATIO     0.02f   // velocity mode: base throttle moves toward the hover estimate at most hover * this per second (slow: the rate loop sees it as a drift)

/**
 * Brake configurations
 */
#define ALTITUDE_MGR_ALT_HOLD_BRAKE_MIN_SPEED   0.1f
#define ALTITUDE_MGR_ALT_HOLD_BRAKE_MAX_PERIOD   15.0f

/* Gain configurations */
#define ALT_MGR_ALT_CONTROL_SETTING_DOB_GAIN       0.0f
#define ALT_MGR_ALT_CONTROL_SETTING_DOB_TAU        0.01f

#endif
