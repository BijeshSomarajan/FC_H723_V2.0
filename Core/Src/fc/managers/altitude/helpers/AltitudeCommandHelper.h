#ifndef ALT_COMMAND_HELPER_H
#define ALT_COMMAND_HELPER_H

#include <stdint.h>

// ---------------------------------------------------------------------------
// Command completion
// ---------------------------------------------------------------------------
#define ALT_COMMAND_TARGET_ALTITUDE_TOLERANCE              0.1f   // m, a command completes within this of its target

// ---------------------------------------------------------------------------
// Velocity-profiled altitude commands (takeoff climb, altitude change, baro descent)
// A command requests a vertical speed; the altitude manager rate/accel-limits it and the
// rate loop tracks it (the position reference stays on the aircraft), so every move is one
// continuous ramp.
// ---------------------------------------------------------------------------
// The speed limits are handed in by the caller (the altitude manager passes the configured desired
// alt velocity, CALIB_PROP_ALT_HOLD_SPEED_ADDR) - nothing is hard-coded here.
#define ALT_COMMAND_TAKEOFF_SPEED_FACTOR   0.7f   // climb after lift-off = configured speed * this (gentler start)
#define ALT_COMMAND_PROFILE_DECEL          1.0f   // m/s^2, braking used to shape the approach (keep below the manager's ALT_MGR_VEL_ACCEL)
#define ALT_COMMAND_APPROACH_GAIN          1.0f   // 1/s, near the target the requested speed is at most gain * distance
#define ALT_COMMAND_ARRIVE_SPEED           0.15f  // m/s, aircraft must be this slow to finish

// Landing descent rate: slows toward the ground, so touchdown speed is MIN. The height is the terrain
// sensor's height above ground when it has one, otherwise the baro height above home.
#define ALT_COMMAND_LAND_RATE_GAIN         0.4f   // 1/s, rate = gain * (height above ground + offset)
#define ALT_COMMAND_LAND_RATE_OFFSET       0.3f   // m
#define ALT_COMMAND_LAND_RATE_MIN          0.3f   // m/s, touchdown speed
// (landing descent never exceeds the configured speed)

// Touchdown: the altitude control pinned at its limit while the height does not change
#define ALT_COMMAND_GROUND_CONTROL_RATIO   0.35f  // of the largest downward control possible: the smaller of the configured control limit and the rate loop limit in throttle
#define ALT_COMMAND_GROUND_ALT_BAND        0.15f  // m, peak-to-peak height variation (sensor noise) that still counts as not moving
#define ALT_COMMAND_GROUND_MAX_SPEED       0.1f   // m/s, vertical speed that still counts as not moving
#define ALT_COMMAND_GROUND_HOLD_TIME       1.5f   // s

// ---------------------------------------------------------------------------
// Linear throttle ramps below lift-off throttle
// ---------------------------------------------------------------------------
#define ALT_COMMAND_PRE_LIFTOFF_THROTTLE_INCREASE_RAMP_TIME  0.5f   // s, throttle 0 -> lift-off throttle
#define ALT_COMMAND_PRE_LIFTOFF_THROTTLE_DECREASE_RAMP_TIME  0.3f   // s, lift-off throttle -> 0
#define ALT_COMMAND_THROTTLE_ZERO_TOLERANCE                  2.0f  // throttle units, landing completes at/below this

typedef enum {
	ALT_COMMAND_TYPE_NONE = 0, ALT_COMMAND_TYPE_NORMAL, ALT_COMMAND_TYPE_LANDING, ALT_COMMAND_TYPE_TAKEOFF
} AltCommandType;

void initAltCommandHelper(float altMgrTakeOffCommandAlt);
void resetAltCommandStates(void);
void startAltCommand(float currentAltitude, float targetAltitude, AltCommandType type);
void abortAltCommand(void);
void skipAltCommand(void);
void manageAltCommand(float dt);

/* --- Velocity-reference interface (used by the altitude manager) --- */
float getAltCommandVelocityRequest(float altitude, float vMax);  // requested vertical speed (+ = up) at this altitude, limited to vMax (m/s, positive)

uint8_t isAltCommandMode(void);
uint8_t isAltCommandComplete(void);
uint8_t isAltCommandSkipped(void);

void setTargetAltForAltChangeCommand(float alt);
float getTargetAltForAltChangeCommand(void);

/* Takeoff height above the ground (m). Every takeoff source sets it just before isTakeOffModeActive:
 * the GCS its own height, the radio 0. 0 = use the configured lift-off altitude. */
void setTargetAltForTakeOffCommand(float alt);
float getTargetAltForTakeOffCommand(void);

#endif /* ALT_COMMAND_HELPER_H */
