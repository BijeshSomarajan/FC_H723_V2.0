
#ifndef SRC_FC_MANAGERS_POSITION_POSITIONMANAGER_H_
#define SRC_FC_MANAGERS_POSITION_POSITIONMANAGER_H_

#include "../position/common/PositionCommon.h"

/*
* ============================================================================
 * Local Navigation Coordinate Frame
 * ============================================================================
 *
 *             +X (North)
 *                  ^
 *                  |
 *                  |
 * -Y (West) <------+------> +Y (East)
 *                  |
 *                  |
 *                  v
 *             -X (South)
 */

// =============================================================================
// 1. SCHEDULER & EXECUTION TIMING
// =============================================================================
/* Higher: More precise EKF predictions, increases CPU load. Lower: Saves CPU, but degrades tracking accuracy during fast maneuvers. */
#define POSITION_MANAGEMENT_TASK_FREQUENCY             1000
#define POSITION_MANAGEMENT_TASK_PERIOD                (1.0f / POSITION_MANAGEMENT_TASK_FREQUENCY)

/* Higher: Crisper, stiffer velocity corrections; if too high, amplifies sensor noise. Lower: Softer, more sluggish velocity tracking. */
#define POSITION_MANAGEMENT_RATE_CONTROL_FREQUENCY     300
#define POSITION_MANAGEMENT_RATE_CONTROL_PERIOD        (1.0f / POSITION_MANAGEMENT_RATE_CONTROL_FREQUENCY)

/* Higher: Tighter coordinate holding; must keep a healthy gap below rate frequency to avoid control loop fighting. Lower: Loose position holding. */
#define POSITION_MANAGEMENT_POSITION_CONTROL_FREQUENCY 75
#define POSITION_MANAGEMENT_POSITION_CONTROL_PERIOD    (1.0f / POSITION_MANAGEMENT_POSITION_CONTROL_FREQUENCY)

#define POSITION_MANAGEMENT_OFLOW_READ_FREQUENCY 100.0f
#define POSITION_MANAGEMENT_OFLOW_READ_PERIOD    (1.0f / POSITION_MANAGEMENT_OFLOW_READ_FREQUENCY)

// =============================================================================
// SENSOR DEADBANDS , SATURATION LIMITS & LPFs
// =============================================================================
//CAUTION - Setting it to non zero will make EKF blind.
#define POSITION_MGR_X_EST_INPUT_ACC_DEADBAND         0.0f    // m/s²
#define POSITION_MGR_Y_EST_INPUT_ACC_DEADBAND         0.0f    // m/s²
#define POSITION_MGR_Z_EST_INPUT_ACC_DEADBAND         0.0f    // m/s²

#define POSITION_MGR_X_EST_OUTPUT_ACC_DEADBAND        0.0f    // m/s²
#define POSITION_MGR_Y_EST_OUTPUT_ACC_DEADBAND        0.0f    // m/s²
#define POSITION_MGR_Z_EST_OUTPUT_ACC_DEADBAND        0.02f    // m/s²

#define POSITION_MGR_X_EST_OUTPUT_VEL_DEADBAND        0.0f    // m/s
#define POSITION_MGR_Y_EST_OUTPUT_VEL_DEADBAND        0.0f    // m/s
#define POSITION_MGR_Z_EST_OUTPUT_VEL_DEADBAND        0.01f    // m/s

#define POSITION_MGR_X_EST_OUTPUT_ACC_LPF_FREQ        60.00f
#define POSITION_MGR_Y_EST_OUTPUT_ACC_LPF_FREQ        60.00f
#define POSITION_MGR_Z_EST_OUTPUT_ACC_LPF_FREQ        20.00f

#define POSITION_MGR_X_EST_OUTPUT_VEL_LPF_FREQ        80.00f
#define POSITION_MGR_Y_EST_OUTPUT_VEL_LPF_FREQ        80.00f
#define POSITION_MGR_Z_EST_OUTPUT_VEL_LPF_FREQ        30.00f

#define POSITION_MGR_X_EST_OUTPUT_VEL_MAX             16.0f   // m/s
#define POSITION_MGR_Y_EST_OUTPUT_VEL_MAX             16.0f   // m/s
#define POSITION_MGR_Z_EST_OUTPUT_VEL_MAX             16.0f   // m/s

#define POSITION_MGR_X_EST_OUTPUT_ACC_MAX             150.0f  // m/s² (~15G)
#define POSITION_MGR_Y_EST_OUTPUT_ACC_MAX             150.0f  // m/s²
#define POSITION_MGR_Z_EST_OUTPUT_ACC_MAX             200.0f  // m/s² (~20G)

// =============================================================================
// 5. LOITER BRAKING & SETTLING CONFIGURATIONS
// =============================================================================
#define POSITION_MGR_POS_HOLD_BRAKE_ACTIVE_PERIOD      2.0f   // was 0.15f
#define POSITION_MGR_POS_HOLD_BRAKE_SETTLING_PERIOD    0.5f   // was 0.25f
#define POSITION_MGR_POS_HOLD_BRAKE_MAX_VELOCITY       1.2f
#define POSITION_MGR_POS_HOLD_BRAKE_MIN_GROUND_SPEED   0.15f
#define POSITION_MGR_POS_HOLD_SETTLING_TIMEOUT         3.0f   // hard cap

#define POSITION_MGR_POS_HOLD_LATCH_STABLE_TIME_S  0.10f
#define POSITION_MGR_POS_HOLD_LATCH_LEAD_TIME_S   0.25f  // seconds, tune 0.15-0.4
#define POSITION_MGR_POS_HOLD_LATCH_ACC_MAX       0.5f   // m/s²

/* Release from a fast move (above BRAKE_MAX_VELOCITY): the velocity target is brought down along the direction of travel,
 * with the deceleration built up at ENTRY_JERK and eased out again before BRAKE_MAX_VELOCITY, so the tilt never steps.
 * Below BRAKE_MAX_VELOCITY the original ramp is used unchanged. */
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_DECEL        2.5f   // m/s2, firmest deceleration (about 15 deg of tilt)
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_JERK         8.0f   // m/s3, build up and ease out (full deceleration in about 0.3 s)
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_MAX_TIME     8.0f   // s, safety cap, then the old clamp is used

#define POSITION_MGR_POS_HOLD_BRAKE_DECEL_MIN          0.05f
#define POSITION_MGR_POS_HOLD_BRAKE_DECEL_MAX          0.30f

#define POSITION_MGR_CRUISE_SPEED_MIN                 0.5f   // 1.0f //Note this will be clamped by the Postion PID settings
#define POSITION_MGR_CRUISE_SPEED_MAX                 20.0f  // 1.0f //Note this will be clamped by the Postion PID settings

typedef enum {
	POS_HOLD_STATE_IDLE = 0, POS_HOLD_STATE_BRAKING, POS_HOLD_STATE_SETTLING, POS_HOLD_STATE_LOCKED
} POSITION_MGR_STATE;

uint8_t initPositionManager(void);
void doPositionManagement(void);
void resetPositionManager(uint8_t hard);
void setPositionAccelFeedforward(float axEarth, float ayEarth);

#endif /* SRC_FC_MANAGERS_POSITION_POSITIONMANAGER_H_ */
