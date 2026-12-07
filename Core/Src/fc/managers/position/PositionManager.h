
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

/* DECEL: lower it for a gentler overall stop. Default, also configurable (CALIB_PROP_POS_HOLD_BRAKE_DECEL_ENTRY_ADDR) within MIN..MAX.
 * A calibration value of zero or less disables the entry: every release then uses the original ramp.
 * This is a different scale from POS_HOLD_BRAKE_DECEL above (that one is the slow ramp for releases at or below ENTRY_MIN_SPEED). */
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_DECEL        3.5f   // m/s2, firmest deceleration (about 20 deg of tilt at 0.171 m/s2 per deg)
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_DECEL_MIN    1.5f   // m/s2
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_DECEL_MAX    4.5f   // m/s2, about the tilt limit, firmer cannot be delivered
/* JERK (6.5): lower it for a softer initial bite. */
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_JERK         6.5f   // m/s3, build up (full deceleration in about 0.5 s)
/* TAU (0.65): raise it for a longer, softer finish. */
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_TAU          0.65f   // s, finishing time constant: lower = firmer finish, higher = longer, softer finish

#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_MIN_SPEED    POSITION_MGR_POS_HOLD_BRAKE_MAX_VELOCITY   // m/s, below this the original ramp is used
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_END_SPEED    0.10f  // m/s, the entry ends when the target speed is below this
#define POSITION_MGR_POS_HOLD_BRAKE_ENTRY_MAX_TIME     10.0f  // s, safety cap, then the target is set to zero

#define POSITION_MGR_POS_HOLD_BRAKE_DECEL_MIN          0.05f
#define POSITION_MGR_POS_HOLD_BRAKE_DECEL_MAX          0.50f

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
