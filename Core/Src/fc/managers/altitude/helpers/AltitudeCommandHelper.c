#include "AltitudeCommandHelper.h"

#include <math.h>
#include <sys/_stdint.h>

#include "../../../calibration/Calibration.h"
#include "../../../control/ControlData.h"
#include "../../../FCConfig.h"
#include "../../../memory/Memory.h"
#include "../../../status/FCStatus.h"
#include "../../../util/MathUtil.h"
#include "../../position/common/PositionCommon.h"
#include "../../position/helpers/PositionManagerHelper.h"
#include "../AltitudeCommon.h"
#include "TerrainAsisstanceHelper.h"

uint8_t altCommandMode = 0;
uint8_t altCommandComplete = 0;
uint8_t altCommandSkipped = 0;
AltCommandType altCommandType = ALT_COMMAND_TYPE_NORMAL;

float altCommandTargetAltitude = 0.0f;
float altCommandLiftOffThrottle = 0.0f;
float altCommandGroundControl = 0.0f;   // downward altitude control (throttle units) that means "pinned at its limit"
float altCommandGroundMin = 0.0f;       // lowest and highest height since the pinned window started
float altCommandGroundMax = 0.0f;
float altCommandGroundTime = 0.0f;      // s the control has been pinned without the height changing
float targetAltForAltChangeCommand;

__ATTR_ITCM_TEXT
uint8_t isTargetAltitudeReached(void) {
	return (fabsf(altCommandTargetAltitude - positionCordinateData.zPosition) <= ALT_COMMAND_TARGET_ALTITUDE_TOLERANCE);
}

__ATTR_ITCM_TEXT
void adjustPreLiftOffBaseThrottle(float dt, uint8_t increasing) {
	if (increasing) {
		float rampRate = altCommandLiftOffThrottle / ALT_COMMAND_PRE_LIFTOFF_THROTTLE_INCREASE_RAMP_TIME;
		fcStatusData.currentThrottle += rampRate * dt;
	} else {
		float rampTime = isTerrainLandingComplete() ? ALT_COMMAND_PRE_LIFTOFF_TERRAIN_THROTTLE_DECREASE_RAMP_TIME : ALT_COMMAND_PRE_LIFTOFF_THROTTLE_DECREASE_RAMP_TIME;
		float rampRate = altCommandLiftOffThrottle / rampTime;
		fcStatusData.currentThrottle -= rampRate * dt;
	}
	fcStatusData.currentThrottle = constrainToRangeF(fcStatusData.currentThrottle, 0.0f, altCommandLiftOffThrottle + 1);
}

void startAltCommand(float currentAltitude, float targetAltitude, AltCommandType type) {
	altCommandTargetAltitude = targetAltitude;
	altCommandMode = 1;
	altCommandComplete = 0;
	altCommandSkipped = 0;
	altCommandType = type;
	altCommandLiftOffThrottle = fcStatusData.liftOffThrottlePercent * MAX_PERMISSIBLE_THROTTLE_DELTA;
	altCommandGroundControl = ALT_COMMAND_GROUND_CONTROL_RATIO * get10XScaledCalibrationValue(CALIB_PROP_ALT_HOLD_CONTROL_LIMIT_ADDR);
	altCommandGroundTime = 0.0f;
	resetTerrainLandingStates();
}

void setTargetAltForAltChangeCommand(float alt) {
	targetAltForAltChangeCommand = alt;
}

float getTargetAltForAltChangeCommand(void) {
	return targetAltForAltChangeCommand;
}

void skipAltCommand(void) {
	resetAltCommandStates();
	altCommandSkipped = 1;
}

void abortAltCommand(void) {
	resetAltCommandStates();
}

uint8_t isAltCommandMode(void) {
	return altCommandMode;
}

uint8_t isAltCommandComplete(void) {
	return altCommandComplete;
}

uint8_t isAltCommandSkipped(void) {
	return altCommandSkipped;
}

void resetAltCommandStates(void) {
	altCommandMode = 0;
	altCommandType = ALT_COMMAND_TYPE_NONE;
	altCommandTargetAltitude = 0.0f;
	altCommandSkipped = 0;
	altCommandGroundTime = 0.0f;

	resetTerrainLandingStates();
}

/**
 * Requested vertical speed (+up) for the aircraft's current altitude. Approach to a target follows
 * v = sqrt(2*a*distance), and shrinks linearly with the distance close to the target. Landing
 * descends at a rate that falls toward the home altitude.
 */
__ATTR_ITCM_TEXT
float getAltCommandVelocityRequest(float altitude, float vMax) {
	switch (altCommandType) {
	case ALT_COMMAND_TYPE_NORMAL:
	case ALT_COMMAND_TYPE_TAKEOFF: {
		float err = altCommandTargetAltitude - altitude;
		float vCruise = (altCommandType == ALT_COMMAND_TYPE_TAKEOFF) ? (vMax * ALT_COMMAND_TAKEOFF_SPEED_FACTOR) : vMax;
		float v = fminf(vCruise, sqrtf(2.0f * ALT_COMMAND_PROFILE_DECEL * fabsf(err)));
		v = fminf(v, ALT_COMMAND_APPROACH_GAIN * fabsf(err));   // near the target the request shrinks with the error (no chatter on the measured altitude)
		return (err >= 0.0f) ? v : -v;
	}
	case ALT_COMMAND_TYPE_LANDING: {
		float h = positionCordinateData.zPosition - fcStatusData.altitudeHome;
		float vMinLand = fminf(ALT_COMMAND_LAND_RATE_MIN, vMax);   // never ask for more than the permitted speed
		return -constrainToRangeF(ALT_COMMAND_LAND_RATE_GAIN * (h + ALT_COMMAND_LAND_RATE_OFFSET), vMinLand, vMax);
	}
	default:
		return 0.0f;
	}
}

__ATTR_ITCM_TEXT
void handleTakeOff(float dt) {
	handleTerrainAssistedTakeoff();
	if (isTerrainTakeoffActive()) {
		altCommandTargetAltitude = getTerrainTakeoffRef();
	}
	if (fcStatusData.currentThrottle < altCommandLiftOffThrottle) {
		adjustPreLiftOffBaseThrottle(dt, 1);
	} else if (isTerrainTakeoffActive() ? isTerrainAltitudeReached() : isTargetAltitudeReached()) {
		altCommandMode = 0;
		altCommandComplete = 1;
	} else {
		// from here the manager's velocity generator owns altitudeRef
		fcStatusData.altitudeHoldState = ALT_HOLD_STATE_LOCKED;
	}
}

/* Ground contact without a terrain sensor: the rate loop pushes down (descent still requested) and its control is
 * pinned at the limit, yet the height only wobbles within the band. Once timed in it stays timed in, so the
 * throttle can ramp down. */
__ATTR_ITCM_TEXT
uint8_t isAltCommandGroundContact(float dt) {
	if (altCommandGroundTime < ALT_COMMAND_GROUND_HOLD_TIME) {
		float z = positionCordinateData.zPosition;
		altCommandGroundMin = fminf(altCommandGroundMin, z);
		altCommandGroundMax = fmaxf(altCommandGroundMax, z);
		if ((controlData.altitudeControl > -altCommandGroundControl) || (altCommandGroundMax - altCommandGroundMin > ALT_COMMAND_GROUND_ALT_BAND)) {
			altCommandGroundMin = z;
			altCommandGroundMax = z;
			altCommandGroundTime = 0.0f;
		} else {
			altCommandGroundTime += dt;
		}
	}
	return (altCommandGroundTime >= ALT_COMMAND_GROUND_HOLD_TIME);
}

__ATTR_ITCM_TEXT
void handleAltChangeAndLanding(float dt) {
	// the descent / climb itself is driven by the manager's velocity generator; this only finishes the command
	if (altCommandType == ALT_COMMAND_TYPE_LANDING) {
		handleTerrainAssistedLanding(dt);   // advances terrain state; owns altitudeRef while active
	}
	if (altCommandType == ALT_COMMAND_TYPE_LANDING && (isTerrainLandingComplete() || isAltCommandGroundContact(dt))) {
		fcStatusData.altitudeHoldState = ALT_HOLD_STATE_IDLE;
		if (fcStatusData.currentThrottle >= ALT_COMMAND_THROTTLE_ZERO_TOLERANCE) {
			adjustPreLiftOffBaseThrottle(dt, 0);
		} else {
			altCommandMode = 0;
			altCommandComplete = 1;
		}
	} else if (altCommandType == ALT_COMMAND_TYPE_NORMAL) {
		uint8_t settled = (fabsf(positionCordinateData.zVelocity) <= ALT_COMMAND_ARRIVE_SPEED);
		if (settled && isTargetAltitudeReached()) {
			altCommandMode = 0;
			altCommandComplete = 1;
		}
	}
}

__ATTR_ITCM_TEXT
void manageAltCommand(float dt) {
	if (altCommandMode && (dt > 0.0f)) {
		if (altCommandType == ALT_COMMAND_TYPE_TAKEOFF) {
			handleTakeOff(dt);
			if (isAltCommandComplete()) {
				fcStatusData.isTakeOffModeActive = 0;
			}
		} else if (altCommandType != ALT_COMMAND_TYPE_NONE) {
			handleAltChangeAndLanding(dt);
			if (isAltCommandComplete()) {
				if (altCommandType == ALT_COMMAND_TYPE_LANDING) {
					fcStatusData.isLandingModeActive = 0;
				} else if (altCommandType == ALT_COMMAND_TYPE_NORMAL) {
					fcStatusData.isAltChangeModeActive = 0;
				}
			}
		}
	}
}

void initAltCommandHelper(float liftOffHeight) {
	initTerrainAssistedHelper(liftOffHeight);
}
