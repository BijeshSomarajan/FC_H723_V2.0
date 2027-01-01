#include "AltitudeManager.h"

#include <math.h>
#include <stdint.h>

#include "../../calibration/Calibration.h"
#include "../../control/altitude/AltitudeControl.h"
#include "../../control/ControlData.h"
#include "../../FCConfig.h"
#include "../../logger/Logger.h"
#include "../../memory/Memory.h"
#include "../../sensors/altitude/AltitudeSensor.h"
#include "../../sensors/attitude/AttitudeSensor.h"
#include "../../sensors/rc/RCSensor.h"
#include "../../status/FCStatus.h"
#include "../../timers/DeltaTimer.h"
#include "../../timers/GPTimer.h"
#include "../../timers/Scheduler.h"
#include "../../util/MathUtil.h"
#include "../position/common/PositionCommon.h"
#include "../position/estimator/PositionEstimatorHelper.h"
#include "../position/helpers/PositionManagerHelper.h"
#include "helpers/AltitudeCommandHelper.h"

// Inner state variables
ALTITUDE_CONTROL_GAINS altControlGains;

float altMgrVelDtAccumulation = 0.0f;
float altMgrAltDtAccumulation = 0.0f;
float altMgrBrakingDt = 0.0f;
float altMgrLowThDtAccumulation = 0.0f;       // s, low throttle at any vertical speed
float altMgrLandedDtAccumulation = 0.0f;      // s, low throttle and no vertical movement

float altMgrCurrentTiltCompThDelta = 0.0f;

float altMgrSLAltUpdateDt = 0;
float altMgrTerrainAltUpdateDt = 0;
float altMgrTerrainSilentDt = 0;              // s since the last terrain sensor frame
uint8_t altMgrWasTerrainModeActive = 0;
float altMgrAltSpeedGain = 0.0001f; //Meter Per Sec, read from the configuration at init

uint8_t wasLandingModeActive = 0;
uint8_t wasTakeOffModeActive = 0;
uint8_t wasAltChangeModeActive = 0;

// Vertical velocity request (stick and altitude commands)
float altMgrVelocityRef = 0.0f;               // m/s, accel-limited velocity request (non-zero = a velocity command is active)

float altMgrTakeOffCommandAlt = 2.0f; //mts
float altMgrTiltCompGain = ALT_MGR_TILT_COMP_GAIN;
float altMgrTiltCompFadeTau = ALT_MGR_TILT_COMP_TAU_FADE;

/** Desired vertical speed (m/s): the configured alt-hold speed. */
float getAltitudeMaxVerticalSpeed(void) {
	return altMgrAltSpeedGain;
}

void startAltitudeSensorsRead(void);
void manageAltitudeTask(void);
void resetAltMgrStates(void);

uint8_t initAltitudeManager(void) {
	logString("[Altitude Manager] Init > Start\n");
	uint8_t status = initAltitudeSensors();
	if (status) {
		logString("[Altitude Manager] Sensor Init > Success\n");
		startAltitudeSensorsRead();
		schedulerAddTask(manageAltitudeTask, ALTITUDE_MANAGEMENT_TASK_FREQUENCY, ALT_MANAGEMENT_TASK_PRIORITY);
		logString("[Altitude Manager] All tasks   > Started\n");

		fcStatusData.liftOffThrottlePercent = (float) getCalibrationValue(CALIB_PROP_RC_LIFTOFF_THROTTLE_ADDR) / (float) MAX_PERMISSIBLE_THROTTLE_DELTA;

		altControlGains.masterPGain = 1.0f;
		altControlGains.ratePGain = 1.0f;
		altControlGains.rateIGain = 1.0f;
		altControlGains.rateDGain = 1.0f;
		altControlGains.dobGain = 1.0f;

		fcStatusData.altitudeHoldState = ALT_HOLD_STATE_IDLE;

		altMgrAltSpeedGain = get1KXScaledCalibrationValue(CALIB_PROP_ALT_HOLD_SPEED_ADDR);
		altMgrAltSpeedGain = fmaxf(altMgrAltSpeedGain, 0.0001f); //only keeps it above zero, the maximum is whatever is configured

		altMgrTakeOffCommandAlt = get100XScaledCalibrationValue(CALIB_PROP_ALT_HOLD_LIFT_OFF_ALT_ADDR);

		altMgrTiltCompGain = get1KXScaledCalibrationValue(CALIB_PROP_TILT_COMP_GAIN_ADDR);
		altMgrTiltCompGain = constrainToRangeF(altMgrTiltCompGain, 0, ALT_MGR_TILT_COMP_GAIN * 10);

		altMgrTiltCompFadeTau = get1KXScaledCalibrationValue(CALIB_PROP_TILT_COMP_FALL_TAU_ADDR);
		altMgrTiltCompFadeTau = constrainToRangeF(altMgrTiltCompFadeTau, 0.0001f, ALT_MGR_TILT_COMP_TAU_FADE * 10);

		logPrintf("[Altitude Manager] AltSpeedGain=%.2f (desired alt velocity %.2f m/s), TiltCompGain:=%.2f, TiltCompFadeTau=%.2f\n", altMgrAltSpeedGain, getAltitudeMaxVerticalSpeed(), altMgrTiltCompGain, altMgrTiltCompFadeTau);

		initAltCommandHelper(altMgrTakeOffCommandAlt);
		initAltitudeControl();
	} else {
		logString("[Altitude Manager] Init > Failed!\n");
	}
	return status;
}

__ATTR_ITCM_TEXT
void readAltitudeSensorTimerCallback() {
	readAltitudeSensors(ALTITUDE_SENSOR_READ_PERIOD);
}

void startAltitudeSensorsRead() {
	initGPTimer3(ALTITUDE_SENSOR_READ_FREQUENCY, readAltitudeSensorTimerCallback, 4);
	startGPTimer3();
}

__ATTR_ITCM_TEXT
void updateFlyingStatus(float dt) {
	if (!fcStatusData.isFlying && fcStatusData.throttlePercent >= fcStatusData.liftOffThrottlePercent) {
		fcStatusData.isFlying = 1;
		altMgrLowThDtAccumulation = 0;
		altMgrLandedDtAccumulation = 0;
		fcStatusData.altitudeRef = positionCordinateData.zPosition;
		controlData.tiltCompThDelta = 0;
		altMgrCurrentTiltCompThDelta = 0.0f;
		resetAltitudeControl(1.0f);
		fcStatusData.altitudeHoldState = ALT_HOLD_STATE_IDLE;
	} else if (fcStatusData.isFlying && fminf(fcStatusData.throttleControlPercent, fcStatusData.throttlePercent) < (fcStatusData.liftOffThrottlePercent * 0.3f)) {
		// Low throttle alone also happens in the air (fast descent, throttle cut), so the aircraft must stand still vertically as well
		if (fabsf(positionCordinateData.zVelocity) > ALT_MGR_LANDED_MAX_VERTICAL_SPEED) {
			altMgrLandedDtAccumulation = 0;
		}
		if (altMgrLandedDtAccumulation >= ALT_MGR_THROTTLE_THRESHOLD_PERIOD || altMgrLowThDtAccumulation >= ALT_MGR_LANDED_FALLBACK_PERIOD) {
			fcStatusData.isFlying = 0;
		} else {
			altMgrLandedDtAccumulation += dt;
			altMgrLowThDtAccumulation += dt;
		}
	} else {
		altMgrLowThDtAccumulation = 0;
		altMgrLandedDtAccumulation = 0;
	}
}

/**
 * Throttle stick -> -1..+1 (linear).
 * Exactly 0 whenever the stick is centred.
 */
__ATTR_ITCM_TEXT
float altMgrGetNormalizedThrottle(void) {
	if (rcData.throttleCentered) {
		return 0.0f;
	}
	float raw = rcData.RC_EFFECTIVE_DATA[RC_TH_CHANNEL_INDEX];   // already deadbanded
	float n = constrainToRangeF(fabsf(raw) / ALT_MGR_STICK_RANGE, 0.0f, 1.0f);
	return (raw < 0.0f) ? -n : n;
}

__ATTR_ITCM_TEXT
void updateAltitudeHomeReference() {
	fcStatusData.altitudeRef = positionCordinateData.zPosition;
	fcStatusData.altitudeHome = fcStatusData.altitudeRef;
}

__ATTR_ITCM_TEXT
float getClampedCurrentAltitude() {
	float altitudeDelta = positionCordinateData.zPosition - fcStatusData.altitudeRef;
	altitudeDelta = constrainToRangeF(altitudeDelta, -ALT_MGR_MAX_ALT_DELTA, ALT_MGR_MAX_ALT_DELTA);
	return fcStatusData.altitudeRef + altitudeDelta;
}

/**
 * Learn the true hover throttle.
 * Seeded from the liftoff calibration (measured in ground effect, does not
 * track battery sag), then slowly trimmed from the actual mixed throttle
 * whenever the vehicle is genuinely hovering: flying, not climbing, not
 * heavily tilted. Bounded to a sanity band around the seed.
 */

__ATTR_ITCM_TEXT
void updateHoverThrottleEstimate(float dt) {
	float seed = fcStatusData.liftOffThrottlePercent * MAX_PERMISSIBLE_THROTTLE_DELTA;
	if (fcStatusData.hoverThrottle <= 0.0f) {
		fcStatusData.hoverThrottle = seed; /* first use: take the seed */
		return;
	}
#if ALT_CONTROL_HOVER_LEARN_ENABLED == 1
	if (!fcStatusData.isFlying || fcStatusData.isLandingModeActive) {
		return;   /* a landing is not hover, and on the ground the throttle winds down */
	}
	/* Accelerating throttle is not hover throttle. A steady climb/descent at the configured speed is
	 * close to it (drag excess only a few %), so it may teach the estimate; the next hover trims it. */
	float learnVelMax = fmaxf(ALT_CONTROL_HOVER_LEARN_VEL_MAX, ALT_CONTROL_HOVER_LEARN_VEL_SPEED_FACTOR * getAltitudeMaxVerticalSpeed());
	if (fabsf(positionCordinateData.zVelocity) > learnVelMax || fabsf(positionCordinateData.zAcceleration) > ALT_CONTROL_HOVER_LEARN_ACC_MAX) {
		return;
	}
	/* Tilted flight needs extra throttle that is not hover thrust */
	float liftComponent = cosApproxF(convertDegToRadF(sensorAttitudeData.pitch)) * cosApproxF(convertDegToRadF(sensorAttitudeData.roll));
	if (liftComponent < ALT_CONTROL_HOVER_LEARN_LIFT_MIN) {
		return;
	}
	float alpha = dt / (ALT_CONTROL_HOVER_LEARN_TAU + dt);
	fcStatusData.hoverThrottle += alpha * ((controlData.throttleControlBase + controlData.altitudeDOBControl) - fcStatusData.hoverThrottle);
	fcStatusData.hoverThrottle = constrainToRangeF(fcStatusData.hoverThrottle, seed * ALT_CONTROL_HOVER_LEARN_MIN_RATIO, seed * ALT_CONTROL_HOVER_LEARN_MAX_RATIO);
#endif
}

__ATTR_ITCM_TEXT
void calculateTiltCompThrottle(float dt) {
	if (altMgrTiltCompGain > 0) {
		float target = 0.0f;
		/* 1. Attitude -> lift scaling: fraction of thrust still pointing up */
		float pitchRad = convertDegToRadF(sensorAttitudeData.pitch);
		float rollRad = convertDegToRadF(sensorAttitudeData.roll);
		float liftComponent = cosApproxF(pitchRad) * cosApproxF(rollRad);
		/* 2. Physical boundaries in cosine space */
		float deadbandComponent = cosApproxF(convertDegToRadF(ALT_MGR_TILT_COMP_MIN_ANGLE));
		float maxAngleComponent = cosApproxF(convertDegToRadF(ALT_MGR_TILT_COMP_MAX_ANGLE));
		/* 3. Past the deadband -> compute the extra throttle the tilt costs.
		 *    (1/lift - 1) is a DELTA on top of the existing hover throttle,
		 *    which is why the -1 is correct: the base is already applied. */
		if (liftComponent < deadbandComponent) {
			float clampedLift = fmaxf(liftComponent, maxAngleComponent);
			float tiltCompFactor = (1.0f / clampedLift) - 1.0f;
			/* GAIN must be 1.0 for full compensation. Anything below 1.0 is
			 * deliberate under-compensation and will read as steady-state sag. */
			target = fcStatusData.hoverThrottle * tiltCompFactor * altMgrTiltCompGain;
		}
		target = constrainToRangeF(target, 0.0f, ALT_MGR_TILT_COMP_MAX_LIMIT);
		/* 4. Single-pole asymmetric filter. One state, one direction, so the
		 *    rise/fade split is meaningful. Faster in than out: compensate tilt
		 *    promptly, relax gently. TAU values are now honest - no cascade
		 *    de-rating needed, so if you carried the "reduce by 30-40%" note,
		 *    undo it and set TAU to the real transient window you want. */
		float activeTau = (target >= altMgrCurrentTiltCompThDelta) ? ALT_MGR_TILT_COMP_TAU_RISE : altMgrTiltCompFadeTau;
		float alpha = dt / (activeTau + dt);
		altMgrCurrentTiltCompThDelta += alpha * (target - altMgrCurrentTiltCompThDelta);

		altMgrCurrentTiltCompThDelta = constrainToRangeF(altMgrCurrentTiltCompThDelta, 0.0f, ALT_MGR_TILT_COMP_MAX_LIMIT);
		/* 5. Into the mixer */
		controlData.tiltCompThDelta = altMgrCurrentTiltCompThDelta;
	} else {
		controlData.tiltCompThDelta = 0;
	}
}

__ATTR_ITCM_TEXT
void applyAltitudeControls(float dt, uint8_t isVelocityControlActive) {
	altMgrVelDtAccumulation += dt;
	altMgrAltDtAccumulation += dt;
	while (altMgrAltDtAccumulation >= ALTITUDE_MANAGEMENT_ALT_TASK_PERIOD || altMgrVelDtAccumulation >= ALTITUDE_MANAGEMENT_VEL_TASK_PERIOD) {
		//Alt velocity
		if (altMgrVelDtAccumulation >= ALTITUDE_MANAGEMENT_VEL_TASK_PERIOD) {
			if (fcStatusData.altitudeHoldState != ALT_HOLD_STATE_IDLE) {
				controlAltitudeVelWithGains(ALTITUDE_MANAGEMENT_VEL_TASK_PERIOD, altControlGains);
			}
			altMgrVelDtAccumulation -= ALTITUDE_MANAGEMENT_VEL_TASK_PERIOD;
		}
		//Alt position control
		if (altMgrAltDtAccumulation >= ALTITUDE_MANAGEMENT_ALT_TASK_PERIOD) {
			switch (fcStatusData.altitudeHoldState) {
			case ALT_HOLD_STATE_IDLE:   // restart the controller, then brake
				resetAltitudeControl(1);
				altMgrBrakingDt = 0;
				fcStatusData.altitudeHoldState = ALT_HOLD_STATE_BRAKING;
				break;
			case ALT_HOLD_STATE_BRAKING:   // rate loop at 0 m/s until the aircraft is still (or the time is up)
				if (isVelocityControlActive && !rcData.throttleCentered) {
					/* the pilot already asks for a new speed: take over from the present one (altMgrVelocityRef is seeded with it) */
					fcStatusData.altitudeRef = positionCordinateData.zPosition;
					fcStatusData.altitudeHoldState = ALT_HOLD_STATE_LOCKED;
					break;
				}
				setExpectedAltitudeVelocity(0.0f);
				fcStatusData.altitudeRef = positionCordinateData.zPosition;
				altMgrBrakingDt += ALTITUDE_MANAGEMENT_ALT_TASK_PERIOD;
				float verticalSpeed = fabsf(positionCordinateData.zVelocity);
				if (verticalSpeed <= ALTITUDE_MGR_ALT_HOLD_BRAKE_MIN_SPEED) {
					fcStatusData.altitudeRef = positionCordinateData.zPosition;
					fcStatusData.altitudeHoldState = ALT_HOLD_STATE_LOCKED;
				} else if (altMgrBrakingDt >= ALTITUDE_MGR_ALT_HOLD_BRAKE_MAX_PERIOD) {
					fcStatusData.altitudeRef = positionCordinateData.zPosition;
					fcStatusData.altitudeHoldState = ALT_HOLD_STATE_LOCKED;
				}
				break;
			case ALT_HOLD_STATE_LOCKED:   // velocity command -> rate loop, otherwise hold the reference altitude
				if (isVelocityControlActive && altMgrVelocityRef != 0.0f) {
					/* moving: the speed goes straight to the rate loop; the reference follows the aircraft,
					 * so it is where the aircraft stopped when the speed reaches zero and the position loop holds it */
					setExpectedAltitudeVelocity(altMgrVelocityRef);
					fcStatusData.altitudeRef = getClampedCurrentAltitude();
				} else {
					controlAltitudeAltWithGains(ALTITUDE_MANAGEMENT_ALT_TASK_PERIOD, fcStatusData.altitudeRef, getClampedCurrentAltitude(), altControlGains);
				}
				break;
			}
			altMgrAltDtAccumulation -= ALTITUDE_MANAGEMENT_ALT_TASK_PERIOD;
		}
	}
}

__ATTR_ITCM_TEXT
void resetAltControlGains() {
	altControlGains.dobGain = ALT_MGR_ALT_CONTROL_SETTING_DOB_GAIN;
}

__ATTR_ITCM_TEXT
void updateAltControlGains(float dt) {
	if (altControlGains.dobGain < 1.0f) {
		altControlGains.dobGain += (dt / ALT_MGR_ALT_CONTROL_SETTING_DOB_TAU) * (1.0f - altControlGains.dobGain);
	}
	if (altControlGains.dobGain > 1.0f) {
		altControlGains.dobGain = 1.0f;
	}
}

__ATTR_ITCM_TEXT
void updateAltCommand() {
	if (fcStatusData.isLandingModeActive) {
		wasTakeOffModeActive = 0;
		wasAltChangeModeActive = 0;
		if (!wasLandingModeActive) {
			if (fcStatusData.isFlying) {
				wasLandingModeActive = 1;
				abortAltCommand();
				startAltCommand(positionCordinateData.zPosition, fcStatusData.altitudeHome - ALT_MGR_LANDING_DELTA, ALT_COMMAND_TYPE_LANDING);
			} else {
				skipAltCommand();
			}
		}
	} else if (fcStatusData.isTakeOffModeActive) {
		wasLandingModeActive = 0;
		wasAltChangeModeActive = 0;
		if (!wasTakeOffModeActive) {
			if (!fcStatusData.isFlying) {
				wasTakeOffModeActive = 1;
				abortAltCommand();
				updatePositionReference();
				float takeOffAlt = getTargetAltForTakeOffCommand();   // from the GCS
				if (takeOffAlt <= 0.0f) {
					takeOffAlt = altMgrTakeOffCommandAlt;             // radio, or no altitude sent: the configured one
				}
				takeOffAlt = fminf(takeOffAlt, ALT_MGR_MAX_ALT_ABOVE_HOME);
				startAltCommand(positionCordinateData.zPosition, positionCordinateData.zPosition + takeOffAlt, ALT_COMMAND_TYPE_TAKEOFF);
			} else {
				skipAltCommand();
			}
		}
	} else if (fcStatusData.isAltChangeModeActive) {
		wasLandingModeActive = 0;
		wasTakeOffModeActive = 0;
		if (!wasAltChangeModeActive) {
			if (fcStatusData.isFlying) {
				wasAltChangeModeActive = 1;
				abortAltCommand();
				startAltCommand(positionCordinateData.zPosition, fminf(fcStatusData.altitudeHome + getTargetAltForAltChangeCommand(), fcStatusData.altitudeHome + ALT_MGR_MAX_ALT_ABOVE_HOME), ALT_COMMAND_TYPE_NORMAL);
			} else {
				skipAltCommand();
			}
		}
	} else {
		wasLandingModeActive = 0;
		wasTakeOffModeActive = 0;
		wasAltChangeModeActive = 0;
		abortAltCommand();
	}
}

/**
 * Expected vertical velocity: the request moved from the current expected velocity (altMgrVelocityRef) by at most
 * the acceleration limit. An upward request is dropped at the ceiling. Call once per tick while flying and in LOCKED.
 */
__ATTR_ITCM_TEXT
float calculateExpectedVelocity(float velocityCommand, float dt) {
	if (positionCordinateData.zPosition >= fcStatusData.altitudeHome + ALT_MGR_MAX_ALT_ABOVE_HOME && velocityCommand > 0.0f) {
		velocityCommand = 0.0f;
	}
	return altMgrVelocityRef + constrainToRangeF(velocityCommand - altMgrVelocityRef, -ALT_MGR_MAX_ACCEL_PERMITTED * dt, ALT_MGR_MAX_ACCEL_PERMITTED * dt);
}

__ATTR_ITCM_TEXT
void manageAltitude(float dt) {
	updateAltCommand();                  // start / abort the takeoff, landing and altitude-change commands
	updateHoverThrottleEstimate(dt);     // learn the hover throttle

	float currentAlt = positionCordinateData.zPosition;
	float normalizedThStickValue = altMgrGetNormalizedThrottle();   // -1..+1, 0 when centred
	uint8_t isThStickActive = !rcData.throttleCentered;

	/* The stick drives the thrust directly before lift-off, and in an emergency: the stick pushed to the bottom
	 * cuts the throttle without any sensor. Within that range the stick only requests a velocity, so the throttle
	 * dipping below lift-off during a normal descent changes nothing. */
	uint8_t isThrustModeActive = isThStickActive && (!fcStatusData.isFlying || normalizedThStickValue <= -ALT_MGR_VEL_MODE_EXIT_STICK_THRESHOLD);

	if (isThStickActive) {
		/* Touching the stick cancels automatic operations */
		fcStatusData.isTakeOffModeActive = 0;
		fcStatusData.isLandingModeActive = 0;
		fcStatusData.isAltChangeModeActive = 0;
		resetAltCommandStates();
		if (isMissionModeActive()) {
			skipAltCommand();
		}
	}

	if (isThrustModeActive) {
		/* DIRECT THRUST: the stick integrates the throttle from the last output; the altitude control is off */
		fcStatusData.currentThrottle = constrainToRangeF(controlData.throttleControl + normalizedThStickValue * ALT_MGR_MANUAL_THROTTLE_SCALE * dt, 0, MAX_PERMISSIBLE_THROTTLE_DELTA);
		controlData.altitudeControl = 0.0f;

		fcStatusData.altitudeHoldState = ALT_HOLD_STATE_IDLE;
		controlData.tiltCompThDelta = 0;
		altMgrCurrentTiltCompThDelta = 0.0f;

		altMgrVelDtAccumulation = 0;
		altMgrAltDtAccumulation = 0;
		fcStatusData.altitudeRef = currentAlt;

		resetAltitudeControl(1);   // PIDs and DOB

		if (!isAltCommandMode()) {
			resetAltCommandStates();
		}
		resetAltControlGains();
	} else {
		/* VELOCITY CONTROL: the stick (or an altitude command) requests a velocity, zero velocity = hold */
		uint8_t isVelocityControlActive = fcStatusData.isFlying;
		if (isVelocityControlActive && fcStatusData.altitudeHoldState == ALT_HOLD_STATE_LOCKED) {
			/* the stick has priority over an altitude command */
			float vMax = getAltitudeMaxVerticalSpeed();
			float vCmd = 0.0f;
			if (isThStickActive) {
				vCmd = normalizedThStickValue * vMax;
			} else if (isAltCommandMode()) {
				vCmd = getAltCommandVelocityRequest(currentAlt, vMax);
			}
			altMgrVelocityRef = calculateExpectedVelocity(vCmd, dt);
			/* the base throttle drifts to the hover estimate, the rate loop absorbs it */
			if (fcStatusData.hoverThrottle > 0.0f) {
				float maxStep = fcStatusData.hoverThrottle * ALT_MGR_BASE_REBASE_RATE_RATIO * dt;
				fcStatusData.currentThrottle += constrainToRangeF(fcStatusData.hoverThrottle - fcStatusData.currentThrottle, -maxStep, maxStep);
			}
		} else {
			altMgrVelocityRef = positionCordinateData.zVelocity;   // keep seeded until LOCKED
		}

		/* mute the DOB while moving (requested faster than 0.05 m/s, or measured faster than 0.2 m/s): it would read the drag balance as a disturbance */
		if (isVelocityControlActive && (fabsf(altMgrVelocityRef) > 0.05f || fabsf(positionCordinateData.zVelocity) > 0.2f)) {
			resetAltControlGains();   // dobGain -> 0, estimate drains
		} else {
			updateAltControlGains(dt);
		}

		applyAltitudeControls(dt, isVelocityControlActive);
		calculateTiltCompThrottle(dt);
	}

	/* altitude commands: thrust ramps and completion */
	if (isAltCommandMode()) {
		manageAltCommand(dt);
	}
	updateFlyingStatus(dt);   // every tick: set at lift-off, cleared after the throttle stays low

	/* on the ground: keep the home altitude on the current position and hold the controllers reset */
	if (!fcStatusData.isFlying) {
		updateAltitudeHomeReference();
		resetAltitudeControl(1);
		controlData.tiltCompThDelta = 0;
		altMgrCurrentTiltCompThDelta = 0.0f;
		altMgrVelDtAccumulation = 0;
		altMgrAltDtAccumulation = 0;
	}

	/* final throttle = base + altitude control (rate loop) + DOB + tilt compensation */
	controlData.throttleControlBase = fcStatusData.currentThrottle + controlData.altitudeControl;
	controlData.throttleControl = controlData.throttleControlBase + controlData.altitudeDOBControl + controlData.tiltCompThDelta;
	controlData.throttleControl = constrainToRangeF(controlData.throttleControl, 0, MAX_PERMISSIBLE_THROTTLE_DELTA);
	fcStatusData.throttleControlPercent = controlData.throttleControl / MAX_PERMISSIBLE_THROTTLE_DELTA;
	fcStatusData.throttlePercent = fcStatusData.currentThrottle / MAX_PERMISSIBLE_THROTTLE_DELTA;
}

__ATTR_ITCM_TEXT
void manageAltitudeTask(void) {
	float dt = getDeltaTime(ALT_MANAGER_TIMER_CHANNEL);
	dt = constrainToRangeF(dt, ALTITUDE_MANAGEMENT_TASK_PERIOD * 0.001f, ALTITUDE_MANAGEMENT_TASK_PERIOD * 4.0f);
	sensorAltitudeData.altProcessDt = dt;
	if (fcStatusData.isConfigMode || fcStatusData.hasCrashed) {
		resetAltitudeManager();
	} else if (fcStatusData.canFly) {
		manageAltitude(dt);
	} else {
		resetAltitudeControl(1);
		updateAltitudeHomeReference();
		resetAltMgrStates();
	}
}

__ATTR_ITCM_TEXT
void doAltitudeManagement(void) {
	if (fcStatusData.isConfigMode || fcStatusData.hasCrashed) {
		resetAltitudeManager();
		return;
	}

	uint8_t dataAvailableMask = loadAltitudeSensorsData();
	float dt = getDeltaTime(SENSOR_ALT_READ_TIMER_CHANNEL);

	altMgrSLAltUpdateDt += dt;
	altMgrSLAltUpdateDt = constrainToRangeF(altMgrSLAltUpdateDt, 0.0001f, ALTITUDE_SENSOR_READ_PERIOD * 10.0f);

	if (fcStatusData.isTerrainSensorExist == 1) {
		altMgrTerrainAltUpdateDt += dt;
		altMgrTerrainAltUpdateDt = constrainToRangeF(altMgrTerrainAltUpdateDt, 0.0001f, ALTITUDE_SENSOR_READ_PERIOD * 10.0f);

		if (!altMgrWasTerrainModeActive && fcStatusData.isTerrainAltModeActive && fcStatusData.isTerrainAltDataReliable) {
			sensorAltitudeData.altitudeTerrainZOffset = positionCordinateData.zPosition - sensorAltitudeData.altitudeTerrainFiltered;
		} else if (altMgrWasTerrainModeActive && !fcStatusData.isTerrainAltModeActive) {
			sensorAltitudeData.altitudeSLZOffset = positionCordinateData.zPosition - sensorAltitudeData.altitudeSLFiltered;
		}
		altMgrWasTerrainModeActive = fcStatusData.isTerrainAltModeActive;
	}

	if (fcStatusData.isTerrainSensorExist == 1) {
		if (dataAvailableMask & SENSOR_DATA_TERRAIN) {
			altMgrTerrainSilentDt = 0.0f;
		} else {
			altMgrTerrainSilentDt += dt;
			if (altMgrTerrainSilentDt >= ALT_MGR_TERRAIN_SILENT_PERIOD) {
				altMgrTerrainSilentDt = ALT_MGR_TERRAIN_SILENT_PERIOD;
				invalidateTerrainAltData();   // the checks below run only on a new frame, a silent sensor would stay valid forever
			}
		}
	}

	if (dataAvailableMask != SENSOR_DATA_NONE) {
		if (dataAvailableMask & SENSOR_DATA_BARO) {
			updateZPositionSL(sensorAltitudeData.altitudeSLZOffset, sensorAltitudeData.altitudeSLScaled, altMgrSLAltUpdateDt);
			altMgrSLAltUpdateDt = 0.0f;
		}
		if (fcStatusData.isTerrainSensorExist == 1) {
			if (dataAvailableMask & SENSOR_DATA_TERRAIN) {
				updateTerrainAltDataReliability(altMgrTerrainAltUpdateDt);
				if (fcStatusData.isTerrainAltDataReliable && fcStatusData.isTerrainAltModeActive && sensorAltitudeData.altitudeTerrainDataValid) {
					updateZPositionTerrain(sensorAltitudeData.altitudeTerrainZOffset, sensorAltitudeData.altitudeTerrain, sensorAltitudeData.altitudeTerrainQual, POSITION_TERRAIN_ALT_DIST_MIN, POSITION_TERRAIN_ALT_DIST_MAX, altMgrTerrainAltUpdateDt);
				}
				altMgrTerrainAltUpdateDt = 0.0f;
			}
		}
	}
}

void resetAltMgrStates() {
	fcStatusData.throttlePercent = 0;
	fcStatusData.currentThrottle = 0;
	controlData.throttleControl = 0;
	controlData.throttleControlBase = 0;
	controlData.tiltCompThDelta = 0;
	altMgrCurrentTiltCompThDelta = 0.0f;
	fcStatusData.isFlying = 0;

	altControlGains.masterPGain = 1.0f;
	altControlGains.ratePGain = 1.0f;
	altControlGains.rateIGain = 1.0f;
	altControlGains.rateDGain = 1.0f;
	altControlGains.dobGain = 1.0f;

	fcStatusData.throttleControlPercent = 0;
	fcStatusData.hoverThrottle = 0;

	altMgrLowThDtAccumulation = 0;
	altMgrLandedDtAccumulation = 0;

	sensorAltitudeData.altitudeTerrainZOffset = 0;
	sensorAltitudeData.altitudeSLZOffset = 0;
	altMgrWasTerrainModeActive = 0;

	fcStatusData.altitudeHoldState = ALT_HOLD_STATE_IDLE;

	wasLandingModeActive = 0;
	wasTakeOffModeActive = 0;
	wasAltChangeModeActive = 0;

	altMgrVelocityRef = 0.0f;

	resetAltCommandStates();
}

void resetAltitudeManager(void) {
	resetAltitudeControl(1);
	resetAltitudeSensors(0);
	resetAltMgrStates();
}
