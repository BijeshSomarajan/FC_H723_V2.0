#include "PositionManager.h"

#include <math.h>
#include <sys/_stdint.h>

#include "../../calibration/Calibration.h"
#include "../../control/ControlData.h"
#include "../../control/position/PositionControl.h"
#include "../../dsp/LowPassFilter.h"
#include "../../FCConfig.h"
#include "../../imu/IMU.h"
#include "../../logger/Logger.h"
#include "../../memory/Memory.h"
#include "../../sensors/attitude/AttitudeSensor.h"
#include "../../sensors/position/GNSS.h"
#include "../../sensors/rc/RCSensor.h"
#include "../../status/FCStatus.h"
#include "../../timers/DeltaTimer.h"
#include "../../timers/Scheduler.h"
#include "../../util/MathUtil.h"
#include "../attitude/helpers/HeadingCommandHelper.h"
#include "../mission/MissionManager.h"
#include "estimator/PositionEstimator.h"
#include "estimator/PositionEstimatorHelper.h"
#include "estimator/VenturiBiasEstimator.h"
#include "helpers/OrbitRCHelper.h"
#include "helpers/PositionManagerHelper.h"
#include "helpers/PositionManagerHomeAquisitionHelper.h"

LOWPASSFILTER positionMgrAccXLPF, positionMgrAccYLPF, positionMgrAccZLPF;
LOWPASSFILTER positionMgrVelXLPF, positionMgrVelYLPF, positionMgrVelZLPF;

uint8_t positionManagerWasInStabMode;
POSITION_CORDINATE_DATA positionCordinateData;
POSITION_COMMAND_DATA positionCommandData;

uint8_t postionEKFXIndex = POS_EKF_X_AXIS * POS_EKF_AXIS_DIM;
uint8_t postionEKFYIndex = POS_EKF_Y_AXIS * POS_EKF_AXIS_DIM;
uint8_t postionEKFZIndex = POS_EKF_Z_AXIS * POS_EKF_AXIS_DIM;

float postionMgrRateDtSum, postionMgrPositionDtSum;
float positionMgrPosHoldElapseDtSum;
float positionMgrPosHoldRatePIDGain;
float positionMgrSettleStableTime = 0.0f;

/* Previous-cycle state of "RTH or mission active", used to detect the moment one of them ends */
uint8_t positionMgrWasMissionOrRTHActive = 0;

float positionMgrBrakeVx, positionMgrBrakeVy, positionMgrBrakeAccFFx, positionMgrBrakeAccFFy;
/* Brake entry (release from a fast move): deceleration currently applied along the direction of travel, time spent, active flag */
float positionMgrBrakeEntryAccel = 0.0f, positionMgrBrakeEntryTime = 0.0f;
/* Firmest entry deceleration: the default, replaced at init by the calibration value. Zero = entry disabled (the original ramp is used for every release) */
float positionMgrBrakeEntryDecel = POSITION_MGR_POS_HOLD_BRAKE_ENTRY_DECEL;
uint8_t positionMgrBrakeEntryActive = 0;
void managePositionTask(void);

float positionCruiseSpeed = POSITION_MGR_CRUISE_SPEED_MIN;
float positionMgrBrakeDecel = POSITION_MGR_POS_HOLD_BRAKE_DECEL_MAX;

uint8_t initPositionManager(void) {
	logString("[Position Manager] Init > Start\n");
	uint8_t status = initGNSS();
	if (status) {
		logString("[Position Manager] GNSS Init > Success\n");
	} else {
		logString("[Position Manager] GNSS Init > Failed!\n");
		return 0;
	}

	status = positionEKFInit(&positionEkf) && initVenturiBiasEstimator();
	if (status) {
		logString("[Position Manager] EKF Init > Success\n");

		initPosEstimationHelper();

		logString("[Position Manager] Pos Estimation Helper Init > Success\n");

		lowPassFilterInit(&positionMgrAccXLPF, POSITION_MGR_X_EST_OUTPUT_ACC_LPF_FREQ);
		lowPassFilterInit(&positionMgrAccYLPF, POSITION_MGR_Y_EST_OUTPUT_ACC_LPF_FREQ);
		lowPassFilterInit(&positionMgrAccZLPF, POSITION_MGR_Z_EST_OUTPUT_ACC_LPF_FREQ);

		lowPassFilterInit(&positionMgrVelXLPF, POSITION_MGR_X_EST_OUTPUT_VEL_LPF_FREQ);
		lowPassFilterInit(&positionMgrVelYLPF, POSITION_MGR_Y_EST_OUTPUT_VEL_LPF_FREQ);
		lowPassFilterInit(&positionMgrVelZLPF, POSITION_MGR_Z_EST_OUTPUT_VEL_LPF_FREQ);

		schedulerAddTask(managePositionTask, POSITION_MANAGEMENT_TASK_FREQUENCY, POSITION_MANAGEMENT_TASK_PRIORITY);
		logString("[Position Manager] All tasks   > Started\n");

		initPositionControl(POSITION_MANAGEMENT_POSITION_CONTROL_FREQUENCY, POSITION_MANAGEMENT_RATE_CONTROL_FREQUENCY);

		positionMgrBrakeDecel = fabs(get1KXScaledCalibrationValue(CALIB_PROP_POS_HOLD_BRAKE_DECEL_ADDR));
		positionMgrBrakeDecel = constrainToRangeF(positionMgrBrakeDecel, POSITION_MGR_POS_HOLD_BRAKE_DECEL_MIN, POSITION_MGR_POS_HOLD_BRAKE_DECEL_MAX);

		/* Entry deceleration (fast release). Zero or negative disables the entry (the original ramp is used for every release), anything else is limited to its own range */
		float entryDecel = get1KXScaledCalibrationValue(CALIB_PROP_POS_HOLD_BRAKE_ENTRY_DECEL_ADDR);
		if (entryDecel <= 0.0f) {
			positionMgrBrakeEntryDecel = 0.0f;
		} else {
			positionMgrBrakeEntryDecel = constrainToRangeF(entryDecel, POSITION_MGR_POS_HOLD_BRAKE_ENTRY_DECEL_MIN, POSITION_MGR_POS_HOLD_BRAKE_ENTRY_DECEL_MAX);
		}

		positionCruiseSpeed = fabs(get1KXScaledCalibrationValue(CALIB_PROP_POS_HOLD_CRUISE_SPEED_ADDR));
		positionCruiseSpeed = constrainToRangeF(positionCruiseSpeed, POSITION_MGR_CRUISE_SPEED_MIN, POSITION_MGR_CRUISE_SPEED_MAX);

		logPrintf("[Position Manager] BrakeDecel:%.2f,BrakeEntryDecel:%.2f,CruiseSpeed:%.2f\n",positionMgrBrakeDecel,positionMgrBrakeEntryDecel,positionCruiseSpeed);

	} else {
		logString("[Position Manager] EKF Init > Failed\n");
	}
	return status;
}

__ATTR_ITCM_TEXT
void updatePositionVelocity(float vx, float vy, float vz, float dt) {
	float vel;
	// X Axis
	vel = applyDeadBandFloat(0.0f, vx, POSITION_MGR_X_EST_OUTPUT_VEL_DEADBAND);
	vel = constrainToRangeF(vel, -POSITION_MGR_X_EST_OUTPUT_VEL_MAX, POSITION_MGR_X_EST_OUTPUT_VEL_MAX);
	positionCordinateData.xVelocity = lowPassFilterUpdate(&positionMgrVelXLPF, vel, dt);

	// Y Axis
	vel = applyDeadBandFloat(0.0f, vy, POSITION_MGR_Y_EST_OUTPUT_VEL_DEADBAND);
	vel = constrainToRangeF(vel, -POSITION_MGR_Y_EST_OUTPUT_VEL_MAX, POSITION_MGR_Y_EST_OUTPUT_VEL_MAX);
	positionCordinateData.yVelocity = lowPassFilterUpdate(&positionMgrVelYLPF, vel, dt);

	// Z Axis
	vel = applyDeadBandFloat(0.0f, vz, POSITION_MGR_Z_EST_OUTPUT_VEL_DEADBAND);
	vel = constrainToRangeF(vel, -POSITION_MGR_Z_EST_OUTPUT_VEL_MAX, POSITION_MGR_Z_EST_OUTPUT_VEL_MAX);
	positionCordinateData.zVelocity = lowPassFilterUpdate(&positionMgrVelZLPF, vel, dt);
}

__ATTR_ITCM_TEXT
void updatePositionAcceleration(float ax, float ay, float az, float dt) {
	float acc;
	// X Axis
	acc = applyDeadBandFloat(0.0f, ax, POSITION_MGR_X_EST_OUTPUT_ACC_DEADBAND);
	acc = constrainToRangeF(acc, -POSITION_MGR_X_EST_OUTPUT_ACC_MAX, POSITION_MGR_X_EST_OUTPUT_ACC_MAX);
	positionCordinateData.xAcceleration = lowPassFilterUpdate(&positionMgrAccXLPF, acc, dt);

	// Y Axis
	acc = applyDeadBandFloat(0.0f, ay, POSITION_MGR_Y_EST_OUTPUT_ACC_DEADBAND);
	acc = constrainToRangeF(acc, -POSITION_MGR_Y_EST_OUTPUT_ACC_MAX, POSITION_MGR_Y_EST_OUTPUT_ACC_MAX);
	positionCordinateData.yAcceleration = lowPassFilterUpdate(&positionMgrAccYLPF, acc, dt);

	// Z Axis
	acc = applyDeadBandFloat(0.0f, az, POSITION_MGR_Z_EST_OUTPUT_ACC_DEADBAND);
	acc = constrainToRangeF(acc, -POSITION_MGR_Z_EST_OUTPUT_ACC_MAX, POSITION_MGR_Z_EST_OUTPUT_ACC_MAX);
	positionCordinateData.zAcceleration = lowPassFilterUpdate(&positionMgrAccZLPF, acc, dt);
}

__ATTR_ITCM_TEXT
void resetPositionCommands() {
	positionCommandData.pitchCommand = 0.0f;
	positionCommandData.rollCommand = 0.0f;
	positionCommandData.targetXVel = 0.0f;
	positionCommandData.targetYVel = 0.0f;
	fcStatusData.isMissionComplete = 0;
	positionMgrPosHoldElapseDtSum = 0.0f;
	resetPositionControl(1);
}

__ATTR_ITCM_TEXT
void resetBrakingStates() {
	positionMgrBrakeVx = 0;
	positionMgrBrakeVy = 0;
	positionMgrBrakeAccFFx = 0;
	positionMgrBrakeAccFFy = 0;
}

__ATTR_ITCM_TEXT
void setPositionAccelFeedforward(float axEarth, float ayEarth) {
	positionMgrBrakeAccFFx = axEarth;
	positionMgrBrakeAccFFy = ayEarth;
}

/** Starts the brake entry when the release speed is above ENTRY_MIN_SPEED. Called when braking begins. */
__ATTR_ITCM_TEXT
static void startBrakeEntry(void) {
	float speed = fastSqrtf(positionMgrBrakeVx * positionMgrBrakeVx + positionMgrBrakeVy * positionMgrBrakeVy);
	positionMgrBrakeEntryAccel = 0.0f;
	positionMgrBrakeEntryTime = 0.0f;
	positionMgrBrakeEntryActive = (positionMgrBrakeEntryDecel > 0.0f) && (speed > POSITION_MGR_POS_HOLD_BRAKE_ENTRY_MIN_SPEED + 0.001f);
}

/** One step of the brake entry. Returns 1 while it is running (the caller then skips the normal ramp). */
__ATTR_ITCM_TEXT
static uint8_t doBrakeEntry(float dt) {
	float speed = fastSqrtf(positionMgrBrakeVx * positionMgrBrakeVx + positionMgrBrakeVy * positionMgrBrakeVy);
	positionMgrBrakeEntryTime += dt;

	if (speed <= POSITION_MGR_POS_HOLD_BRAKE_ENTRY_END_SPEED || positionMgrBrakeEntryTime >= POSITION_MGR_POS_HOLD_BRAKE_ENTRY_MAX_TIME) {
		positionMgrBrakeEntryActive = 0;    // the target is already about zero, the normal end of braking follows (low ground speed or its timeout)
		positionMgrBrakeVx = 0.0f;
		positionMgrBrakeVy = 0.0f;
		return 0;
	}
	/* Deceleration wanted: the firmest allowed while fast, then proportional to the speed, so it fades out by itself. It builds up at ENTRY_JERK */
	float wanted = fminf(positionMgrBrakeEntryDecel, speed / POSITION_MGR_POS_HOLD_BRAKE_ENTRY_TAU);
	float maxChange = POSITION_MGR_POS_HOLD_BRAKE_ENTRY_JERK * dt;
	positionMgrBrakeEntryAccel += constrainToRangeF(wanted - positionMgrBrakeEntryAccel, -maxChange, maxChange);

	float ux = positionMgrBrakeVx / speed;      // direction of travel
	float uy = positionMgrBrakeVy / speed;
	float newSpeed = fmaxf(speed - positionMgrBrakeEntryAccel * dt, 0.0f);
	positionMgrBrakeVx = ux * newSpeed;
	positionMgrBrakeVy = uy * newSpeed;
	positionMgrBrakeAccFFx = -ux * positionMgrBrakeEntryAccel;
	positionMgrBrakeAccFFy = -uy * positionMgrBrakeEntryAccel;
	setExpectedPositionVelocity(dt, positionMgrBrakeVx, positionMgrBrakeVy);   // limited by the position PID limit, raise that limit if releases above it should start smoothly
	return 1;
}

__ATTR_ITCM_TEXT
void doBraking(float dt) {
	if (positionMgrBrakeEntryActive && doBrakeEntry(dt)) {
		return;     // fast release: eased deceleration, the braking timeout does not run yet
	}
	positionMgrPosHoldElapseDtSum += dt;
	float step = positionMgrBrakeDecel * dt; /* new define, 1.0f */
	positionMgrBrakeVx -= constrainToRangeF(positionMgrBrakeVx, -step, step);
	positionMgrBrakeVy -= constrainToRangeF(positionMgrBrakeVy, -step, step);

	/* earth-frame decel the ramp is currently commanding, sign opposes motion */
	float sgnx = (positionMgrBrakeVx > 0.0f) ? 1.0f : ((positionMgrBrakeVx < 0.0f) ? -1.0f : 0.0f);
	float sgny = (positionMgrBrakeVy > 0.0f) ? 1.0f : ((positionMgrBrakeVy < 0.0f) ? -1.0f : 0.0f);
	positionMgrBrakeAccFFx = -sgnx * positionMgrBrakeDecel;
	positionMgrBrakeAccFFy = -sgny * positionMgrBrakeDecel;

	float vxCmd = constrainToRangeF(positionMgrBrakeVx, -POSITION_MGR_POS_HOLD_BRAKE_MAX_VELOCITY, POSITION_MGR_POS_HOLD_BRAKE_MAX_VELOCITY);
	float vyCmd = constrainToRangeF(positionMgrBrakeVy, -POSITION_MGR_POS_HOLD_BRAKE_MAX_VELOCITY, POSITION_MGR_POS_HOLD_BRAKE_MAX_VELOCITY);
	setExpectedPositionVelocity(dt, vxCmd, vyCmd);
	// Termination conditions
	uint8_t lowGroundSpeed = (getGroundSpeed() <= POSITION_MGR_POS_HOLD_BRAKE_MIN_GROUND_SPEED);
	uint8_t timeoutReached = (positionMgrPosHoldElapseDtSum >= POSITION_MGR_POS_HOLD_BRAKE_ACTIVE_PERIOD);
	if (lowGroundSpeed || timeoutReached) {
		positionMgrPosHoldElapseDtSum = 0.0f;
		resetBrakingStates();
		resetPositionControl(1);
		positionMgrSettleStableTime = 0.0f;
		fcStatusData.postionHoldState = POS_HOLD_STATE_SETTLING;
	}
}

__ATTR_ITCM_TEXT
void updatePositionRateCommand(float dt) {
	if (isNavModeActive() && isNavDataReliable()) {
		if (isCruiseModeActive() || fcStatusData.postionHoldState == POS_HOLD_STATE_SETTLING || fcStatusData.postionHoldState == POS_HOLD_STATE_BRAKING || fcStatusData.postionHoldState == POS_HOLD_STATE_LOCKED) {
			controlPositionRateWithGains(dt, 1.0f, 1.0f, 1.0f, positionMgrBrakeAccFFx, positionMgrBrakeAccFFy);
			float pitchCommand, rollCommand;
			convertEarthToBodyCordinates(controlData.positionXControl, controlData.positionYControl, sensorAttitudeData.heading, &pitchCommand, &rollCommand);
			positionCommandData.pitchCommand = pitchCommand;
			positionCommandData.rollCommand = rollCommand;
		} else {
			positionMgrPosHoldRatePIDGain = 1.0f;
			resetPositionCommands();
		}
	} else {
		positionMgrPosHoldRatePIDGain = 1.0f;
		resetPositionCommands();
	}
}

__ATTR_ITCM_TEXT
float getMaxCruiseSpeed() {
	return positionCruiseSpeed;
}

__ATTR_ITCM_TEXT
void manageCruiseCommand(float dt) {
	float maxSpeed = getMaxCruiseSpeed();
	float rcStickMaxScale = (float) RC_CHANNEL_DELTA_VALUE * 0.5f;
	float normalizedPitch = (float) rcData.RC_DELTA_DATA[RC_PITCH_CHANNEL_INDEX] / rcStickMaxScale;
	float expectedPitchVel = normalizedPitch * maxSpeed;
	float normalizedRoll = (float) rcData.RC_DELTA_DATA[RC_ROLL_CHANNEL_INDEX] / rcStickMaxScale;
	float expectedRollVel = normalizedRoll * maxSpeed;
	float xVel = 0;
	float yVel = 0;

	//Headless mode rotation
	float refHeading = fcStatusData.isHeadlessModeActive == 1 ? fcStatusData.headingHomeRef : sensorAttitudeData.heading;
	convertBodyToEarthCordinates(expectedPitchVel, expectedRollVel, refHeading, &xVel, &yVel);

	setExpectedPositionVelocity(dt, xVel, yVel);
	updatePositionReference();
	positionCommandData.targetXVel = xVel;
	positionCommandData.targetYVel = yVel;
}

__ATTR_ITCM_TEXT
void updatePositionReferenceWithLead(float vx, float vy, float leadTimeS) {
	if (fcStatusData.canFly && isNavDataReliable() && isPositionHomeSet()) {
		fcStatusData.positionXRef = positionCordinateData.xPosition + vx * leadTimeS;
		fcStatusData.positionYRef = positionCordinateData.yPosition + vy * leadTimeS;
	} else {
		// Guard failed: never leave a stale reference behind, hold where the drone is
		fcStatusData.positionXRef = positionCordinateData.xPosition;
		fcStatusData.positionYRef = positionCordinateData.yPosition;
	}
}

/** A pilot stick touch aborts a running Orbit or mission. RTH is not aborted: it pauses and resumes as before.
 *  The mission mode is switched off, so the mission restarts only when the app starts it again. A heading adjustment in
 *  progress is cancelled and the heading the nose has now is kept. Returns 1 if something was aborted. */
__ATTR_ITCM_TEXT
static uint8_t abortOrbitAndMission(void) {
	uint8_t aborted = 0;
	if (fcStatusData.isOrbitModeActive) {
		cancelOrbitRC();                    // clears the request, cancels the orbit and keeps the heading
		aborted = 1;
	}
	if (isMissionModeActive() && !isRTHModeActive()) {
		abortMission();                     // mission flag, states, Orbit operation, heading command and the complete latch
		aborted = 1;
	}
	if (aborted) {
		if (fcStatusData.isHeadingChangeModeActive) {
			cancelHeadingCommand();
		}
		fcStatusData.headingRef = sensorAttitudeData.heading;   // keep the heading the nose has now, not the slewed reference
		fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;    // controlled stop: brake, settle and lock here
	}
	return aborted;
}

__ATTR_ITCM_TEXT
void updatePositionCordinateCommand(float dt) {

	if (!rcData.pitchCentered || !rcData.rollCentered || !rcData.yawCentered) {
		abortOrbitAndMission();
	}

	if (!rcData.pitchCentered || !rcData.rollCentered) {
		if (isCruiseModeActive() && isNavDataReliable()) {
			manageCruiseCommand(dt);
		} else {
			resetPositionCommands();
		}
		resetBrakingStates();
		positionMgrSettleStableTime = 0.0f;
		fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;
		return;
	}

	if (!isRTHModeActive() && !isMissionModeActive()) {
		if (positionMgrWasMissionOrRTHActive) {
			// Falling edge of RTH / mission, handled once. A completed mission has already set the reference to its final waypoint.
			if (!fcStatusData.isMissionComplete) {
				updatePositionReference();
			}
			resetMissionStates(1);          // clears RTH flags and mission state so RTH can start again. It also cancels the heading command and an Orbit operation, so never per tick
			positionMgrWasMissionOrRTHActive = 0;
		}
	} else {
		positionMgrWasMissionOrRTHActive = 1;
		if (!isRTHModeActive()) {
			resetRTHStates();
		}
	}

	updateOrbitRC(dt);                      // radio press detection (starts an orbit when LOCKED) and dropping a request that RTH, a mission or lost navigation took over

	if (isNavModeActive() && !isNavDataReliable()) {
		// No reliable GNSS data, the position estimate is free running: stay level and let the altitude hold work. RTH, failsafe and a mission only pause: IDLE makes them brake, settle and relock when the data is back
		resetBrakingStates();
		resetPositionCommands();
		positionMgrSettleStableTime = 0.0f;
		fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;
		return;
	}

	if (isNavModeActive() || isRTHModeActive() || isMissionModeActive()) {
		switch (fcStatusData.postionHoldState) {
		case POS_HOLD_STATE_IDLE:
			if (isCruiseModeActive()) {
				// Released from cruise: keep the running velocity controller. Its integrator carries the tilt that holds the speed, so the tilt does not snap to zero at release
				positionCommandData.targetXVel = 0.0f;
				positionCommandData.targetYVel = 0.0f;
				fcStatusData.isMissionComplete = 0;
				positionMgrPosHoldElapseDtSum = 0.0f;
			} else {
				resetPositionCommands();
			}
			resetBrakingStates();
			positionMgrSettleStableTime = 0.0f;
			positionMgrBrakeVx = positionCordinateData.xVelocity;
			positionMgrBrakeVy = positionCordinateData.yVelocity;
			startBrakeEntry();
			fcStatusData.postionHoldState = POS_HOLD_STATE_BRAKING;
			break;
		case POS_HOLD_STATE_BRAKING:
			doBraking(dt);
			break;
		case POS_HOLD_STATE_SETTLING: {
			positionMgrPosHoldElapseDtSum += dt;
			resetBrakingStates();
			setExpectedPositionVelocity(dt, 0.0f, 0.0f);

			uint8_t slow = (getGroundSpeed() <= 2.0f * POSITION_MGR_POS_HOLD_BRAKE_MIN_GROUND_SPEED);
			uint8_t steady = (fabsf(positionCordinateData.xAcceleration) < POSITION_MGR_POS_HOLD_LATCH_ACC_MAX) && (fabsf(positionCordinateData.yAcceleration) < POSITION_MGR_POS_HOLD_LATCH_ACC_MAX);

			if (slow && steady) {
				positionMgrSettleStableTime += dt;
			} else {
				positionMgrSettleStableTime = 0.0f;
			}
			uint8_t settled = (positionMgrSettleStableTime >= POSITION_MGR_POS_HOLD_LATCH_STABLE_TIME_S);
			if ((positionMgrPosHoldElapseDtSum >= POSITION_MGR_POS_HOLD_BRAKE_SETTLING_PERIOD && settled) || positionMgrPosHoldElapseDtSum >= POSITION_MGR_POS_HOLD_SETTLING_TIMEOUT) {
				updatePositionReferenceWithLead(positionCordinateData.xVelocity, positionCordinateData.yVelocity, POSITION_MGR_POS_HOLD_LATCH_LEAD_TIME_S);
				resetPositionControl(1);
				if ((isRTHModeActive() || isMissionModeActive()) && !fcStatusData.isMissionComplete) {
					missionPositionRelock();
				}
				positionMgrPosHoldElapseDtSum = 0.0f;
				positionMgrSettleStableTime = 0.0f;
				fcStatusData.postionHoldState = POS_HOLD_STATE_LOCKED;
			}
			break;
		}
		case POS_HOLD_STATE_LOCKED:
			resetBrakingStates();
			if ((isRTHModeActive() || isMissionModeActive()) && !fcStatusData.isMissionComplete) {
				handleMission(dt);
			} else if (isOrbitModeActive()) {
				handleOrbitRC(dt);
			} else {
				if (!fcStatusData.isFlying) {
					updatePositionReference();      // on the ground: follow the aircraft, so the hold starts from where it lifts off
				}
				controlPositionCordinatesWithGains(dt, fcStatusData.positionXRef, fcStatusData.positionYRef, 1.0f);
			}
			break;
		}
	} else {
		positionMgrPosHoldElapseDtSum = 0;
		positionMgrSettleStableTime = 0.0f;
		positionMgrWasMissionOrRTHActive = 0;
		fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;
		resetPositionCommands();
		resetMissionStates(1);
		cancelOrbitRC();
	}
}

__ATTR_ITCM_TEXT
void managePositionTask(void) {
	if (!fcStatusData.isConfigMode && !fcStatusData.hasCrashed) {
		float dt = getDeltaTime(POSITION_MANAGER_TASK_TIMER_CHANNEL);
		dt = constrainToRangeF(dt, POSITION_MANAGEMENT_TASK_PERIOD * 0.001f, POSITION_MANAGEMENT_TASK_PERIOD * 4.0f);

		float axEarth = applyDeadBandFloat(0, imuData.axEarthLinear, POSITION_MGR_X_EST_INPUT_ACC_DEADBAND);
		float ayEarth = applyDeadBandFloat(0, imuData.ayEarthLinear, POSITION_MGR_Y_EST_INPUT_ACC_DEADBAND);
		float azEarth = applyDeadBandFloat(0, imuData.azEarthLinear, POSITION_MGR_Z_EST_INPUT_ACC_DEADBAND);

		float axEarthNED = 0;
		float ayEarthNED = 0;
		float azEarthNED = 0;

		//0. Align the IMU earth acclerations to NED.
		alignEarthAccelToNED(axEarth, ayEarth, azEarth, &axEarthNED, &ayEarthNED, &azEarthNED);

		// 1. Prediction (Using raw or slightly scaled earth-frame acc)
		positionEKFPredict(&positionEkf, axEarthNED, ayEarthNED, azEarthNED, dt);

		float *x = positionEkf.x;
		positionCordinateData.xPosition = x[postionEKFXIndex + POS_EKF_STATE_P];
		positionCordinateData.xAccelerationBias = x[postionEKFXIndex + POS_EKF_STATE_B];

		positionCordinateData.yPosition = x[postionEKFYIndex + POS_EKF_STATE_P];
		positionCordinateData.yAccelerationBias = x[postionEKFYIndex + POS_EKF_STATE_B];

		positionCordinateData.zPosition = x[postionEKFZIndex + POS_EKF_STATE_P];
		positionCordinateData.zAccelerationBias = x[postionEKFZIndex + POS_EKF_STATE_B];

		// 2. Filtered Acceleration
		updatePositionAcceleration(axEarthNED - positionCordinateData.xAccelerationBias, ayEarthNED - positionCordinateData.yAccelerationBias, azEarthNED - positionCordinateData.zAccelerationBias, dt);

		// 3. Filtered Velocity
		updatePositionVelocity(x[postionEKFXIndex + POS_EKF_STATE_V], x[postionEKFYIndex + POS_EKF_STATE_V], x[postionEKFZIndex + POS_EKF_STATE_V], dt);

		postionMgrRateDtSum += dt;
		while (postionMgrRateDtSum >= POSITION_MANAGEMENT_RATE_CONTROL_PERIOD) {
			updatePositionRateCommand(POSITION_MANAGEMENT_RATE_CONTROL_PERIOD);
			postionMgrRateDtSum -= POSITION_MANAGEMENT_RATE_CONTROL_PERIOD;
		}
		postionMgrPositionDtSum += dt;
		while (postionMgrPositionDtSum >= POSITION_MANAGEMENT_POSITION_CONTROL_PERIOD) {
			updatePositionCordinateCommand( POSITION_MANAGEMENT_POSITION_CONTROL_PERIOD);
			postionMgrPositionDtSum -= POSITION_MANAGEMENT_POSITION_CONTROL_PERIOD;
		}

		positionCordinateData.positionProcessDt = dt;
	}
}

__ATTR_ITCM_TEXT
void loadAndProcessGNSSData() {
	if (readGNSSData()) {
		float dt = getDeltaTime(POSITION_MANAGER_GNSS_TIMER_CHANNEL);
		gnssData.updateDt = dt;
		updateGNSSDataReliability(dt);
		if (isNavDataReliable()) {
			uint8_t wasHomeJustSet = 0;
			if (!isPositionHomeSet()) {
				updateHomePositionAcquisition(dt);
				wasHomeJustSet = fcStatusData.isPositionHomeSet;
			}
			if (isPositionHomeSet()) {
				convertGNSSToXYCordinates(gnssData.latitude, gnssData.longitude, fcStatusData.positionLatHome, fcStatusData.positionLongHome, &positionCordinateData.xPositionRaw, &positionCordinateData.yPositionRaw);
				if (wasHomeJustSet) {
					resetPVEstimation(POS_EKF_X_AXIS, 1);
					resetPVEstimation(POS_EKF_Y_AXIS, 1);
					fcStatusData.positionXHome = positionCordinateData.xPositionRaw;
					fcStatusData.positionYHome = positionCordinateData.yPositionRaw;
				}
				// Update Velocity and Position
				updateXYVelocityGNSS(gnssData.sAcc, gnssData.velN, gnssData.velE, dt);
				updateZVelocityGNSS(gnssData.sAcc, -gnssData.velD, dt); //GNSS is +ve down ( NED )
				updateXYPositionGNSS(gnssData.hAcc, positionCordinateData.xPositionRaw, positionCordinateData.yPositionRaw, dt);
				updateZPositionGNSS(gnssData.vAcc, gnssData.heightMSL - fcStatusData.positionZHome, dt);
			}
		} else {
			if (!isPositionHomeSet()) {
				resetHomePositionAcquisition();
			}
		}
	}
}

__ATTR_ITCM_TEXT
void doPositionManagement() {
	if (fcStatusData.isConfigMode || fcStatusData.hasCrashed) {
		resetPositionManager(0);
	} else if (fcStatusData.canStabilize && !positionManagerWasInStabMode) {
		resetPositionManager(0);
		positionManagerWasInStabMode = 1;
	} else if (positionManagerWasInStabMode && fcStatusData.isStabilized) {
		positionManagerWasInStabMode = 0;
	} else if (!fcStatusData.isRCHealthy && fcStatusData.isFlying && isNavModeActive()) {
		fcStatusData.isFailSafeModeActive = 1;
	}
	loadAndProcessGNSSData();
}

void resetPositionManager(uint8_t hard) {
	lowPassFilterReset(&positionMgrAccXLPF);
	lowPassFilterReset(&positionMgrAccYLPF);
	lowPassFilterReset(&positionMgrAccZLPF);

	lowPassFilterReset(&positionMgrVelXLPF);
	lowPassFilterReset(&positionMgrVelYLPF);
	lowPassFilterReset(&positionMgrVelZLPF);

	positionEKFReset(&positionEkf, POS_EKF_X_AXIS, 0);
	positionEKFReset(&positionEkf, POS_EKF_Y_AXIS, 0);
	positionEKFReset(&positionEkf, POS_EKF_Z_AXIS, 0);

	resetVenturiBiasEstimator();
	resetPositionControl(1);
	resetHomePositionAcquisition();

	positionManagerWasInStabMode = 0;
	positionCommandData.pitchCommand = 0.0f;
	positionCommandData.rollCommand = 0.0f;

	positionMgrSettleStableTime = 0.0f;
	positionMgrWasMissionOrRTHActive = 0;
	positionMgrPosHoldElapseDtSum = 0;
	positionMgrPosHoldRatePIDGain = 1.0f;
	fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;

	resetMissionStates(1);
	cancelOrbitRC();

	fcStatusData.isFailSafeModeActive = 0;

	if (hard) {
		fcStatusData.isPositionHomeSet = 0;
	}

}
