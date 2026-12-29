#include "MissionNavigationHelper.h"

#include <math.h>
#include <sys/_stdint.h>

#include "../../calibration/Calibration.h"
#include "../../control/position/PositionControl.h"
#include "../../logger/Logger.h"
#include "../../memory/Memory.h"
#include "../../sensors/groundStation/GroundStation.h"
#include "../../status/FCStatus.h"
#include "../../util/MathUtil.h"
#include "../attitude/helpers/HeadingCommandHelper.h"
#include "../position/common/PositionCommon.h"
#include "../position/estimator/PositionEstimatorHelper.h"
#include "../position/helpers/PositionManagerHelper.h"
#include "../position/PositionManager.h"
#include "MissionManager.h"

#ifndef MISSION_MGR_TRACE_ENABLED
#define MISSION_MGR_TRACE_ENABLED 0
#endif

#if MISSION_MGR_TRACE_ENABLED == 1
#define MISSION_TRACE(...) do { char _mmBuf[48]; snprintf(_mmBuf, sizeof(_mmBuf), __VA_ARGS__); logString(_mmBuf); } while (0)
#else
#define MISSION_TRACE(...) ((void)0)
#endif

#define MM_WP() ((unsigned) currentMissionData->currentWaypointIndex)

extern MissionData *currentMissionData;
extern MissionWPData *currentMissionWPData;
extern float missionCruiseSpeed;
extern float missionRTHSpeed;
extern float missionWPCompleteDt;
extern float missionWPDistanceFiltered;
extern float missionVxCommand;
extern float missionVyCommand;
void resetWPStates(void);

// Where the drone holds while the nose turns at the start of a course-locked leg
static float navTurnHoldX = 0.0f;
static float navTurnHoldY = 0.0f;
static float missionXTrackKp;
static float navLegStartX = 0.0f;
static float navLegStartY = 0.0f;
static float navLegUx = 0.0f;
static float navLegUy = 0.0f;
static uint8_t navLegValid = 0;

__ATTR_ITCM_TEXT
static void navigateToWaypoint(float dt) {
	// ---------------------------------------------------------------
	// Position error to waypoint
	// ---------------------------------------------------------------
	float dx = fcStatusData.positionXRefMission - positionCordinateData.xPosition;
	float dy = fcStatusData.positionYRefMission - positionCordinateData.yPosition;
	// ---------------------------------------------------------------
	// Distance to waypoint
	// ---------------------------------------------------------------
	float distance = fastSqrtf(dx * dx + dy * dy);
	// ---------------------------------------------------------------
	// Desired velocity
	// ---------------------------------------------------------------
	float desiredVx = 0.0f;
	float desiredVy = 0.0f;
	// ---------------------------------------------------------------
	// Navigation phase
	//
	// Navigation resumes automatically whenever the aircraft is
	// outside the stop radius.
	// ---------------------------------------------------------------
	if (distance > POSITION_MISSION_WP_STOP_RADIUS) {
		float invDist = 1.0f / distance;
		float remainingDistance = distance - POSITION_MISSION_WP_STOP_RADIUS;
		// Lead: the velocity loop lags the command, so the drone keeps travelling for about this long after the command drops.
		// Brake as if the target were that much nearer, at the speed we are commanding now. 0 = off.
		if (POSITION_MISSION_BRAKE_LEAD_TIME > 0.0f) {
			float cmdSpeed = fastSqrtf(missionVxCommand * missionVxCommand + missionVyCommand * missionVyCommand);
			remainingDistance = fmaxf(remainingDistance - POSITION_MISSION_BRAKE_LEAD_TIME * cmdSpeed, 0.0f);
		}
		float brakingSpeed = fastSqrtf(2.0f * POSITION_MISSION_BRAKE_DECEL * remainingDistance);
		float targetSpeed = fminf(fcStatusData.positionVelMission, brakingSpeed);

		// Default: plain pursuit toward the waypoint
		desiredVx = dx * invDist * targetSpeed;
		desiredVy = dy * invDist * targetSpeed;

		// Cross-track: enabled when Kp > 0, while the target is still ahead along the leg
		if (missionXTrackKp > 0.0f && navLegValid && (dx * navLegUx + dy * navLegUy) > 0.0f) {
			float rx = positionCordinateData.xPosition - navLegStartX;
			float ry = positionCordinateData.yPosition - navLegStartY;
			float e = (-rx * navLegUy) + (ry * navLegUx);   // signed offset, normal n = (-uy, ux)
			float vcMax = fminf(POSITION_MISSION_XTRACK_VMAX, targetSpeed);
			float vc = constrainToRangeF(-missionXTrackKp * e, -vcMax, vcMax);
			float va = fastSqrtf(fmaxf(targetSpeed * targetSpeed - vc * vc, 0.0f));
			desiredVx = navLegUx * va - navLegUy * vc;
			desiredVy = navLegUy * va + navLegUx * vc;
		}
	}

	// ---------------------------------------------------------------
	// Acceleration limiting
	// ---------------------------------------------------------------
	float dvx = desiredVx - missionVxCommand;
	float dvy = desiredVy - missionVyCommand;
	float deltaMag = fastSqrtf(dvx * dvx + dvy * dvy);
	float maxDelta = POSITION_MISSION_MAX_ACCEL * dt;
	if (deltaMag > maxDelta && deltaMag > 0.0001f) {
		float scale = maxDelta / deltaMag;
		dvx *= scale;
		dvy *= scale;
	}

	// ---------------------------------------------------------------
	// Deceleration check (must be computed BEFORE the command is updated)
	// Command is slowing down when the change opposes the current command.
	// ---------------------------------------------------------------
	uint8_t decelerating = ((dvx * missionVxCommand + dvy * missionVyCommand) < 0.0f);

	// ---------------------------------------------------------------
	// Smoothed mission velocity command
	// ---------------------------------------------------------------
	missionVxCommand += dvx;
	missionVyCommand += dvy;

	// ---------------------------------------------------------------
	// Acceleration feedforward (earth frame, signed)
	// Only while decelerating, magnitude capped so it can't saturate
	// the rate loop. Zero while accelerating or cruising.
	// ---------------------------------------------------------------
	float invDt = (dt > 1e-4f) ? (1.0f / dt) : 0.0f;
	float cmdAccX = decelerating ? (dvx * invDt) : 0.0f;
	float cmdAccY = decelerating ? (dvy * invDt) : 0.0f;
	float accMagSq = cmdAccX * cmdAccX + cmdAccY * cmdAccY;
	if (accMagSq > (POSITION_MISSION_FF_ACC_MAX * POSITION_MISSION_FF_ACC_MAX)) {
		float accScale = POSITION_MISSION_FF_ACC_MAX / fastSqrtf(accMagSq);
		cmdAccX *= accScale;
		cmdAccY *= accScale;
	}

	// ---------------------------------------------------------------
	// Feed into position / velocity controller
	// ---------------------------------------------------------------
	setPositionAccelFeedforward(cmdAccX, cmdAccY);
	setExpectedPositionVelocity(dt, missionVxCommand, missionVyCommand);
}

/**
 * Course-lock leg: while the nose is still turning to the bearing the drone holds position
 * at the point where the turn started (no drift in wind), then the leg is flown.
 */
__ATTR_ITCM_TEXT
void updateWpNavCommand(float dt) {
	if (isHeadingCommandComplete()) {
		navigateToWaypoint(dt);
	} else {
		controlPositionCordinatesWithGains(dt, navTurnHoldX, navTurnHoldY, 1.0f);
		// Track the real velocity so the leg starts without a velocity step when the turn ends
		missionVxCommand = positionCordinateData.xVelocity;
		missionVyCommand = positionCordinateData.yVelocity;
	}
}

__ATTR_ITCM_TEXT
uint8_t checkNavCompletion(float dt) {
	float dx = fcStatusData.positionXRefMission - positionCordinateData.xPosition;
	float dy = fcStatusData.positionYRefMission - positionCordinateData.yPosition;
	float distSq = dx * dx + dy * dy;
	missionWPDistanceFiltered += POSITION_MISSION_WP_DISTANCE_LPF_ALPHA * (distSq - missionWPDistanceFiltered);

	// Squared compare: no sqrt needed
	uint8_t insideRadius = (missionWPDistanceFiltered <= POSITION_MISSION_WP_COMPLETE_RADIUS_SQ);
	uint8_t lowGroundSpeed = (getGroundSpeed() <= POSITION_MISSION_WP_COMPLETE_MAX_GROUND_SPEED);

	// Dwell timer: counts continuous time inside the capture radius
	if (insideRadius) {
		if (missionWPCompleteDt < POSITION_MISSION_WP_DWELL_TIMEOUT) {
			missionWPCompleteDt += dt;
		}
	} else {
		// Decay rather than hard-reset: a brief single-cycle excursion
		// (noise) shouldn't erase several seconds of accumulated dwell.
		missionWPCompleteDt = fmaxf(missionWPCompleteDt - dt, 0.0f);
	}
	// Normal path:  inside radius and speed <= COMPLETE_MAX_GROUND_SPEED
	// Fallback:     inside radius for DWELL_TIMEOUT and speed <= DWELL_MAX_GROUND_SPEED (wind)
	uint8_t dwellTimeout = (missionWPCompleteDt >= POSITION_MISSION_WP_DWELL_TIMEOUT);
	uint8_t dwellSpeedOk = (getGroundSpeed() <= POSITION_MISSION_WP_DWELL_MAX_GROUND_SPEED);
	return (insideRadius && (lowGroundSpeed || (dwellTimeout && dwellSpeedOk))) ? 1 : 0;
}

/**
 * Course lock: points the nose along the direction of flight (current position to the target).
 * Waypoints without the lock keep whatever heading the drone already has.
 */
__ATTR_ITCM_TEXT
static void loadMissionHeading(void) {
	cancelHeadingCommand();
	if (currentMissionWPData->courseLock != 0) {
		float dx = fcStatusData.positionXRefMission - positionCordinateData.xPosition;   // north
		float dy = fcStatusData.positionYRefMission - positionCordinateData.yPosition;   // east
		// A bearing is meaningless when the target is too close
		if ((dx * dx + dy * dy) >= MISSION_COURSE_LOCK_MIN_LEG_SQ) {
			float bearing = atan2Approx(dy, dx) * (180.0f / (float) M_PI);   // clockwise from north
			if (bearing < 0.0f) {
				bearing += 360.0f;
			}
			navTurnHoldX = positionCordinateData.xPosition;   // hold here while the nose turns
			navTurnHoldY = positionCordinateData.yPosition;
			setAbsoluteHeadingCommand(bearing);
		}
	}
}

static void setNavTarget(float posX, float posY, float speed, uint8_t lineFromPrevTarget) {
	// Read the previous target before it is overwritten
	float prevX = fcStatusData.positionXRefMission;
	float prevY = fcStatusData.positionYRefMission;

	resetWPStates();
	fcStatusData.positionXRefMission = posX;
	fcStatusData.positionYRefMission = posY;
	fcStatusData.positionVelMission = constrainToRangeF(fabsf(speed), MISSION_MGR_SPEED_MIN, missionCruiseSpeed);
	float dx = posX - positionCordinateData.xPosition;
	float dy = posY - positionCordinateData.yPosition;
	missionWPDistanceFiltered = dx * dx + dy * dy;   // seed with the real distance
	missionWPCompleteDt = 0;

	// Leg line: previous waypoint -> target if the drone is at the previous waypoint, else drone -> target
	float startX = positionCordinateData.xPosition;
	float startY = positionCordinateData.yPosition;
	if (lineFromPrevTarget) {
		float px = startX - prevX;
		float py = startY - prevY;
		if ((px * px + py * py) <= (POSITION_MISSION_XTRACK_PREV_SNAP * POSITION_MISSION_XTRACK_PREV_SNAP)) {
			startX = prevX;
			startY = prevY;
		}
	}
	float legDx = posX - startX;
	float legDy = posY - startY;
	float legLen = fastSqrtf(legDx * legDx + legDy * legDy);
	navLegValid = (legLen >= POSITION_MISSION_XTRACK_MIN_LEG) ? 1 : 0;
	if (navLegValid) {
		navLegStartX = startX;
		navLegStartY = startY;
		navLegUx = legDx / legLen;
		navLegUy = legDy / legLen;
	}
}

__ATTR_ITCM_TEXT
void loadNavCordinates() {
	float posX, posY;
	convertGNSSToXYCordinates(currentMissionWPData->latitude, currentMissionWPData->longitude, fcStatusData.positionLatHome, fcStatusData.positionLongHome, &posX, &posY);
	setNavTarget(posX, posY, currentMissionWPData->velocity, (currentMissionData->currentWaypointIndex > 0) ? 1 : 0);
}

/**
 * Navigation owned by an operation (soft RTH, orbit legs): retargets the navigation to a point in the local frame
 * (metres from home, x north, y east) with the mission's own leg flying: sqrt braking profile, cross-track correction,
 * and the capture test of a waypoint. The speed is limited to the mission cruise speed.
 * The caller owns the heading: this does not touch the heading command.
 */
__ATTR_ITCM_TEXT
void startOpNavigation(float posX, float posY, float speed) {
	setNavTarget(posX, posY, speed, 0);
	missionVxCommand = positionCordinateData.xVelocity;
	missionVyCommand = positionCordinateData.yVelocity;
}

/** Flies toward the target of startOpNavigation(). Returns 1 once it is reached (same test as a waypoint). */
__ATTR_ITCM_TEXT
uint8_t doOpNavigation(float dt) {
	navigateToWaypoint(dt);              // plain leg, no course-lock turn/hold
	return checkNavCompletion(dt);
}

/**
 * Soft RTH (mission operation): retargets the navigation to the home point.
 * The operation then flies the leg through doRTHOpNavigation().
 */
__ATTR_ITCM_TEXT
void startRTHOpNavigation(void) {
	float posX, posY;
	convertGNSSToXYCordinates(fcStatusData.positionLatHome, fcStatusData.positionLongHome, fcStatusData.positionLatHome, fcStatusData.positionLongHome, &posX, &posY);
	startOpNavigation(posX, posY, missionRTHSpeed);
	cancelHeadingCommand();   // no course lock on the way home: the nose keeps its heading
}

/**
 * Navigation owned by the soft RTH operation: flies toward the current navigation target
 * and returns 1 once it is reached. The target is loaded by startRTHOpNavigation().
 */
__ATTR_ITCM_TEXT
uint8_t doRTHOpNavigation(float dt) {
	uint8_t navCompletionStatus = 0;
	if (fcStatusData.isFlying && fcStatusData.isPositionHomeSet) {
		navCompletionStatus = doOpNavigation(dt);
	} else {
		navCompletionStatus = 1;
	}
	return navCompletionStatus;
}

__ATTR_ITCM_TEXT
uint8_t doWPNavigation(float dt) {
	uint8_t navCompletionStatus = 0;
	if (fcStatusData.isFlying && fcStatusData.isPositionHomeSet) {
		if (currentMissionWPData->status == MISSION_STATUS_WIP) {
			loadNavCordinates();
			loadMissionHeading();
			missionVxCommand = positionCordinateData.xVelocity;
			missionVyCommand = positionCordinateData.yVelocity;
			currentMissionWPData->status = MISSION_STATUS_WIP_NAV;
			MISSION_TRACE("[MM] WP%u NAV start\n", MM_WP());
		}
		updateWpNavCommand(dt);
		if (checkNavCompletion(dt)) {
			MISSION_TRACE("[MM] WP%u NAV reached\n", MM_WP());
			navCompletionStatus = 1;
		}
	} else {
		MISSION_TRACE("[MM] WP%u NAV skipped fly=%u home=%u\n", MM_WP(), (unsigned ) fcStatusData.isFlying, (unsigned ) fcStatusData.isPositionHomeSet);
		navCompletionStatus = 1;     // cannot navigate (not flying / no home): assert complete
	}
	return navCompletionStatus;
}

__ATTR_ITCM_TEXT
void missionPositionRelock(void) {
	missionVxCommand = positionCordinateData.xVelocity;
	missionVyCommand = positionCordinateData.yVelocity;
	MISSION_TRACE("[MM] RELOCK after stick override\n");
}

uint8_t initMissionNavigationHelper(void) {
	float xkp = get1KXScaledCalibrationValue(CALIB_PROP_MISSION_XTRACK_KP_ADDR);
	if (xkp < 0.0f || xkp > POSITION_MISSION_XTRACK_KP_MAX) {
		xkp = 0.0f;   // unset, stale or invalid: disabled, which is the safe state
	}
	missionXTrackKp = xkp;
	logPrintf("[MissionNavigationHelper] missionXTrackKp:%.3f\n", missionXTrackKp);
	return 1;
}
