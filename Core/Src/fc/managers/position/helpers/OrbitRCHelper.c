#include "OrbitRCHelper.h"

#include <sys/_stdint.h>

#include "../../../logger/Logger.h"
#include "../../../sensors/rc/RCSensor.h"
#include "../../../status/FCStatus.h"
#include "../../../util/MathUtil.h"
#include "../../mission/OrbitHelper.h"
#include "../PositionManager.h"
#include "PositionManagerHelper.h"

static int8_t rcTrimReading = 0;                // trim direction read on the last tick: 0 rest, +1 clockwise, -1 counter-clockwise
static float rcTrimReadingTime = 0.0f;           // s, how long that reading has held
static uint8_t rcTrimReleased = 1;                // the trim has been at rest long enough since the last press

/** Vario: its travel maps to ORBIT_RC_RADIUS_MIN..MAX metres. */
static float orbitRCReadRadius(void) {
	float r = mapToRangeFloat(rcData.RC_DELTA_DATA[RC_ORBIT_RADIUS_CHANNEL_INDEX], RC_CHANNEL_MIN_VALUE + ORBIT_RC_RADIUS_RC_OFFSET, RC_CHANNEL_MAX_VALUE, ORBIT_RC_RADIUS_MIN, ORBIT_RC_RADIUS_MAX);
	return constrainToRangeF(r, ORBIT_RC_RADIUS_MIN, ORBIT_RC_RADIUS_MAX);
}

/** Trim joystick: the rest band reads 0 (no press), above it +1 (clockwise), below it -1 (counter-clockwise). */
static int8_t orbitRCReadDirection(void) {
	float rcFloat = (float) rcData.RC_DELTA_DATA[RC_ORBIT_DIRECTION_CHANNEL_INDEX];
	if (rcFloat > RC_CHANNEL_MAX_VALUE * 0.7f && rcFloat < RC_CHANNEL_MAX_VALUE * 0.8f) {
		return 0;
	} else if (rcFloat > RC_CHANNEL_MAX_VALUE * 0.8f) {
		return 1;
	} else {
		return -1;
	}
}

/** Face channel: above the middle = face out, otherwise face in (the default). */
static uint8_t orbitRCReadFaceOut(void) {
	return (rcData.RC_DELTA_DATA[RC_ORBIT_FACE_CHANNEL_INDEX] > RC_CHANNEL_MID_VALUE) ? 0 : 1;
}

static void orbitRCClearRequest(void) {
	fcStatusData.isOrbitModeActive = 0;
}

static uint8_t orbitRCAllowed(void) {
	return fcStatusData.isFlying && isNavDataReliable() && isNavModeActive() && !isRTHModeActive() && !isMissionModeActive() && !isCruiseModeActive() && fcStatusData.postionHoldState == POS_HOLD_STATE_LOCKED;
}

uint8_t cancelOrbitRC(void) {
	uint8_t wasRunning = cancelOrbit();
	orbitRCClearRequest();
	return wasRunning;
}

static void orbitRCOnPress(int8_t dir) {
	if (fcStatusData.isOrbitModeActive) {         // running: a press changes nothing
		return;
	}
	if (!orbitRCAllowed()) {
		return;
	}
	ORBIT_PARAMS p;
	p.radius = orbitRCReadRadius();               // sampled once, now
	p.speed = ORBIT_RC_SPEED;
	p.ccw = (dir < 0) ? 0 : 1;
	p.faceOut = orbitRCReadFaceOut();
	p.hasCenter = 0;                              // one radius ahead of the nose
	p.centerX = 0.0f;
	p.centerY = 0.0f;
	p.recenter = ORBIT_RC_RECENTER;
	p.iterations = ORBIT_RC_ITERATIONS;
	if (startOrbit(&p)) {                         // a rejection is logged by the helper: a new press is needed
		fcStatusData.isOrbitModeActive = 1;
	}
}

/** Press detection for a momentary trim joystick. A press counts once the deflection holds for the press debounce,
 *  and the next press only after the trim has been centred for the release debounce. */
void updateOrbitRC(float dt) {
	int8_t dir = fcStatusData.isRCHealthy ? orbitRCReadDirection() : 0;
	if (dir == rcTrimReading) {
		rcTrimReadingTime += dt;
	} else {
		rcTrimReading = dir;
		rcTrimReadingTime = 0.0f;
	}
	if (rcTrimReading == 0) {
		if (rcTrimReadingTime >= ORBIT_RC_RELEASE_DEBOUNCE_S) {
			rcTrimReleased = 1;
		}
	} else if (rcTrimReleased && rcTrimReadingTime >= ORBIT_RC_PRESS_DEBOUNCE_S) {
		rcTrimReleased = 0;
		orbitRCOnPress(rcTrimReading);
	}
	// RTH, a mission, cruise mode or a navigation loss took over: the request is gone
	if (fcStatusData.isOrbitModeActive && !isOrbitModeActive()) {
		if (cancelOrbitRC()) {
			fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;
		}
		logString("[Orbit] request dropped\n");
	}
}

void handleOrbitRC(float dt) {
	handleOrbit(dt);
	if (!isOrbitActive()) {
		if (isOrbitComplete()) {
			updatePositionReference();            // the drone is at rest at the end point: hold it there
		} else {
			fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;   // cancelled by the helper (navigation lost): controlled stop
		}
		orbitRCClearRequest();                    // a new press is needed for the next run
	}
}
