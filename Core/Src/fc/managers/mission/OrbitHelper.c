#include "OrbitHelper.h"

#include <math.h>
#include <sys/_stdint.h>

#include "../../control/position/PositionControl.h"
#include "../../logger/Logger.h"
#include "../../memory/Memory.h"
#include "../../sensors/attitude/AttitudeSensor.h"
#include "../../status/FCStatus.h"
#include "../../util/MathUtil.h"
#include "../attitude/helpers/HeadingCommandHelper.h"
#include "../position/common/PositionCommon.h"
#include "../position/estimator/PositionEstimatorHelper.h"
#include "../position/helpers/PositionManagerHelper.h"
#include "../position/PositionManager.h"
#include "MissionNavigationHelper.h"

typedef enum {
	ORBIT_PHASE_IDLE = 0,
	ORBIT_PHASE_ENTRY,       // fly to the nearest point on the circle, turning the nose to face in or out on the way
	ORBIT_PHASE_ALIGN,       // hold until the nose has arrived
	ORBIT_PHASE_ORBIT,       // the iterations
	ORBIT_PHASE_SETTLE,      // hold where the orbit ended
	ORBIT_PHASE_RECENTER,    // fly to the centre (only when requested)
	ORBIT_PHASE_RESTORE      // hold, turn the nose back to the heading it had at the start
} ORBIT_PHASE;

static ORBIT_PHASE orbitPhase = ORBIT_PHASE_IDLE;
static uint8_t orbitComplete = 0;
static uint8_t orbitRecenter = 0;
static uint8_t orbitPrevValid = 0;

static float orbitCenterX = 0.0f, orbitCenterY = 0.0f;
static float orbitEntryX = 0.0f, orbitEntryY = 0.0f;
static float orbitOrigHeading = 0.0f;     // nose heading at the start, restored at the end
static float orbitFaceHeading = 0.0f;     // nose heading at the entry point: toward the centre (face in) or away (face out). Constant
static float orbitFaceOffset = 0.0f;      // 0 = face in, 180 = face out
static float orbitNoseHold = 0.0f;        // nose direction held in SETTLE and RECENTER
static float orbitHdgTarget = 0.0f;       // orbit nose target: driven by the orbit rate, corrected slowly by the measured bearing
static float orbitHoldX = 0.0f, orbitHoldY = 0.0f;       // held in ALIGN, SETTLE and RESTORE
static float orbitRadius = 0.0f, orbitOrbitSpeed = 0.0f, orbitLegSpeed = ORBIT_SPEED_MIN;   // legs fly through the mission navigation
static float orbitDirection = 1.0f;       // +1 clockwise, -1 counter-clockwise (seen from above)
static float orbitTargetAngle = 0.0f;     // rad, iterations * 2*pi
static float orbitPrevRx = 0.0f, orbitPrevRy = 0.0f, orbitSwept = 0.0f;
static float orbitStableTime = 0.0f;
static float orbitRecenterTime = 0.0f, orbitRecenterLimit = 0.0f;   // elapsed and allowed time of the recentre leg
static float orbitEntryTime = 0.0f, orbitEntryLimit = 0.0f;         // elapsed and allowed time of the entry leg
static float orbitVxCmd = 0.0f, orbitVyCmd = 0.0f;       // own velocity command

/* ---------------------------------------------------------------- helpers */

static uint8_t orbitReject(uint8_t code) {
	logPrintf("[Orbit] rejected:%u\n", (unsigned) code);
	return 0;
}

static void orbitSetPhase(ORBIT_PHASE phase) {
	if (phase != orbitPhase) {
		logPrintf("[Orbit] phase:%u->%u\n", (unsigned) orbitPhase, (unsigned) phase);
	}
	orbitPhase = phase;
	orbitStableTime = 0.0f;
}

static void orbitTrackVelocity(void) {
	orbitVxCmd = positionCordinateData.xVelocity;
	orbitVyCmd = positionCordinateData.yVelocity;
}

static void orbitHoldAt(float x, float y, float dt) {
	controlPositionCordinatesWithGains(dt, x, y, 1.0f);
	orbitTrackVelocity();
}

static void orbitCaptureHold(void) {
	orbitHoldX = positionCordinateData.xPosition;
	orbitHoldY = positionCordinateData.yPosition;
}

/** Orbit: lightly smoothed velocity setpoint and an analytic acceleration feedforward (not differentiated from the noisy setpoint). */
__ATTR_ITCM_TEXT
static void orbitCommandVelocityFF(float desiredVx, float desiredVy, float ffx, float ffy, float dt) {
	float alpha = dt / (ORBIT_CMD_TAU + dt);
	orbitVxCmd += alpha * (desiredVx - orbitVxCmd);
	orbitVyCmd += alpha * (desiredVy - orbitVyCmd);
	float accMagSq = ffx * ffx + ffy * ffy;
	if (accMagSq > (ORBIT_FF_ACC_MAX * ORBIT_FF_ACC_MAX)) {
		float s = ORBIT_FF_ACC_MAX / fastSqrtf(accMagSq);
		ffx *= s;
		ffy *= s;
	}
	setPositionAccelFeedforward(ffx, ffy);
	setExpectedPositionVelocity(dt, orbitVxCmd, orbitVyCmd);
}

/** Entry and centre legs: the mission's own navigation (speed profile, cross-track, capture test). Heading is owned here. */
static void orbitStartLeg(float x, float y, float speed) {
	startOpNavigation(x, y, speed);
}

/* ---------------------------------------------------------------- phase transitions */

static void orbitFinish(void) {
	cancelHeadingCommand();
	orbitSetPhase(ORBIT_PHASE_IDLE);
	orbitComplete = 1;
	logString("[Orbit] complete\n");
}

static void orbitBeginRestore(uint8_t atCenter) {
	setAbsoluteHeadingCommandWithRate(orbitOrigHeading, ORBIT_TURN_RATE);   // turn the nose back to the heading it had at the start
	if (atCenter) {
		orbitHoldX = orbitCenterX;            // the leg ended within its capture radius: hold on the centre itself
		orbitHoldY = orbitCenterY;
	} else {
		orbitCaptureHold();
	}
	orbitTrackVelocity();
	orbitSetPhase(ORBIT_PHASE_RESTORE);
}

static void orbitBeginAfterSettle(void) {
	if (orbitRecenter) {
		float recenterSpeed = orbitLegSpeed;
		if (ORBIT_RECENTER_MAX_SPEED > 0.0f) {
			recenterSpeed = fminf(recenterSpeed, ORBIT_RECENTER_MAX_SPEED);   // a short leg from the end of the circle: slower means less run-on at the centre
		}
		orbitStartLeg(orbitCenterX, orbitCenterY, recenterSpeed);
		float legDx = orbitCenterX - positionCordinateData.xPosition;
		float legDy = orbitCenterY - positionCordinateData.yPosition;
		orbitRecenterTime = 0.0f;
		orbitRecenterLimit = ORBIT_RECENTER_TIME_MARGIN + ORBIT_RECENTER_TIME_FACTOR * fastSqrtf(legDx * legDx + legDy * legDy) / fmaxf(fcStatusData.positionVelMission, ORBIT_SPEED_MIN);
		orbitSetPhase(ORBIT_PHASE_RECENTER);
	} else {
		orbitBeginRestore(0);
	}
}

static void orbitBeginSettle(void) {
	orbitNoseHold = wrap360(orbitHdgTarget);  // the nose direction at the end of the orbit
	setAbsoluteHeadingCommand(orbitNoseHold);
	orbitCaptureHold();                       // hold where the orbit ended
	orbitTrackVelocity();
	orbitSetPhase(ORBIT_PHASE_SETTLE);
}

static void orbitBeginOrbit(void) {
	orbitSwept = 0.0f;
	orbitPrevValid = 0;                       // seeded on the first orbit cycle
	orbitHdgTarget = orbitFaceHeading;        // the nose is already there
	orbitTrackVelocity();
	orbitSetPhase(ORBIT_PHASE_ORBIT);
}

static void orbitBeginAlign(void) {
	setAbsoluteHeadingCommandWithRate(orbitFaceHeading, ORBIT_TURN_RATE);   // turn the nose to face in or out
	orbitHoldX = orbitEntryX;
	orbitHoldY = orbitEntryY;
	orbitTrackVelocity();
	orbitSetPhase(ORBIT_PHASE_ALIGN);
}

static void orbitBeginEntry(void) {
	setAbsoluteHeadingCommandWithRate(orbitFaceHeading, ORBIT_TURN_RATE);   // turn the nose to face in or out while flying to the entry point
	orbitStartLeg(orbitEntryX, orbitEntryY, orbitLegSpeed);
	float entryDx = orbitEntryX - positionCordinateData.xPosition;
	float entryDy = orbitEntryY - positionCordinateData.yPosition;
	orbitEntryTime = 0.0f;
	orbitEntryLimit = ORBIT_ENTRY_TIME_MARGIN + ORBIT_ENTRY_TIME_FACTOR * fastSqrtf(entryDx * entryDx + entryDy * entryDy) / fmaxf(fcStatusData.positionVelMission, ORBIT_SPEED_MIN);   // the navigation's own speed: it is limited to the cruise speed
	orbitSetPhase(ORBIT_PHASE_ENTRY);
}

/* ---------------------------------------------------------------- orbit */

/** Returns 1 when the last iteration is finished and the drone is nearly at rest. */
__ATTR_ITCM_TEXT
static uint8_t runOrbit(float dt) {
	float px = positionCordinateData.xPosition - orbitCenterX;
	float py = positionCordinateData.yPosition - orbitCenterY;
	float d = fastSqrtf(px * px + py * py);
	if (d < ORBIT_MIN_DIST) {
		return 1;                             // at the centre: the orbit is meaningless
	}
	float rx = px / d;                        // unit vector, centre -> drone (north, east)
	float ry = py / d;

	if (orbitPrevValid) {                     // swept angle, positive in the direction of travel
		orbitSwept += orbitDirection * (orbitPrevRx * ry - orbitPrevRy * rx);
	}
	orbitPrevRx = rx;
	orbitPrevRy = ry;
	orbitPrevValid = 1;

	float arcRemaining = (orbitTargetAngle - orbitSwept) * orbitRadius;
	float arcDone = fmaxf(orbitSwept, 0.0f) * orbitRadius;
	if (arcRemaining <= ORBIT_DONE_ARC && getGroundSpeed() <= ORBIT_DONE_SPEED) {
		return 1;
	}

	// Tangential speed and the acceleration of its start/end profile
	float vr = constrainToRangeF(-ORBIT_RADIAL_KP * (d - orbitRadius), -ORBIT_RADIAL_VMAX, ORBIT_RADIAL_VMAX);
	float vt = fastSqrtf(fmaxf(orbitOrbitSpeed * orbitOrbitSpeed - vr * vr, 0.0f));
	float aTan = 0.0f;
	float startSpeed = fastSqrtf(2.0f * ORBIT_BRAKE_DECEL * (arcDone + ORBIT_ARC_STOP));
	float endSpeed = fastSqrtf(2.0f * ORBIT_BRAKE_DECEL * fmaxf(arcRemaining - ORBIT_ARC_STOP, 0.0f));
	if (startSpeed < vt) {
		vt = startSpeed;
		aTan = ORBIT_BRAKE_DECEL;
	}
	if (endSpeed < vt) {
		vt = endSpeed;
		aTan = -ORBIT_BRAKE_DECEL;
	}

	// Heading gate on the smooth nose target, not on the noisy bearing
	float hdgErr = fabsf(wrap180(orbitHdgTarget - sensorAttitudeData.heading));
	float hdgScale = constrainToRangeF((ORBIT_HDG_ZERO_DEG - hdgErr) / (ORBIT_HDG_ZERO_DEG - ORBIT_HDG_FULL_DEG), 0.0f, 1.0f);
	vt *= hdgScale;
	if (hdgScale < 1.0f) {
		aTan = 0.0f;
	}

	// Nose target: driven by the orbit rate, corrected slowly by the measured bearing (complementary filter).
	// The bearing to the centre turns the same way as the drone moves; face out adds 180
	float bearing = wrap360(calculateBearing(px, py) + orbitFaceOffset);
	float omegaDeg = orbitDirection * (vt / orbitRadius) * (180.0f / (float) M_PI);
	orbitHdgTarget = wrap360(orbitHdgTarget + (omegaDeg + ORBIT_HDG_TRACK_K * wrap180(bearing - orbitHdgTarget)) * dt);
	setAbsoluteHeadingCommand(orbitHdgTarget);

	// Setpoint, and an analytic feedforward: centripetal (toward the centre) plus the profile's tangential acceleration
	// Tangent for increasing angle (clockwise seen from above) is (-ry, rx)
	float tx = orbitDirection * (-ry);
	float ty = orbitDirection * (rx);
	float centripetal = (vt * vt) / orbitRadius;
	orbitCommandVelocityFF(tx * vt + rx * vr, ty * vt + ry * vr, -centripetal * rx + aTan * tx, -centripetal * ry + aTan * ty, dt);
	return 0;
}

/* ---------------------------------------------------------------- sequence */

__ATTR_ITCM_TEXT
static void runSequence(float dt) {

	switch (orbitPhase) {
	case ORBIT_PHASE_ENTRY:
		orbitEntryTime += dt;
		if (doOpNavigation(dt)) {
			orbitBeginAlign();
		} else if (orbitEntryTime > orbitEntryLimit) {
			// The drone did not reach the entry point in time: abort rather than start the circle with an offset.
			// The caller sees active = 0 and complete = 0 and brings the drone to a controlled stop
			logString("[Orbit] entry timeout, aborting\n");
			cancelOrbit();
		}
		break;

	case ORBIT_PHASE_ALIGN:
		orbitHoldAt(orbitHoldX, orbitHoldY, dt);
		if (isHeadingCommandComplete()) {
			orbitBeginOrbit();
		}
		break;

	case ORBIT_PHASE_ORBIT:
		if (runOrbit(dt)) {
			orbitBeginSettle();
		}
		break;

	case ORBIT_PHASE_SETTLE:
		orbitHoldAt(orbitHoldX, orbitHoldY, dt);
		if (getGroundSpeed() <= ORBIT_SETTLE_SPEED) {
			orbitStableTime += dt;
		} else {
			orbitStableTime = 0.0f;
		}
		if (orbitStableTime >= ORBIT_SETTLE_TIME) {
			orbitBeginAfterSettle();
		}
		break;

	case ORBIT_PHASE_RECENTER:
		orbitRecenterTime += dt;
		if (doOpNavigation(dt)) {
			orbitBeginRestore(1);
		} else if (orbitRecenterTime > orbitRecenterLimit) {
			// Cut off: wind keeps the drone from settling inside the capture radius. Hand over to position hold
			float rx = orbitCenterX - positionCordinateData.xPosition;
			float ry = orbitCenterY - positionCordinateData.yPosition;
			logString("[Orbit] recenter timeout, holding\n");
			orbitBeginRestore((rx * rx + ry * ry) <= (ORBIT_RECENTER_HOLD_MAX_DIST * ORBIT_RECENTER_HOLD_MAX_DIST) ? 1 : 0);   // hold on the centre if close, else where it is
		}
		break;

	case ORBIT_PHASE_RESTORE:
		orbitHoldAt(orbitHoldX, orbitHoldY, dt);
		if (isHeadingCommandComplete()) {
			orbitFinish();
		}
		break;

	default:
		break;
	}
}

/* ---------------------------------------------------------------- public interface */

void initOrbitHelper(void) {
	orbitPhase = ORBIT_PHASE_IDLE;
	orbitComplete = 0;
	orbitRecenter = 0;
	orbitPrevValid = 0;
	orbitSwept = 0.0f;
	orbitStableTime = 0.0f;
	orbitVxCmd = 0.0f;
	orbitVyCmd = 0.0f;
}

uint8_t startOrbit(const ORBIT_PARAMS *p) {
	if (p == 0) {
		return orbitReject(9);
	}
	if (orbitPhase != ORBIT_PHASE_IDLE) {
		return orbitReject(7);                // already running
	}
	if (!fcStatusData.isFlying || !isNavDataReliable()) {
		return orbitReject(8);
	}
	if (!(p->radius >= ORBIT_MIN_RADIUS && p->radius <= ORBIT_MAX_RADIUS)) {
		return orbitReject(1);
	}
	if (!(p->speed >= ORBIT_SPEED_MIN && p->speed <= ORBIT_SPEED_MAX)) {
		return orbitReject(2);
	}
	if (p->iterations < 1 || p->iterations > ORBIT_MAX_ITERATIONS) {
		return orbitReject(3);
	}
	if (p->hasCenter && !(isfinite(p->centerX) && isfinite(p->centerY))) {
		return orbitReject(4);
	}
	if ((float) p->iterations * 2.0f * (float) M_PI * p->radius > ORBIT_MAX_ARC) {
		return orbitReject(5);
	}

	float x0 = positionCordinateData.xPosition;
	float y0 = positionCordinateData.yPosition;
	float h0 = sensorAttitudeData.heading;
	float hx = cosApproxF(convertDegToRadF(h0));       // nose direction (north, east)
	float hy = sinApproxF(convertDegToRadF(h0));

	float cx, cy;
	if (p->hasCenter) {
		cx = p->centerX;
		cy = p->centerY;
	} else {
		cx = x0 + p->radius * hx;             // one radius ahead of the nose: the drone is already on the circle
		cy = y0 + p->radius * hy;
	}

	// Entry point: nearest point on the circle. At the centre itself, the point behind the nose (face in) or ahead of it
	// (face out), so no turn is needed on the way
	float dx = x0 - cx;
	float dy = y0 - cy;
	float d = fastSqrtf(dx * dx + dy * dy);
	float ux, uy;
	if (d >= ORBIT_MIN_DIST) {
		ux = dx / d;
		uy = dy / d;
	} else if (p->faceOut) {
		ux = hx;
		uy = hy;
	} else {
		ux = -hx;
		uy = -hy;
	}
	float entryX = cx + p->radius * ux;
	float entryY = cy + p->radius * uy;
	float ex = entryX - x0;
	float ey = entryY - y0;
	if (fastSqrtf(ex * ex + ey * ey) > ORBIT_MAX_ENTRY_DIST) {
		return orbitReject(6);
	}

	orbitCenterX = cx;
	orbitCenterY = cy;
	orbitEntryX = entryX;
	orbitEntryY = entryY;
	orbitRadius = p->radius;
	orbitDirection = p->ccw ? -1.0f : 1.0f;
	orbitTargetAngle = (float) p->iterations * 2.0f * (float) M_PI;
	orbitRecenter = p->recenter ? 1 : 0;
	orbitOrigHeading = h0;
	orbitFaceOffset = p->faceOut ? 180.0f : 0.0f;
	// bearing from the entry point to the centre is the bearing of -u; calculateBearing() of a centre->drone vector gives exactly that
	orbitFaceHeading = wrap360(calculateBearing(ux, uy) + orbitFaceOffset);
	orbitNoseHold = orbitFaceHeading;
	orbitHdgTarget = orbitFaceHeading;

	// Speed: the request sets the legs and caps the orbit, which is further limited by lateral acceleration and by what the nose can follow
	orbitLegSpeed = p->speed;
	float latLimited = fastSqrtf(ORBIT_LAT_ACC * p->radius);
	float yawLimited = ORBIT_YAW_FRACTION * convertDegToRadF(HEADING_COMMAND_ROTATION_RATE) * p->radius;
	orbitOrbitSpeed = fminf(p->speed, fminf(latLimited, yawLimited));
	logPrintf("[Orbit] R:%.1f requested:%.2f orbit:%.2f iter:%u face:%s dir:%s recenter:%u\n", p->radius, p->speed, orbitOrbitSpeed, (unsigned) p->iterations, p->faceOut ? "out" : "in", p->ccw ? "ccw" : "cw", (unsigned) orbitRecenter);

	orbitComplete = 0;
	orbitSwept = 0.0f;
	orbitPrevValid = 0;
	orbitBeginEntry();
	return 1;
}

__ATTR_ITCM_TEXT
void handleOrbit(float dt) {
	if (orbitPhase == ORBIT_PHASE_IDLE) {
		return;
	}
	if (!fcStatusData.isFlying || !isNavDataReliable()) {
		cancelOrbit();                        // cannot navigate: the caller sees active = 0 and complete = 0
		return;
	}
	runSequence(dt);
}

uint8_t isOrbitActive(void) {
	return (orbitPhase != ORBIT_PHASE_IDLE) ? 1 : 0;
}

uint8_t isOrbitComplete(void) {
	return orbitComplete;
}

/** Resets the states. A running orbit also has its heading command cancelled and the heading reference latched to the present nose. Returns 1 if it was running,
 *  so the caller can bring the drone to a controlled stop. */
uint8_t cancelOrbit(void) {
	uint8_t wasRunning = (orbitPhase != ORBIT_PHASE_IDLE) ? 1 : 0;
	if (wasRunning) {
		cancelHeadingCommand();
		fcStatusData.headingRef = sensorAttitudeData.heading;   // keep the heading the nose has now: the slewed reference is ahead of it
		logString("[Orbit] cancelled\n");
	}
	orbitPhase = ORBIT_PHASE_IDLE;
	orbitComplete = 0;
	orbitPrevValid = 0;
	orbitStableTime = 0.0f;
	return wasRunning;
}

uint8_t getOrbitPhase(void) {
	return (uint8_t) orbitPhase;
}
