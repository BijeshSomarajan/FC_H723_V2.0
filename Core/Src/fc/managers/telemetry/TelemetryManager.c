#include "TelemetryManager.h"

#include <stdio.h>
#include <string.h>
#include <sys/_stdint.h>

#include "../../FCConfig.h"
#include "../../io/uart/UART.h"
#include "../../logger/Logger.h"
#include "../../sensors/attitude/AttitudeSensor.h"
#include "../../sensors/battery/BatterySensor.h"
#include "../../sensors/groundStation/GroundStation.h"
#include "../../sensors/position/GNSS.h"
#include "../../sensors/rc/RCTelemetry.h"
#include "../../status/FCStatus.h"
#include "../../timers/Scheduler.h"
#include "../../util/MathUtil.h"
#include "../altitude/helpers/AltitudeCommandHelper.h"
#include "../attitude/helpers/HeadingCommandHelper.h"
#include "../mission/MissionManager.h"
#include "../position/common/PositionCommon.h"
#include "../position/estimator/PositionEstimatorHelper.h"
#include "../position/helpers/PositionManagerHelper.h"

/* ============================================================================
 * BRHS Telemetry Mapping
 * ============================================================================
 *
 * Standard CRSF Fields have been repurposed to maximize useful flight data
 * while remaining compatible with EdgeTX telemetry and Lua scripts.
 *
 * ----------------------- Battery Frame -----------------------
 * Voltage          -> Battery Voltage (V)
 * Current          -> Nominal Voltage (A) //Repurposed
 * Capacity         -> Consumed Capacity (mAh)  //Repurposed
 * Remaining        -> Battery Alert (%)   //Repurposed
 *
 * ------------------------- GPS Frame -------------------------
 * Latitude         -> GNSS Latitude (deg)
 * Longitude        -> GNSS Longitude (deg)
 * Ground Speed     -> Ground Speed (m)
 * Heading          -> GNSS Heading Reference (deg) // Repurposed
 * Altitude         -> Distance // Repurposed
 * Satellites[6:0]  -> Satellite Count
 * Satellites[7]    -> Navigation Reliability Flag
 *
 * ---------------------- Attitude Frame -----------------------
 * Pitch            -> Aircraft Pitch (rad)
 * Roll             -> Aircraft Roll (rad)
 * Yaw              -> Aircraft Heading (rad)
 *
 * -------------------- Barometer Frame ------------------------
 * Altitude         -> EKF Relative Altitude (m)
 * Vertical Speed   -> Vertical Speed
 *
 * -------------------- Flight Mode Frame ----------------------
 * Flight Mode      -> Flight Mode String
 */

char fcStatusBuf[20];
char osdBuf[100];
uint8_t satCountAndReliability = 0;
float homeDistance = 0;
float groundSpeed = 0;
float expectedGroundSpeed = 0;

TelemetryStep currentTelemetryStep = TELEMETRY_STEP_ALTITUDE;

// Mission progress, derived here from state MissionManager already exposes
uint8_t tmWpDone = 0;            // waypoints reached since START
uint8_t tmOpSeq = 0;             // 0-9, steps when an announceable op finishes
char tmOpChar = '0';          // T/L/A/W: last finished op
uint8_t tmWpTotal = 0;
uint8_t tmLastWpIdx = 0;
uint8_t tmLastOpsDone = 0;
uint8_t tmMissionWasActive = 0;
uint8_t tmRthContext = 0;
uint8_t tmCompleteKind = 0;      // 0 none, 1 mission complete, 2 RTH complete
uint8_t tmCourseLockAlertWp = 0xFF;   // waypoint index already alerted

char tmOpTypeChar(uint8_t op) {
	char opChar = 'U';
	switch (op) {
	case MISSION_OPERATION_TAKEOFF:
		opChar = 'T';
		break;
	case MISSION_OPERATION_LAND:
		opChar = 'L';
		break;
	case MISSION_OPERATION_SET_ALT:
		opChar = 'A';
		break;
	case MISSION_OPERATION_WAIT:
		opChar = 'W';
		break;
	case MISSION_OPERATION_SET_HEADING:
		opChar = 'H';
		break;
	case MISSION_OPERATION_SET_HOME_HEADING:
		opChar = 'H';
		break;
	case MISSION_OPERATION_ROTATE:
		opChar = 'R';
		break;
	case MISSION_OPERATION_RTH:
		opChar = 'Z';
		break;
	case MISSION_OPERATION_ORBIT:
		opChar = 'P';
		break;
	case MISSION_OPERATION_CUSTOM:
		opChar = 'X';
		break;

	default:
		opChar = 'U';
		break;
	}
	return opChar;
}

void tmAnnounceOps(MissionWPData *wp, uint8_t from, uint8_t to) {
	char c = 0;
	for (uint8_t i = from; i < to && i < NAV_MAX_OPERATIONS; i++) {
		char t = tmOpTypeChar(wp->operations[i].operation);
		if (t == 'T' || t == 'L' || t == 'A' || t == 'W' || t == 'H' || t == 'R' || t == 'X' || t == 'Z' || t == 'P') {   // announceable types only
			c = t;
		}
	}
	if (c) {
		tmOpChar = c;
		tmOpSeq = (tmOpSeq + 1) % 10;
	}
}

void updateMissionProgress(void) {
	uint8_t rthContext = (isRTHModeActive() || isFailSafeModeActive()) ? 1 : 0;
	uint8_t missionActive = fcStatusData.isMissionModeActive ? 1 : 0;

	// New mission: count from zero
	if (missionActive && !tmMissionWasActive) {
		tmWpDone = 0;
		tmOpSeq = 0;
		tmOpChar = '0';
		tmLastWpIdx = 0;
		tmLastOpsDone = 0;
		tmCompleteKind = 0;
		tmCourseLockAlertWp = 0xFF;
	}

	// Completion event: MissionManager sets the latch, it is consumed here
	if (fcStatusData.isMissionCompleteLatch) {
		fcStatusData.isMissionCompleteLatch = 0;
		if (rthContext || tmRthContext) {
			tmCompleteKind = 2;
		} else if (tmMissionWasActive) {
			tmCompleteKind = 1;
			// the final waypoint's last ops finish in one cycle and are never sampled
			MissionData *m = currentMissionData;
			if (m != NULL && tmLastWpIdx < NAV_MAX_WAYPOINTS && m->waypointCount <= NAV_MAX_WAYPOINTS) {
				MissionWPData *last = &m->waypoints[tmLastWpIdx];
				uint8_t lastCount = (last->operationCount > NAV_MAX_OPERATIONS) ? NAV_MAX_OPERATIONS : last->operationCount;
				tmAnnounceOps(last, tmLastOpsDone, lastCount);
				tmLastOpsDone = lastCount;
			}
			tmWpDone = tmWpTotal;
		}
	}

	// Progress while a mission is running
	if (missionActive) {
		MissionData *m = currentMissionData;      // read once, then bounds-check
		MissionWPData *wp = currentMissionWPData;
		if (m != NULL && wp != NULL && m->waypointCount <= NAV_MAX_WAYPOINTS) {
			uint8_t wpIdx = m->currentWaypointIndex;
			tmWpTotal = m->waypointCount;
			if (wpIdx > tmLastWpIdx && wpIdx < NAV_MAX_WAYPOINTS) {
				// advanced: whatever the old waypoint had left must have finished
				MissionWPData *old = &m->waypoints[tmLastWpIdx];
				uint8_t oldCount = (old->operationCount > NAV_MAX_OPERATIONS) ? NAV_MAX_OPERATIONS : old->operationCount;
				tmAnnounceOps(old, tmLastOpsDone, oldCount);
				tmWpDone = wpIdx;
				tmLastWpIdx = wpIdx;
				tmLastOpsDone = 0;
			} else if (wpIdx < tmLastWpIdx) {      // reset underneath us: resync
				tmLastWpIdx = wpIdx;
				tmLastOpsDone = 0;
			}

			// Reached = navigation finished (WP is in its operations, or already complete),
			// not "all operations done": operations have their own alerts
			if ((wp->status == MISSION_STATUS_WIP_OP || wp->status == MISSION_STATUS_COMPLETE) && tmWpDone < (uint8_t) (wpIdx + 1)) {
				tmWpDone = wpIdx + 1;
			}

			uint8_t opCount = (wp->operationCount > NAV_MAX_OPERATIONS) ? NAV_MAX_OPERATIONS : wp->operationCount;
			uint8_t opsDone = 0;
			if (wp->status == MISSION_STATUS_WIP_OP) {
				opsDone = wp->currentOperationIndex;
			} else if (wp->status == MISSION_STATUS_COMPLETE) {
				opsDone = opCount;
			}
			if (opsDone > opCount) {
				opsDone = opCount;
			}
			if (opsDone > tmLastOpsDone) {
				tmAnnounceOps(wp, tmLastOpsDone, opsDone);
				tmLastOpsDone = opsDone;
			}

			// Course lock settled: one alert per waypoint, after the progress so it is not overwritten
			if (wp->status == MISSION_STATUS_WIP_NAV && wp->courseLock != 0 && isHeadingCommandComplete() && tmCourseLockAlertWp != wpIdx) {
				tmCourseLockAlertWp = wpIdx;
				tmOpChar = 'C';
				tmOpSeq = (tmOpSeq + 1) % 10;      // one event per leg
			}
		}
	}

	// How long the "complete" display lives
	if (tmCompleteKind == 1 && ((!isNavModeActive() && !rthContext) || (rthContext && !tmRthContext))) {
		tmCompleteKind = 0;
	}
	if (tmCompleteKind == 2 && !rthContext && !tmRthContext) {
		tmCompleteKind = 0;
	}
	tmRthContext = rthContext;
	tmMissionWasActive = missionActive;
}

void prepareFCStatus() {
	// [0] start state
	if (fcStatusData.hasCrashed) {
		fcStatusBuf[0] = 'C';
	} else if (fcStatusData.canFly) {
		fcStatusBuf[0] = 'F';
	} else if (fcStatusData.canStabilize) {
		fcStatusBuf[0] = 'S';
	} else if (!fcStatusData.canStart) {
		fcStatusBuf[0] = 'O';
	} else {
		fcStatusBuf[0] = 'I';
	}

	// [1] nav mode
	if (isFailSafeModeActive()) {
		fcStatusBuf[1] = (tmCompleteKind == 2) ? 'C' : 'F';
	} else if (isRTHModeActive()) {
		fcStatusBuf[1] = (tmCompleteKind == 2) ? 'C' : 'R';
	} else if (isCruiseModeActive()) {
		fcStatusBuf[1] = 'V';
	} else if (isNavModeActive()) {
		fcStatusBuf[1] = 'N';
	} else {
		fcStatusBuf[1] = 'S';
	}

	// [2] terrain / baro
	fcStatusBuf[2] = (fcStatusData.isTerrainAltModeActive && fcStatusData.isTerrainSensorExist) ? 'T' : 'B';

	// [3] landing / flying
	if (isAltCommandComplete()) {
		fcStatusBuf[3] = 'C';
	} else if (fcStatusData.isLandingModeActive && isAltCommandMode()) {
		fcStatusBuf[3] = 'L';
	} else if (fcStatusData.isTakeOffModeActive && isAltCommandMode()) {
		fcStatusBuf[3] = 'T';
	} else if (isOrbitModeActive()) {
		fcStatusBuf[3] = 'P';
	} else {
		fcStatusBuf[3] = 'F';
	}

	// [4] mission
	fcStatusBuf[4] = 'N';
	if (isNavModeActive() && !isRTHModeActive()) {
		if (tmCompleteKind == 1) {
			fcStatusBuf[4] = 'C';
		} else if (isMissionModeActive()) {
			fcStatusBuf[4] = 'M';
		}
	}

	// [5..8] mission progress
	uint8_t wp = (tmWpDone > 99) ? 99 : tmWpDone;
	fcStatusBuf[5] = '0' + (wp / 10);
	fcStatusBuf[6] = '0' + (wp % 10);
	fcStatusBuf[7] = '0' + (tmOpSeq % 10);
	fcStatusBuf[8] = tmOpChar;

	if (fcStatusData.isHeadlessModeActive) {
		fcStatusBuf[9] = 'L';
	} else {
		fcStatusBuf[9] = 'H';
	}

	//[10..12] spare, new fields go here and the NUL moves out
	fcStatusBuf[10] = '\0';
}

void prepareGNSSData(void) {
	satCountAndReliability = (gnssData.satCount & 0x3F) | ((uint8_t) (fcStatusData.isNavDataReliable && fcStatusData.isPositionHomeSet) << 6);
	if (isPositionHomeSet()) {
		float north = positionCordinateData.xPositionRaw;
		float east = positionCordinateData.yPositionRaw;
		homeDistance = fastSqrtf(north * north + east * east);
		groundSpeed = getGroundSpeed();
	} else {
		homeDistance = 0.0f;
		groundSpeed = 0.0f;
	}

}

void sendOSDData() {
//rxBat,rxBatMax,alt,homeDistance,heading,headingRef,verticalSpeed,groundSpeed,satField,fm,pitch,roll,throttle,batteryAlertState
	sprintf(osdBuf, "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%s,%.1f,%.1f,%lu,%d\n", batteryData.voltage, fcStatusData.batteryNomVolt, positionCordinateData.zPosition, homeDistance, sensorAttitudeData.heading, fcStatusData.headingHomeRef, expectedGroundSpeed, groundSpeed, satCountAndReliability,
			fcStatusBuf, sensorAttitudeData.pitch, sensorAttitudeData.roll, (uint32_t) fcStatusData.currentThrottle, fcStatusData.batteryAlertState);
	uart5WriteDMA((uint8_t*) osdBuf, strlen(osdBuf));
}

/**
 * @brief Main task executed by scheduler.
 * Sends exactly ONE type of telemetry per execution tick.
 */
void telemetryUpdateTask() {
	if (!fcStatusData.isConfigMode) {
		updateMissionProgress();
		switch (currentTelemetryStep) {
		case TELEMETRY_STEP_ALTITUDE:
			if (isCruiseModeActive()) {
				expectedGroundSpeed = fastSqrtf(positionCommandData.targetXVel * positionCommandData.targetXVel + positionCommandData.targetYVel * positionCommandData.targetYVel);
			} else {
				expectedGroundSpeed = 0.0f;
			}
			sendAltitudeTelemetry(positionCordinateData.zPosition, expectedGroundSpeed);
			break;
		case TELEMETRY_STEP_ATTITUDE:
			sendAttitudeTelemetry(sensorAttitudeData.pitch, sensorAttitudeData.roll, sensorAttitudeData.heading);
			break;
		case TELEMETRY_STEP_BATTERY:
			sendBatteryTelemetry(batteryData.voltage, fcStatusData.batteryNomVolt, (uint32_t) fcStatusData.currentThrottle, fcStatusData.batteryAlertState);
			break;
		case TELEMETRY_STEP_GNSS:
			sendGNSSTelemetry(gnssData.latitude, gnssData.longitude, groundSpeed, fcStatusData.headingHomeRef, homeDistance, satCountAndReliability);
			break;
		case TELEMETRY_STEP_FC_STATUS:
			prepareGNSSData();
			prepareFCStatus();
			sendFlightModeTelemetry(fcStatusBuf, (uint8_t) strlen(fcStatusBuf));
			break;
		default:
			currentTelemetryStep = TELEMETRY_STEP_ALTITUDE;
			return;
		}
		// Advance to next frame step, wrapping around smoothly
		currentTelemetryStep++;
		if (currentTelemetryStep >= TELEMETRY_STEP_COUNT) {
			currentTelemetryStep = TELEMETRY_STEP_ALTITUDE;
#if OSD_ENABLED == 1
				sendOSDData();
		#endif
		}
	}
}

uint8_t initTelemetryManager() {
#if OSD_ENABLED == 1
	if (uart5Init()) {
		logString("[Telemetry Manager] >> OSD UART Init >> Success\n");
	}
#endif
	schedulerAddTask(telemetryUpdateTask, TELEMETRY_TASK_FREQUENCY, TELEMETRY_TASK_PRIORITY);
#if RC_RX_TYPE== RC_RX_TYPE_CRSF
	fcStatusData.isTelemetryEnabled = 1;
#else
	fcStatusData.isTelemetryEnabled = 0;
#endif

	logString("[Telemetry Manager] >> Init >> Success\n");
	return 1;
}
