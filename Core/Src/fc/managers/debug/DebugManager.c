#include "DebugManager.h"

#include <stdio.h>
#include <sys/_stdint.h>

#include "../../control/ControlData.h"
#include "../../control/Pid.h"
#include "../../dsp/BiQuadFilter.h"
#include "../../dsp/FFT.h"
#include "../../dsp/LowPassFilter.h"
#include "../../FCConfig.h"
#include "../../imu/IMU.h"
#include "../../logger/Logger.h"
#include "../../sensors/altitude/AltitudeSensor.h"
#include "../../sensors/altitude/devices/AltitudeDevice.h"
#include "../../sensors/altitude/devices/tfmini/TFMini.h"
#include "../../sensors/attitude/AttitudeSensor.h"
#include "../../sensors/battery/BatterySensor.h"
#include "../../sensors/position/GNSS.h"
#include "../../sensors/rc/RCSensor.h"
#include "../../status/FCStatus.h"
#include "../../timers/Scheduler.h"
#include "../altitude/helpers/AltitudeCommandHelper.h"
#include "../config/ConfigHelperCommon.h"
#include "../config/ConfigHelperDesktopApp.h"
#include "../position/common/PositionCommon.h"
#include "../position/estimator/PositionEstimator.h"
#include "../position/estimator/VenturiBiasEstimator.h"

int32_t DEBUG_DATA_BUFFER[16];
extern LOWPASSFILTER thControlRefLPF;
extern uint8_t altControlAccEnabled;
extern POSITION_EKF positionEkf;
extern PID positionXPID, positionYPID, positionXRatePID, positionYRatePID;
void debugTask(void);

uint8_t initDebugManager(void) {
	schedulerAddTask(debugTask, DEBUG_TASK_FREQUENCY, DEBUG_TASK_PRIORITY);
	return 1;
}

char buf[256];
void debugString() {
	sprintf(buf, "%.2f,%.2f,%.2f\n", sensorAttitudeData.heading, batteryData.voltage, sensorAltitudeData.altitudeTerrain);
	logString(buf);
}

void debugGPS() {
	DEBUG_DATA_BUFFER[0] = sensorAttitudeData.heading;
	DEBUG_DATA_BUFFER[1] = fcStatusData.isNavDataReliable * 1000;
	DEBUG_DATA_BUFFER[2] = fcStatusData.isPositionHomeSet * 1000;
	DEBUG_DATA_BUFFER[3] = positionCordinateData.xPosition * 1000;
	DEBUG_DATA_BUFFER[4] = positionCordinateData.yPosition * 1000;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 5, CMD_FC_DATA, 0);
}

void debugRC() {
	DEBUG_DATA_BUFFER[0] = rcData.RC_DELTA_DATA[RC_ORBIT_DIRECTION_CHANNEL_INDEX];
	DEBUG_DATA_BUFFER[1] = rcData.RC_DELTA_DATA[RC_ORBIT_RADIUS_CHANNEL_INDEX];
	DEBUG_DATA_BUFFER[2] =  rcData.RC_DELTA_DATA[RC_ORBIT_FACE_CHANNEL_INDEX];
	DEBUG_DATA_BUFFER[3] = fcStatusData.isOrbitModeActive;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 4, CMD_FC_DATA, 0);
}

void debugModel() {
	DEBUG_DATA_BUFFER[0] = positionCordinateData.xVelocity * 100;
	DEBUG_DATA_BUFFER[1] = positionCordinateData.yVelocity * 100;
	DEBUG_DATA_BUFFER[2] = sensorAttitudeData.heading * 10;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 3, CMD_FC_DATA, 0);
}

void debugPID() {
	DEBUG_DATA_BUFFER[0] = sensorAttitudeData.pitchRate * 10;
	DEBUG_DATA_BUFFER[1] = sensorAttitudeData.pitchCtrlRate * 10;
	DEBUG_DATA_BUFFER[2] = controlData.pitchControl * 10;

	DEBUG_DATA_BUFFER[3] = sensorAttitudeData.rollRate * 10;
	DEBUG_DATA_BUFFER[4] = sensorAttitudeData.rollCtrlRate * 10;
	DEBUG_DATA_BUFFER[5] = controlData.rollControl * 10;

	DEBUG_DATA_BUFFER[6] = sensorAttitudeData.yawRate * 10;
	DEBUG_DATA_BUFFER[7] = sensorAttitudeData.yawCtrlRate * 10;
	DEBUG_DATA_BUFFER[8] = controlData.yawControl * 10;

	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 9, CMD_FC_DATA, 0);
}

void debugNoise() {

	DEBUG_DATA_BUFFER[0] = sensorAttitudeData.gxDS * 10;
	DEBUG_DATA_BUFFER[1] = sensorAttitudeData.gxDSFiltered * 10;
	DEBUG_DATA_BUFFER[2] = sensorAttitudeData.gyDS * 10;
	DEBUG_DATA_BUFFER[3] = sensorAttitudeData.gyDSFiltered * 10;
	DEBUG_DATA_BUFFER[4] = sensorAttitudeData.gzDS * 10;
	DEBUG_DATA_BUFFER[5] = sensorAttitudeData.gzDSFiltered * 10;
	DEBUG_DATA_BUFFER[6] = positionCordinateData.zVelocity * 1000;
	DEBUG_DATA_BUFFER[7] = fcStatusData.currentThrottle;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 8, CMD_FC_DATA, 0);
}

void debugSensors() {
	int32_t data[] = {
		positionCordinateData.zVelocity * 100,
		positionCordinateData.zPosition * 100,
		sensorAltitudeData.altitudeSLFiltered * 100,
		sensorAttitudeData.pitch * 10,
		sensorAttitudeData.pitchRate * 10,
		sensorAttitudeData.roll * 10,
		sensorAttitudeData.rollRate * 10,
		sensorAttitudeData.heading * 10,
	};
	sendConfigDataToDesktopApp(data, sizeof(data) / sizeof(data[0]), CMD_FC_DATA,0);
}

void debugIMUStr() {
	sprintf(buf, "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", sensorAttitudeData.pitch, sensorAttitudeData.pitchRate, controlData.pitchControl, sensorAttitudeData.roll, sensorAttitudeData.rollRate, controlData.rollControl, sensorAttitudeData.heading, sensorAttitudeData.yawRate,
			controlData.yawControl);
	logString(buf);
}

void debugBattery() {
	DEBUG_DATA_BUFFER[0] = fcStatusData.batteryNomVolt * 10;
	DEBUG_DATA_BUFFER[1] = fcStatusData.batteryType * 10;
	DEBUG_DATA_BUFFER[2] = fcStatusData.batteryAlertState * 10;
	DEBUG_DATA_BUFFER[3] = batteryData.voltage * 10;
	DEBUG_DATA_BUFFER[4] = controlData.batteryDepletionGain * 10;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 5, CMD_FC_DATA, 0);
}

extern IMU_DATA imuData;
void debugALt() {
	DEBUG_DATA_BUFFER[0] = fcStatusData.currentThrottle;
	DEBUG_DATA_BUFFER[1] = controlData.altitudeControl;
	DEBUG_DATA_BUFFER[2] = fcStatusData.hoverThrottle;
	DEBUG_DATA_BUFFER[3] = controlData.tiltCompThDelta;
	DEBUG_DATA_BUFFER[4] = sensorAttitudeData.pitch;
	DEBUG_DATA_BUFFER[5] = positionCordinateData.zPosition * 100;
	DEBUG_DATA_BUFFER[6] = positionCordinateData.zVelocity * 100;
	DEBUG_DATA_BUFFER[7] = fcStatusData.altitudeHoldState * 10;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 9, CMD_FC_DATA, 0);
}

void debugGnssData() {
	sprintf(buf, "Fix:%d,hAcc:%.2f,vAcc:%.2f,SN:%d,Rel:%d,Hme:%d\n", gnssData.fixType, gnssData.hAcc, gnssData.vAcc, gnssData.satCount, fcStatusData.isNavDataReliable, fcStatusData.isPositionHomeSet);
	logString(buf);
}

extern FFTContext fftContextGyroX;
extern FFTContext fftContextGyroY;
extern BIQUADFILTER noiseFilterFftNtfGyroX[2];
extern BIQUADFILTER noiseFilterFftNtfGyroY[2];

void debufFFT() {
	sprintf(buf, "[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f]\r\n", fftContextGyroX.topFreqBin[0], noiseFilterFftNtfGyroX[0].center_freq, fftContextGyroX.topFreqBin[1], noiseFilterFftNtfGyroX[1].center_freq, sensorAttitudeData.gxDS, sensorAttitudeData.gxDSFiltered,
			fftContextGyroY.topFreqBin[0], noiseFilterFftNtfGyroY[0].center_freq, fftContextGyroY.topFreqBin[1], noiseFilterFftNtfGyroY[1].center_freq, sensorAttitudeData.gyDS, sensorAttitudeData.gyDSFiltered);
	logString(buf);

}

extern DEVICE_ALTITUDE_DATA deviceAltitudeData;
extern TFMini tfMini;
void debugAltGraph() {
	DEBUG_DATA_BUFFER[0] = sensorAltitudeData.altitudeTerrainFiltered * 100;
	DEBUG_DATA_BUFFER[1] = deviceAltitudeData.altitudeTerrainQlty * 100;
	DEBUG_DATA_BUFFER[2] = tfMini.distance * 100;
	DEBUG_DATA_BUFFER[3] = tfMini.strength;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 4, CMD_FC_DATA, 0);
}

void debugNavStates() {
	DEBUG_DATA_BUFFER[0] = fcStatusData.isCruiseModeActive * 100;
	DEBUG_DATA_BUFFER[1] = fcStatusData.isNavModeActive * 100;
	DEBUG_DATA_BUFFER[2] = fcStatusData.isRTHModeActive * 100;
	DEBUG_DATA_BUFFER[3] = fcStatusData.isMissionModeActive * 100;
	DEBUG_DATA_BUFFER[4] = fcStatusData.isFailSafeModeActive * 100;
	DEBUG_DATA_BUFFER[5] = fcStatusData.isMissionComplete * 100;
	DEBUG_DATA_BUFFER[6] = positionCommandData.targetYVel * 10;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 7, CMD_FC_DATA, 0);
}

extern float expectedGroundSpeed;
void debugTelemetry() {
	DEBUG_DATA_BUFFER[0] = fcStatusData.headingHomeRef * 10;
	DEBUG_DATA_BUFFER[1] = sensorAttitudeData.heading * 10;
	DEBUG_DATA_BUFFER[2] = positionCommandData.targetXVel * 10;
	DEBUG_DATA_BUFFER[3] = positionCommandData.targetYVel * 10;
	DEBUG_DATA_BUFFER[4] = expectedGroundSpeed * 10;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 5, CMD_FC_DATA, 0);
}

void debufFCStatus() {
	sprintf(buf, "%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n", fcStatusData.isFlying, fcStatusData.isLandingModeActive, fcStatusData.isTakeOffModeActive, isAltCommandMode(), positionCordinateData.zPosition, positionCordinateData.zVelocity, controlData.throttleControl, fcStatusData.throttlePercent,
			fcStatusData.altitudeHome, rcData.throttleCentered);
	logString(buf);
}

void debugHeading() {
	//DEBUG_DATA_BUFFER[0] = sensorAttitudeData.heading * 10;
	DEBUG_DATA_BUFFER[0] = positionCordinateData.zPosition * 100;
	DEBUG_DATA_BUFFER[1] = positionCordinateData.zVelocity * 100;
	DEBUG_DATA_BUFFER[2] = positionCordinateData.zAcceleration * 100;
	sendConfigDataToDesktopApp(DEBUG_DATA_BUFFER, 3, CMD_FC_DATA, 0);
}

extern VENTURI_ESTIMATE_DATA venturiEstimateData;
extern PID altPID;
extern PID altRatePID;
void debugAltStr() {
	sprintf(buf, "%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n", rcData.pitchCentered, rcData.rollCentered, sensorAttitudeData.pitch, sensorAttitudeData.roll, sensorAltitudeData.altitudeSLFiltered * 100, venturiEstimateData.venturiBias * 100,
			positionCordinateData.zPosition * 100, positionCordinateData.zVelocity * 100, altPID.pid * 100, altRatePID.pid * 100, controlData.tiltCompThDelta, controlData.altitudeControl, controlData.altitudeDOBControl, controlData.throttleControl);
	logString(buf);
}

#if DEBUG_TIMING_ENABLED == 1
DEBUG_TIMING_DATA debugTimingAttitude;
DEBUG_TIMING_DATA debugTimingRateControl;
static float debugTimingReportDt = 0;

/* Copies and clears the counters. The rate control one is written in an interrupt, so interrupts are held off for the copy */
static void debugTimingTake(DEBUG_TIMING_DATA *attitude, DEBUG_TIMING_DATA *rateControl) {
	const DEBUG_TIMING_DATA empty = { 0 };
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	*attitude = debugTimingAttitude;
	*rateControl = debugTimingRateControl;
	debugTimingAttitude = empty;
	debugTimingRateControl = empty;
	__set_PRIMASK(primask);
}

static void debugTimingReset(void) {
	DEBUG_TIMING_DATA attitude, rateControl;
	debugTimingTake(&attitude, &rateControl);
	debugTimingReportDt = 0;
}

static float debugTimingAverageUs(const DEBUG_TIMING_DATA *timing, float cyclesPerUs) {
	return timing->count > 0 ? ((float) timing->totalCycles / (float) timing->count) / cyclesPerUs : 0.0f;
}

/* One line per report period, times in us. Each line covers only its own period */
void debugTiming(float dt) {
	debugTimingReportDt += dt;
	if (debugTimingReportDt < DEBUG_TIMING_REPORT_PERIOD) {
		return;
	}
	debugTimingReportDt = 0;
	DEBUG_TIMING_DATA attitude, rateControl;
	debugTimingTake(&attitude, &rateControl);
	float cyclesPerUs = (float) SystemCoreClock / 1000000.0f;
	sprintf(buf, "ATT avg:%.2f max:%.2f n:%lu | RATE avg:%.2f max:%.2f n:%lu\n", debugTimingAverageUs(&attitude, cyclesPerUs), (float) attitude.maxCycles / cyclesPerUs, (unsigned long) attitude.count,
			debugTimingAverageUs(&rateControl, cyclesPerUs), (float) rateControl.maxCycles / cyclesPerUs, (unsigned long) rateControl.count);
	logString(buf);
}
#endif

float nowMs = 0;
void debugTask() {
	if (!fcStatusData.isDebugEnabled) {
#if DEBUG_TIMING_ENABLED == 1
		debugTimingReset();   // start clean when the debug output is switched on
#endif
		return;
	}
	float dt = 1.0f / DEBUG_TASK_FREQUENCY;
	(void) dt;
	//nowMs += dt;
	//debugBattery();
	//debugRC();
	//debugModel();
#if DEBUG_TIMING_ENABLED == 1
	debugTiming(dt);   // replaces debugSensors while timing is on: both use the same UART
#else
	debugSensors();
#endif
	//debufFCStatus();
	//debugALt();
	//debugAltStr();
	//debugAltGraph();
	//debugGnssData();
	//debugIMUStr();
	//debufFFT();
	//debugNoise();
	//debugNav();
	//debugNavStates();
	//debugTelemetry();
	//debugHeading();
	//debugAltStr();
}
