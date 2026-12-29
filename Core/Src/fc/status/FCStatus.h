#ifndef FC_STATUS_H_
#define FC_STATUS_H_

#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>

typedef struct _FC_STATUS_DATA FC_STATUS_DATA;
struct _FC_STATUS_DATA {
	//FC Statues
	uint8_t hasInitialized, isTxOn, isRCHealthy, canStart, canArm, canFly, hasCrashed, canStabilize, isStabilized, isFlying, isNavDataReliable, isTerrainAltDataReliable;
	//FC Modes
	uint8_t isNavModeActive, isRTHModeActive, isCruiseModeActive ,isFailSafeModeActive, isMissionModeActive, isTerrainAltModeActive,isHeadlessModeActive;
	//Flag to state if landing landing or Take Off mode is active
	uint8_t isTakeOffModeActive,isLandingModeActive,isAltChangeModeActive,isHeadingChangeModeActive,isOrbitModeActive ;

	//Flight debug status enabled
	uint8_t isDebugEnabled;
	uint8_t isTelemetryEnabled;
	//The position references
	double positionXRef, positionYRef;
	//The mission position and heading references
	double positionXRefMission, positionYRefMission,positionVelMission,headingRefMission;
	//The home position
	double positionLatHome, positionLongHome;
	float positionXHome, positionYHome;
	float positionZHome;

	double positionXRefRc, positionYRefRc;

	uint8_t isPositionHomeSet;
	uint8_t postionHoldState;
	uint8_t altitudeHoldState;

	uint8_t isMissionComplete,isMissionCompleteLatch;

	//Flight reference values
	float headingRef, headingHomeRef, headingDelta;
	float altitudeHome;
	float altitudeRef;

	//Throttle reference values
	float currentThrottle;
	float throttlePercent;
	float throttleControlPercent;
	float liftOffThrottlePercent;
	// Learned hover throttle in throttle units.
	float hoverThrottle;

	//The config mode
	uint8_t isConfigMode;
	float batteryNomVolt;
	uint8_t batteryType; //0-Lipo , 1-lion
	uint8_t batteryAlertState; //None=0 , Low=1, Crit=2

	//Sensor Statuses.
	uint8_t isTerrainSensorExist;
	uint8_t isGNSSSensorAvailable;
	uint8_t modelVersion;
};

extern FC_STATUS_DATA fcStatusData;

#endif
