#include "TerrainAsisstanceHelper.h"

#include <math.h>
#include <sys/_stdint.h>

#include "../../../calibration/Calibration.h"
#include "../../../FCConfig.h"
#include "../../../logger/Logger.h"
#include "../../../memory/Memory.h"
#include "../../../sensors/altitude/AltitudeSensor.h"
#include "../../../status/FCStatus.h"
#include "../../../util/MathUtil.h"
#include "../../position/common/PositionCommon.h"

typedef enum {
	TL_IDLE = 0, TL_ACTIVE, TL_ABANDONED
} TerrainAssistState;

static TerrainAssistState tlState = TL_IDLE;
static float tlConfiguredHeight = 2.0f;  // m, configured takeoff height
static float tlLiftOffHeight = 2.0f;     // m, height of the current takeoff
static uint8_t tlTakeoffValid = 0;       // terrain reading usable this tick (takeoff)
static float tlTakeoffAlt = 0.0f;        // height at the gear this tick (takeoff)
static float tlMountHeight = ALT_COMMAND_TERRAIN_MOUNT_HEIGHT;        // height at the gear this tick (takeoff)

void initTerrainAssistedHelper(float liftOffHeight) {
	// must stay clear of the sensor's blind zone
	tlConfiguredHeight = fmaxf(liftOffHeight, ALT_COMMAND_TERRAIN_LOW_ZONE_HEIGHT * 2.0f);
	tlLiftOffHeight = tlConfiguredHeight;
	tlMountHeight = get100XScaledCalibrationValue(CALIB_PROP_DRONE_MOUNT_HEIGHT_ADDR);
	tlMountHeight = constrainToRangeF(tlMountHeight, ALT_COMMAND_TERRAIN_MOUNT_HEIGHT, tlMountHeight);
	logPrintf("[TerrainAssistedHelper]: tlLiftOffHeight:%.2f, tlMountHeight:%.2f\n", tlLiftOffHeight, tlMountHeight);
	resetTerrainLandingStates();
}

void setTerrainTakeoffHeight(float height) {
	tlLiftOffHeight = fmaxf(height, ALT_COMMAND_TERRAIN_LOW_ZONE_HEIGHT * 2.0f);
}

void resetTerrainLandingStates(void) {
	tlState = TL_IDLE;
	tlTakeoffValid = 0;
	tlTakeoffAlt = 0.0f;
}

uint8_t isTerrainAssistanceEnabled(void) {
	return (fcStatusData.isTerrainSensorExist == 1) && fcStatusData.isTerrainAltDataReliable;
}

/**
 * Height of the landing gear above ground. Returns 0 when assistance is not
 * enabled or the reading is outside the sensor's valid range (e.g. blind zone).
 */
uint8_t getTerrainAltitude(float *altitude) {
	if (!isTerrainAssistanceEnabled()) {
		return 0;
	}
	float h = sensorAltitudeData.altitudeTerrainFiltered;
	if (h < SENSOR_TERRAIN_ALT_MIN || h > SENSOR_TERRAIN_ALT_MAX) {
		return 0;
	}
	*altitude = fmaxf(h - tlMountHeight, 0.0f);
	return 1;
}

// ---------------------------------------------------------------------------
// Takeoff
// ---------------------------------------------------------------------------
__ATTR_ITCM_TEXT
void handleTerrainAssistedTakeoff(void) {
	float alt = 0.0f;
	tlTakeoffValid = 0;
	if (!isTerrainAssistanceEnabled() || tlState == TL_ABANDONED) {
		return;   // no usable terrain sensor, or terrain rejected for this takeoff: baro
	}
	if (!getTerrainAltitude(&alt)) {
		return;   // blind zone on the ground or dropout: baro this tick
	}
	if (tlState == TL_IDLE) {
		// a high GCS takeoff must not loosen this check, so it never uses more than the configured height
		if (alt > fminf(tlLiftOffHeight, tlConfiguredHeight) * 0.5f) {
			tlState = TL_ABANDONED;   // not launched from the ground (hand launch, platform): baro for this takeoff
			return;
		}
		tlState = TL_ACTIVE;
	}
	tlTakeoffAlt = alt;
	tlTakeoffValid = 1;
}

uint8_t isTerrainTakeoffActive(void) {
	return tlTakeoffValid;
}

uint8_t isTerrainAltitudeReached(void) {
	return tlTakeoffValid && (fabsf(tlLiftOffHeight - tlTakeoffAlt) <= ALT_COMMAND_TERRAIN_TAKEOFF_TOLERANCE);
}

float getTerrainTakeoffRef(void) {
	return positionCordinateData.zPosition + (tlLiftOffHeight - tlTakeoffAlt);
}
