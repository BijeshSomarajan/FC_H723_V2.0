#include "OrbitMissionOpHelper.h"

#include <math.h>
#include <sys/_stdint.h>

#include "../../logger/Logger.h"
#include "../../status/FCStatus.h"
#include "../position/helpers/PositionManagerHelper.h"
#include "../position/PositionManager.h"

uint8_t decodeOrbitValue(float value, ORBIT_PARAMS *p) {
	if (!(value >= 0.0f) || value > 16777215.0f) {   // also rejects NaN
		logPrintf("[Orbit] bad value:%.1f\n", value);
		return 0;
	}
	uint32_t packed = (uint32_t) (value + 0.5f);
	if (packed & ORBIT_VALUE_RESERVED_MASK) {
		logPrintf("[Orbit] reserved bit set, value:%lu\n", (unsigned long) packed);
		return 0;
	}
	uint32_t iterations = (packed >> ORBIT_VALUE_ITER_SHIFT) & ORBIT_VALUE_ITER_MASK;
	p->radius = (float) (packed & ORBIT_VALUE_RADIUS_MASK) / 10.0f;
	p->iterations = (uint8_t) ((iterations == 0) ? 1 : iterations);
	p->ccw = (packed & ORBIT_VALUE_DIR_BIT) ? 1 : 0;
	p->speed = (float) ((packed >> ORBIT_VALUE_SPEED_SHIFT) & ORBIT_VALUE_SPEED_MASK) / 10.0f;
	p->faceOut = (packed & ORBIT_VALUE_FACE_BIT) ? 1 : 0;
	return 1;
}

uint8_t startOrbitOperation(float value, double wpLat, double wpLon, float wpSpeed) {
	ORBIT_PARAMS p;
	if (!decodeOrbitValue(value, &p)) {
		return 0;
	}
	if (!isfinite(wpLat) || !isfinite(wpLon)) {
		return 0;
	}
	float cx, cy;
	convertGNSSToXYCordinates(wpLat, wpLon, fcStatusData.positionLatHome, fcStatusData.positionLongHome, &cx, &cy);
	if (!(p.speed > 0.0f)) {
		p.speed = fabsf(wpSpeed);                  // not given: the waypoint's own speed
	}
	p.hasCenter = 1;
	p.centerX = cx;
	p.centerY = cy;
	p.recenter = 1;                                // the mission continues from the waypoint
	return startOrbit(&p);                         // rejected (including one already running): the operation is skipped
}

uint8_t isOrbitOperationComplete(float dt) {
	handleOrbit(dt);
	if (isOrbitActive()) {
		return 0;
	}
	if (!isOrbitComplete()) {
		fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;   // cancelled by the helper itself (navigation lost, entry timeout): controlled stop, as the radio orbit does
	}
	return 1;                                      // finished or cancelled: the mission carries on
}

void cancelOrbitOperation(void) {
	if (cancelOrbit()) {
		fcStatusData.postionHoldState = POS_HOLD_STATE_IDLE;   // controlled stop: the manager brakes, settles and re-locks
	}
}
