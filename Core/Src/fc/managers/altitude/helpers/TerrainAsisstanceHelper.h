#ifndef TERRAIN_ASISSTANCE_HELPER_H
#define TERRAIN_ASISSTANCE_HELPER_H

#include <stdint.h>
#include "../AltitudeCommon.h"

// ---------------------------------------------------------------------------
// Terrain-sensor assistance (OPTIONAL, any range sensor)
// Heights are AGL at the landing gear: altitudeTerrainFiltered - MOUNT_HEIGHT.
// No usable sensor = inert, takeoff stays purely baro based.
//
//   Takeoff: climb under terrain control until AGL reaches the lift-off height
//            (the configured takeoff height).
//   Landing: the terrain sensor only supplies the height above ground (getTerrainAltitude) that
//            shapes the descent speed. The descent itself and the touchdown are not terrain based.
//
// Usage pattern (takeoff): call handleTerrainAssistedTakeoff() once per tick,
// then read the state through the is...()/get...() queries (pure reads).
// ---------------------------------------------------------------------------
#define ALT_COMMAND_TERRAIN_MOUNT_HEIGHT             0.05f  // m, sensor-to-ground distance when sitting on the ground (measure it)

#define ALT_COMMAND_TERRAIN_LOW_ZONE_HEIGHT          0.30f  // m, the sensor's blind zone: the takeoff height is kept above twice this

#define ALT_COMMAND_TERRAIN_TAKEOFF_TOLERANCE        0.1f   // m, takeoff completes within this of the lift-off height

/** Call once at init with the configured takeoff (lift-off) height in metres. */
void initTerrainAssistedHelper(float liftOffHeight);
void resetTerrainLandingStates(void);

/** Sensor exists and its data is reliable. */
uint8_t isTerrainAssistanceEnabled(void);

// --- Landing ---------------------------------------------------------------
/**
 * Height of the landing gear above ground. Returns 0 (and leaves altitude untouched) when the sensor is
 * not usable or the reading is outside its valid range (e.g. blind zone).
 */
uint8_t getTerrainAltitude(float *altitude);

// --- Takeoff ---------------------------------------------------------------
/** Call once per tick while a TAKEOFF alt command runs. */
void handleTerrainAssistedTakeoff(void);
void setTerrainTakeoffHeight(float height); // m, height of the takeoff that starts now (GCS or configured)
uint8_t isTerrainTakeoffActive(void);      // terrain has a usable reading and controls this tick
uint8_t isTerrainAltitudeReached(void);    // AGL within tolerance of the lift-off height
float getTerrainTakeoffRef(void);          // altitudeRef for the climb: z + remaining

#endif /* TERRAIN_ASISSTANCE_HELPER_H */
