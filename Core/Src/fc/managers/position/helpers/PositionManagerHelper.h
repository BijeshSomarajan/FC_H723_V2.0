#ifndef SRC_FC_MANAGERS_POSITION_HELPERS_POSITIONMANAGERHELPER_H_
#define SRC_FC_MANAGERS_POSITION_HELPERS_POSITIONMANAGERHELPER_H_

#include "../../position/estimator/PositionEstimator.h"

#define POSITION_GNSS_EARTH_RADIUS_METERS 6378137.0
#define POSITION_GNSS_DEG_TO_RAD 0.017453292519943295

// GNSS Quality Gates
#define POSITION_GNSS_MIN_NSAT                  8       // Modern multi-GNSS easily gets 12+ sats out in the open
#define POSITION_GNSS_MIN_HACC                  3.0f    // Meters (Ceiling for acceptable horizontal position scatter)
#define POSITION_GNSS_MIN_VACC                  6.5f    // Meters (Ceiling for acceptable vertical position scatter)
#define POSITION_GNSS_MIN_FIX                   2       // MANDATORY: 3 = 3D Fix
#define POSITION_GNSS_STABILITY_MAX_WINDOW      4.0f    // Seconds (Maximum accumulator depth)
#define POSITION_GNSS_STABILITY_INVALID_GAIN    2.0f    // Decay rate multiplier for bad data
#define POSITION_GNSS_TRUST_THRESHOLD           2.0f    // Cross this boundary to change states

//Terrain quality gates
#define POSITION_TERRAIN_ALT_QUAL_MIN     SENSOR_LIDAR_QUAL_MIN
#define POSITION_TERRAIN_ALT_DIST_MIN     SENSOR_LIDAR_ALT_MIN
#define POSITION_TERRAIN_ALT_DIST_MAX     SENSOR_LIDAR_ALT_MAX

#define POSITION_TERRAIN_ALT_STABILITY_INVALID_GAIN    1.1f    // Decay rate multiplier for bad data
#define POSITION_TERRAIN_ALT_STABILITY_MAX_WINDOW      2.0f    // Seconds (Maximum accumulator depth)
#define POSITION_TERRAIN_ALT_TRUST_THRESHOLD 1.0f


void updateGNSSDataReliability(float dt);
void updateTerrainAltDataReliability(float dt);
void convertGNSSToXYCordinates(double latDeg, double longDeg, double latRef, double longRef, float *xCordinate, float *yCordinate);
void convertEarthToBodyCordinates(float xEarth, float yEarth, float heading, float *xBody, float *yBody);
void convertBodyToEarthCordinates(float xBody, float yBody, float heading, float *xEarth, float *yEarth);
float calculateDistance(double homeLat, double homeLon, double lat, double lon);
float calculateBearing(float xNorth, float yEast);
void alignEarthAccelToNED(float axIn, float ayIn, float azIn, float *axOut, float *ayOut, float *azOut);
void updatePositionReference(void);

uint8_t isNavModeActive();
uint8_t isCruiseModeActive();
uint8_t isRTHModeActive();
uint8_t isMissionModeActive();
uint8_t isFailSafeModeActive();
uint8_t isPositionHomeSet();
uint8_t isNavDataReliable();
uint8_t isOrbitModeActive();

#endif /* SRC_FC_MANAGERS_POSITION_HELPERS_POSITIONMANAGERHELPER_H_ */
