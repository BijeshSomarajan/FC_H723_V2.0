#ifndef SRC_FC_SENSORS_ALTITUDE_DEVICES_ALTITUDEDEVICE_H_
#define SRC_FC_SENSORS_ALTITUDE_DEVICES_ALTITUDEDEVICE_H_
#include <sys/_stdint.h>
#include "tfmini/TFMini.h"

typedef struct _DEVICE_ALTITUDE_DATA DEVICE_ALTITUDE_DATA;
struct _DEVICE_ALTITUDE_DATA {
	uint8_t buffer[32];
	uint32_t rawPressure;
	int32_t rawTemperature;
	float pressure;
	float temperature;

	float altitudeSL;
	float altitudeSLGround;

	float altitudeTerrain;
	float altitudeTerrainQlty;

};
extern DEVICE_ALTITUDE_DATA deviceAltitudeData;

#define BARO_SENSOR_BMP581 1
#define BARO_SENSOR_BMP390 2
#define BARO_SENSOR_BMP388 3
#define BARO_SENSOR_SELECTED BARO_SENSOR_BMP581

#define DEVICE_BARO_READ_FREQUENCY 100   // nominal sensor data rate (BMP388 ODR), used as the filter dt
#define DEVICE_BARO_POLL_FREQUENCY 400   // poll limit: above the 200 Hz call rate, so every call polls (no jitter skips); a sample is taken only when the chip flags it new
#define DEVICE_LIDAR_READ_FREQUENCY 100

#define DEVICE_LIDAR_QUAL_MIN    TFMINI_MIN_QUAL
#define DEVICE_LIDAR_ALT_MIN     TFMINI_MIN_VALID_DISTANCE
#define DEVICE_LIDAR_ALT_MAX     TFMINI_MAX_VALID_DISTANCE

uint8_t deviceBaroInit(void);
uint8_t deviceBaroRead(void);
uint8_t deviceBaroLoadData(void);
uint8_t deviceBaroReset(uint8_t hard);

uint8_t deviceLidarInit(void);
uint8_t deviceLidarRead(void);
uint8_t deviceLidarLoadData(void);
uint8_t deviceLidarReset(uint8_t hard);

#endif
