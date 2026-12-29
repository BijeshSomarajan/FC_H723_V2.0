#ifndef _BAROCOMMON_H_
#define _BAROCOMMON_H_

#include <sys/_stdint.h>
#include "devices/AltitudeDevice.h"

#define SENSOR_ALT_BARO_LPF_FREQUENCY  10.0f
#define SENSOR_ALT_LIDAR_LPF_FREQUENCY  10.0f

#define SENSOR_BARO_READ_FREQUENCY DEVICE_BARO_READ_FREQUENCY
#define SENSOR_BARO_READ_PERIOD (1.0f/SENSOR_BARO_READ_FREQUENCY)

#if TFMINI_IO_TYPE == TFMINI_IO_TYPE_UART
#define SENSOR_LIDAR_READ_FREQUENCY DEVICE_LIDAR_READ_FREQUENCY         // UART: the sensor streams, one frame per period
#else
#define SENSOR_LIDAR_READ_FREQUENCY (DEVICE_LIDAR_READ_FREQUENCY * 2)   // I2C: a reading takes two steps, command and read
#endif
#define SENSOR_LIDAR_READ_PERIOD (1.0f/SENSOR_LIDAR_READ_FREQUENCY)

#define SENSOR_DATA_NONE  0x00
#define SENSOR_DATA_BARO  0x01
#define SENSOR_DATA_TERRAIN 0x02

#define SENSOR_TERRAIN_QUAL_MIN     DEVICE_LIDAR_QUAL_MIN
#define SENSOR_TERRAIN_ALT_MIN      DEVICE_LIDAR_ALT_MIN
#define SENSOR_TERRAIN_ALT_MAX      DEVICE_LIDAR_ALT_MAX
#define SENSOR_LIDAR_MAX_RATE            3.0f    // m/s, vertical speed limit for outlier rejection
#define SENSOR_LIDAR_NOISE_MARGIN        0.10f   // m, allowance for sensor noise between samples
#define SENSOR_LIDAR_MAX_REJECT_STREAK   10       // after this many rejects in a row, accept the new level


typedef struct _SENSOR_ALTITUDE_DATA SENSOR_ALTITUDE_DATA;
struct _SENSOR_ALTITUDE_DATA {
	float altitudeSLGround;
	float altitudeSL;
	float altitudeSLScaled;
	float altitudeSLFiltered;
	float altitudeSLZOffset;

	float altUpdateDt;
	float altProcessDt;

	float altitudeTerrain;
	float altitudeTerrainZOffset;
	float altitudeTerrainQual;
	float altitudeTerrainUpdateDt;
	float altitudeTerrainDataValid;
	float altitudeTerrainFiltered;
	float altitudeSLUpdateDt;

};
extern SENSOR_ALTITUDE_DATA sensorAltitudeData;

uint8_t initAltitudeSensors(void);
uint8_t readAltitudeSensors(float dt);
uint8_t loadAltitudeSensorsData(void);
void resetAltitudeSensors(uint8_t hard);

#endif /* FC_FCDEVICES_INCLUDE_BAROCOMMON_H_ */
