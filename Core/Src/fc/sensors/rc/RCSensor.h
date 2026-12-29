#ifndef FC_FCSENSORS_INCLUDE_RCSENSOR_H_
#define FC_FCSENSORS_INCLUDE_RCSENSOR_H_

#include <stdio.h>
#include <inttypes.h>

#define RC_CHANNEL_COUNT 16
#define RC_CHANNEL_MAX_INDEX (RC_CHANNEL_COUNT-1)
#define RC_CHANNEL_DEAD_BAND 3

#define RC_RX_TYPE_FSIA 1
#define RC_RX_TYPE_CRSF 2
#define RC_RX_TYPE RC_RX_TYPE_CRSF

#if RC_RX_TYPE== RC_RX_TYPE_FSIA

#define RC_YAW_CHANNEL_INDEX         0 // Channel 1
#define RC_TH_CHANNEL_INDEX          1 // Channel 2
#define RC_PITCH_CHANNEL_INDEX       2 // Channel 3
#define RC_ROLL_CHANNEL_INDEX        3 // Channel 4
                                  // 4 //Channel 5 //Reserved
#define RC_RTH_CHANNEL_INDEX     5 //Channel 6  //swd  //Mission
#define RC_START_CHANNEL_INDEX       6 //Channel 7  //swa  //ARM
#define RC_NAV_CHANNEL_INDEX         7 //Channel 8  //swb  //Hold/RTH
#define RC_ALT_MODE_CHANNEL_INDEX    8 //Channel 9  //swc  //Terrain/ASL
#define RC_TOFF_AND_LAND_CHANNEL_INDEX        9 //Channel 10 //key1 //Land
#define RC_TOFF_AND_LAND_MODE_CHANNEL_INDEX       10 //Channel 11 //Vario

#else
#define RC_ROLL_CHANNEL_INDEX            0 // Channel 1 // Rudder
#define RC_PITCH_CHANNEL_INDEX       	 1 // Channel 2 // Ele
#define RC_TH_CHANNEL_INDEX            	 2 // Channel 3 // Throttle
#define RC_YAW_CHANNEL_INDEX          	 3 // Channel 4 // Aileron

#define RC_ALT_MODE_CHANNEL_INDEX     	 4 //Channel 5  //SA //Baro/Terrain
#define RC_NAV_CHANNEL_INDEX          	 5 //Channel 6  //SB    //Stab/Nav/Cruise
#define RC_START_CHANNEL_INDEX        	 6 //Channel 7  //SC    //Off/Start/Headless
#define RC_RTH_CHANNEL_INDEX         	 7 //Channel 8  //SD Off/RTH
#define RC_TOFF_AND_LAND_CHANNEL_INDEX   8 //Channel 9  //SE Press button ( 2Sec Land , 5 Sec Take Off )

#define RC_ORBIT_RADIUS_CHANNEL_INDEX     9 //Channel 10 //S1 Vario
#define RC_ORBIT_DIRECTION_CHANNEL_INDEX  10 //Channel 11 //Trim roll
#define RC_ORBIT_FACE_CHANNEL_INDEX       11 //Channel 12 //Trim pitch

#endif

#define RC_CHANNEL_MIN_VALUE 1000
#define RC_CHANNEL_MAX_VALUE 2000
#define RC_CHANNEL_MID_VALUE 1500
#define RC_CHANNEL_DELTA_VALUE (RC_CHANNEL_MAX_VALUE-RC_CHANNEL_MIN_VALUE)

typedef struct _RC_DATA RC_DATA;
struct _RC_DATA {
	//RC stick middle values
	int16_t RC_MID_DATA[RC_CHANNEL_COUNT];
	//RC Delta values
	int16_t RC_DELTA_DATA[RC_CHANNEL_COUNT];
	//RC effective values
	int16_t RC_EFFECTIVE_DATA[RC_CHANNEL_COUNT];
	//Flags to state the stick positions
	uint8_t pitchCentered, rollCentered, yawCentered, throttleCentered;
	uint8_t cpu;
	float updateDt;
	float failSafeCheckDt;
};

typedef struct _RC_WP_DATA RC_WP_DATA;
struct _RC_WP_DATA {
	uint16_t waypointIndex;
	int32_t latitude;      // 1e-7 degrees
	int32_t longitude;     // 1e-7 degrees
};

extern RC_DATA rcData;

uint8_t initRCSensor(void);
uint8_t startRCSensor(void);
void resetRCSensor(void);
uint8_t isRCTXxActive(void);
uint8_t readRCSensor(void);
uint16_t getRCFrameRate(void);
uint16_t getRCValue(uint8_t channel);
void setRCValue(uint8_t channel, uint16_t value);
void calibrateRCSensor(void);



#endif
