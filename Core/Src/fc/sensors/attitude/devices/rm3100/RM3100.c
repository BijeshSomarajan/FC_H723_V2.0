#include "../AttitudeDevice.h"

#if DEVICE_MAG_SELECTED == DEVICE_RM3100

#include <string.h>
#include "../../../../logger/Logger.h"
#include "../../../../io/spi/SPI.h"
#include "RM3100Registers.h"
#include "../../../../memory/Memory.h"

#define RM3100_MAG_DEVICE FC_SPI6_DEVICE1
#define RM3100_MAG_CYCLE_COUNT 200
// Read calls without the completion of a transfer before it counts as lost and the bus is restarted
#define RM3100_TX_STUCK_CALLS 5
/* Continuous measurement update rate (TMRC register): 0x92 = 600 Hz, 0x93 = 300 Hz, 0x94 = 150 Hz, 0x95 = 75 Hz, 0x96 = 37 Hz (power-on default). Keep it at or above the read rate
 * (DEVICE_MAG_SAMPLE_FREQUENCY), so every read returns a fresh sample. Check the values against the RM3100 datasheet */
#define RM3100_MAG_UPDATE_RATE_TMRC 0x93

uint8_t rm3100SetCycleCount();
uint8_t rm3100SetMode(void);
uint8_t rm3100SetUpdateRate(void);
uint8_t rm3100Read(void);
void rm3100ApplyScaling(void);

// Dual-Flag State Machine Pattern
volatile uint8_t rm3100TxInFlight = 0; // Lockout to prevent overlapping DMA transfers
volatile uint8_t rm3100DataReady = 0; // Signals to the main state loop that data is safe to unpack
static uint8_t rm3100TxStuckCount = 0; // Read calls made while the same transfer was still in flight

uint8_t memsMCheckConnection() {
	uint8_t status = spi6ReadRegister(RM3100_WHO_AM_I_REG, deviceAttitudeData.bufferMagRx, 1, RM3100_MAG_DEVICE);
	if (status) {
		char buf[50];
		sprintf(buf, "[rm3100,WAI] : %X(%X) \n", deviceAttitudeData.bufferMagRx[0], RM3100_WHO_AM_I_REG_VALUE);
		logString(buf);
		status = (deviceAttitudeData.bufferMagRx[0] == RM3100_WHO_AM_I_REG_VALUE);
	}
	return status;
}

void rm3100_reset() {
	// Write to the CMM register with 0x00 to stop all measurements
	deviceAttitudeData.bufferMagTx[0] = 0x00;
	spi6WriteRegister(RM3100_CMM_REG, deviceAttitudeData.bufferMagTx, 1, RM3100_MAG_DEVICE);
}

uint8_t deviceMAGInit() {
	uint8_t status = spi6Init();
	if (status) {
		logString("[rm3100,IO:SPI] > Success\n");
	} else {
		logString("[rm3100,IO:SPI] > Failed\n");
		return 0;
	}

	logString("[rm3100,MAG:CON] > Checking\n");
	status = memsMCheckConnection();
	if (status) {
		logString("[rm3100,MAG:CON] > Success\n");
	} else {
		logString("[rm3100,MAG:CON] > Failed\n");
		return 0;
	}

	rm3100_reset();

	deviceAttitudeData.magSensitivity = 1.0f / ((0.3671f * (float) RM3100_MAG_CYCLE_COUNT) + 1.5f);

	status = rm3100SetCycleCount();
	if (status) {
		logString("[rm3100,MAG: Set CC] > Success\n");
	} else {
		logString("[rm3100,MAG: Set CC] > Failed\n");
		return 0;
	}

	status = rm3100SetUpdateRate();
	if (status) {
		logString("[rm3100,MAG: Set Rate] > Success\n");
	} else {
		logString("[rm3100,MAG: Set Rate] > Failed\n");
		return 0;
	}

	status = rm3100SetMode();
	if (status) {
		logString("[rm3100,MAG: Set Mode] > Success\n");
	} else {
		logString("[rm3100,MAG: Set Mode] > Failed\n");
		return 0;
	}

	return 1;
}

uint8_t rm3100SetUpdateRate() {
	// Must be written before the continuous mode is started (rm3100SetMode)
	deviceAttitudeData.bufferMagTx[0] = RM3100_MAG_UPDATE_RATE_TMRC;
	return spi6WriteRegister(RM3100_TMRC_REG, deviceAttitudeData.bufferMagTx, 1, RM3100_MAG_DEVICE);
}

uint8_t rm3100SetMode() {
	deviceAttitudeData.bufferMagTx[0] = 0x75;
	uint8_t status = spi6WriteRegister(RM3100_CMM_REG, deviceAttitudeData.bufferMagTx, 1, RM3100_MAG_DEVICE);
	return status;
}

void __deviceRM3100Callback(uint8_t *buf, uint16_t len) {
	// Transfer complete! Safely copy data and adjust state visibility.
	memcpy(deviceAttitudeData.bufferMagRx, buf, len);
	rm3100DataReady = 1;   // Data is officially safe for consumer unpack execution
	rm3100TxInFlight = 0;  // Release bus lock for future reads
}

__ATTR_ITCM_TEXT
uint8_t deviceMagLoadData() {
	if (rm3100DataReady) {
		deviceAttitudeData.rawMx = ((signed char) deviceAttitudeData.bufferMagRx[0]) << 16;
		deviceAttitudeData.rawMx |= deviceAttitudeData.bufferMagRx[1] << 8;
		deviceAttitudeData.rawMx |= deviceAttitudeData.bufferMagRx[2];

		deviceAttitudeData.rawMy = ((signed char) deviceAttitudeData.bufferMagRx[3]) << 16;
		deviceAttitudeData.rawMy |= deviceAttitudeData.bufferMagRx[4] << 8;
		deviceAttitudeData.rawMy |= deviceAttitudeData.bufferMagRx[5];

		deviceAttitudeData.rawMz = ((signed char) deviceAttitudeData.bufferMagRx[6]) << 16;
		deviceAttitudeData.rawMz |= deviceAttitudeData.bufferMagRx[7] << 8;
		deviceAttitudeData.rawMz |= deviceAttitudeData.bufferMagRx[8];

		rm3100DataReady = 0; // Consume the data flag and reopen pipeline loop

		return 1;
	}
	return 0;
}

uint8_t rm3100Read() {
	// Guard against active transfer or unconsumed data vectors
	if (rm3100TxInFlight) {
		if (++rm3100TxStuckCount >= RM3100_TX_STUCK_CALLS) {
			spi6AbortTransfer();      // completion never came (DMA error): restart the bus, the next call reads again
			rm3100TxStuckCount = 0;
			rm3100TxInFlight = 0;
		}
		return 0;
	}
	rm3100TxStuckCount = 0;
	if (rm3100DataReady) {
		return 0;
	}

	rm3100TxInFlight = 1; // Engage lock immediately before calling async action

	if (!spi6ReadRegisterAsync(RM3100_MEASUREMENT_REG, 9, RM3100_MAG_DEVICE, __deviceRM3100Callback)) {
		rm3100TxInFlight = 0; // Release lock if driver failed to accept execution
		return 0;
	}
	return 1;
}

__ATTR_ITCM_TEXT
void rm3100ApplyScaling() {
	deviceAttitudeData.mx = deviceAttitudeData.rawMx * deviceAttitudeData.magSensitivity;
	deviceAttitudeData.my = deviceAttitudeData.rawMy * deviceAttitudeData.magSensitivity;
	deviceAttitudeData.mz = deviceAttitudeData.rawMz * deviceAttitudeData.magSensitivity;
}

uint8_t rm3100SetCycleCount() {
	// Default cycle count is 200
	if (RM3100_MAG_CYCLE_COUNT != 200) {
		uint8_t CCMSB = (RM3100_MAG_CYCLE_COUNT & 0xFF00) >> 8; // get the most significant byte
		uint8_t CCLSB = RM3100_MAG_CYCLE_COUNT & 0xFF;			// get the least significant byte

		deviceAttitudeData.bufferMagTx[0] = CCMSB;
		deviceAttitudeData.bufferMagTx[1] = CCLSB;

		deviceAttitudeData.bufferMagTx[2] = CCMSB;
		deviceAttitudeData.bufferMagTx[3] = CCLSB;

		deviceAttitudeData.bufferMagTx[4] = CCMSB;
		deviceAttitudeData.bufferMagTx[5] = CCLSB;

		uint8_t status = spi6WriteRegister(RM3100_CCX1_REG, deviceAttitudeData.bufferMagTx, 6, RM3100_MAG_DEVICE);
		return status;
	} else {
		return 1;
	}
}

uint8_t deviceMagReadOffset() {
	// No Implementation
	return 1;
}

uint8_t deviceMagRead() {
	return rm3100Read();
}

__ATTR_ITCM_TEXT
void deviceMagApplyOrientationForImu(uint16_t orientationAngle) {
	if (orientationAngle >= 180) {
		float temp = deviceAttitudeData.mx;
		deviceAttitudeData.mx = -deviceAttitudeData.my;
		deviceAttitudeData.my = -temp;
	} else {
		float temp = deviceAttitudeData.mx;
		deviceAttitudeData.mx = deviceAttitudeData.my;
		deviceAttitudeData.my = temp;
	}
}

__ATTR_ITCM_TEXT
void deviceMagApplyOffsetCorrection(void) {
	// Hard iron: remove the bias
	float dx = deviceAttitudeData.mx - deviceAttitudeData.biasMx;
	float dy = deviceAttitudeData.my - deviceAttitudeData.biasMy;
	float dz = deviceAttitudeData.mz - deviceAttitudeData.biasMz;
	// Soft iron: m = A * d. An all-zero matrix means "never calibrated", so only the bias is applied.
	const float (*A)[3] = deviceAttitudeData.softIronM;
	if (A[0][0] == 0.0f && A[1][1] == 0.0f && A[2][2] == 0.0f) {
		deviceAttitudeData.mx = dx;
		deviceAttitudeData.my = dy;
		deviceAttitudeData.mz = dz;
		return;
	}
	deviceAttitudeData.mx = A[0][0] * dx + A[0][1] * dy + A[0][2] * dz;
	deviceAttitudeData.my = A[1][0] * dx + A[1][1] * dy + A[1][2] * dz;
	deviceAttitudeData.mz = A[2][0] * dx + A[2][1] * dy + A[2][2] * dz;
}

__ATTR_ITCM_TEXT
void deviceMagApplyDataScaling(void) {
	rm3100ApplyScaling();
}

#endif
