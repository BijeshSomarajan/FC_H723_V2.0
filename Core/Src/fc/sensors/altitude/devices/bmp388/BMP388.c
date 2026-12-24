#include <stdint.h>

#include "../AltitudeDevice.h"

#if BARO_SENSOR_SELECTED == BARO_SENSOR_BMP388

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "stm32h7xx_ll_utils.h"
#include "../../../../io/spi/SPI.h"
#include "../../../../logger/Logger.h"
#include "../../../../timers/DelayTimer.h"
#include "../../../../util/CommonUtil.h"
#include "../../../../util/MathUtil.h"

#include "BMP388.h"
#include "BMP388Registers.h"

#define BMP388_DEVICE FC_SPI4_DEVICE1
#define CALIB_SAMPLES 100

/* In SPI mode the BMP388 clocks out one dummy byte before the register data */
#define BMP388_SPI_DUMMY_BYTES 1
#define BMP388_DATA_LEN        6
/* Each read takes STATUS (0x03) together with the data (0x04..0x09) in one burst,
 * so the data-ready bits and the data come from the same transaction */
#define BMP388_READ_LEN        (1 + BMP388_DATA_LEN)
#define BMP388_MAX_READ_LEN    BMP388_CALIB_DATA_LEN
// Read calls without the completion of a transfer before it counts as lost and the bus is restarted
#define BMP388_TX_STUCK_CALLS  5

/* ------------------------------------------------------------------ */
/* Local State                                                        */
/* ------------------------------------------------------------------ */
// Dual-Flag State Machine Pattern
static volatile uint8_t bmp388TxInFlight = 0; // Lockout to prevent overlapping SPI DMA requests
static volatile uint8_t bmp388DataReady = 0; // Signals when buffer contains new, completely copied data
static uint8_t bmp388TxStuckCount = 0; // Read calls made while the same transfer was still in flight

static float bmp388GroundPressure = 0.0f;
static uint8_t bmp388IsCalibrated = 0;

static float bmp388CalibPSum = 0.0f;
static int bmp388CalibCount = 0;

/* Factory trimming coefficients, converted to floating point */
static struct {
	float t1, t2, t3;
	float p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11;
} bmp388Trim;

/* ------------------------------------------------------------------ */
/* Forward Declarations                                               */
/* ------------------------------------------------------------------ */
static uint8_t bmp388Configure(void);
static uint8_t bmp388ReadTrim(void);
static void bmp388CalculateAltitude(void);
static uint8_t bmp388ProcessSample(void);

/* ------------------------------------------------------------------ */
/* Register Access                                                    */
/* ------------------------------------------------------------------ */
static uint8_t bmp388ReadRegisters(uint8_t reg, uint8_t *out, uint8_t len) {
	uint8_t tmp[BMP388_MAX_READ_LEN + BMP388_SPI_DUMMY_BYTES];
	if (len > BMP388_MAX_READ_LEN) {
		return 0;
	}
	if (!spi4ReadRegister(reg, tmp, len + BMP388_SPI_DUMMY_BYTES, BMP388_DEVICE)) {
		return 0;
	}
	memcpy(out, &tmp[BMP388_SPI_DUMMY_BYTES], len);
	return 1;
}

static uint8_t bmp388WriteRegister(uint8_t reg, uint8_t value) {
	deviceAltitudeData.buffer[0] = value;
	if (!spi4WriteRegister(reg, deviceAltitudeData.buffer, 1, BMP388_DEVICE)) {
		return 0;
	}
	delayMs(5);
	return 1;
}

/* ------------------------------------------------------------------ */
/* Connection Check                                                   */
/* ------------------------------------------------------------------ */
uint8_t baroCheckConnection(void) {
	uint8_t id = 0;
	if (!bmp388ReadRegisters(BMP388_REG_CHIP_ID, &id, 1)) {
		logString("[bmp388] SPI read failed\n");
		return 0;
	}
	char buf[64];
	sprintf(buf, "[bmp388] CHIP_ID: %02X (exp %02X)\n", id, BMP388_CHIP_ID_VALUE);
	logString(buf);
	return (id == BMP388_CHIP_ID_VALUE) ? 1 : 0;
}

/* ------------------------------------------------------------------ */
/* Data Ready Check                                                   */
/* ------------------------------------------------------------------ */
uint8_t baroCheckDataReady(void) {
	uint8_t status = 0;
	const uint8_t mask = BMP388_STATUS_DRDY_PRESS | BMP388_STATUS_DRDY_TEMP;
	delayMs(50);
	if (!bmp388ReadRegisters(BMP388_REG_STATUS, &status, 1)) {
		return 0;
	}
	return ((status & mask) == mask) ? 1 : 0;
}

/* ------------------------------------------------------------------ */
/* Reset                                                              */
/* ------------------------------------------------------------------ */
uint8_t deviceBaroReset(uint8_t hard) {
	if (hard) {
		uint8_t dummy;
		// The sensor powers up in I2C mode; a CSB edge (any read) selects SPI
		bmp388ReadRegisters(BMP388_REG_CHIP_ID, &dummy, 1);
		delayMs(1);
		if (!bmp388WriteRegister(BMP388_REG_CMD, BMP388_SOFT_RESET_CMD)) {
			return 0;
		}
		delayMs(5);
		// The reset returns the interface to its default, so select SPI again
		bmp388ReadRegisters(BMP388_REG_CHIP_ID, &dummy, 1);
		delayMs(1);
	}
	bmp388CalibPSum = 0.0f;
	bmp388CalibCount = 0;
	bmp388IsCalibrated = 0;

	// Reset the async states
	bmp388TxInFlight = 0;
	bmp388DataReady = 0;

	// A hard reset also stops measurements, so restore the configuration
	// (skipped during init, before the trim data has been loaded)
	if (hard && bmp388Trim.t1 != 0.0f) {
		return bmp388Configure();
	}
	return 1;
}

/* ------------------------------------------------------------------ */
/* Initialization                                                     */
/* ------------------------------------------------------------------ */
uint8_t deviceBaroInit(void) {
	if (!spi4Init()) {
		logString("[bmp388] SPI init failed\n");
		return 0;
	}
	memset(&bmp388Trim, 0, sizeof(bmp388Trim));
	if (!deviceBaroReset(1)) {
		logString("[bmp388] Reset failed\n");
		return 0;
	}
	delayMs(5);
	if (!baroCheckConnection()) {
		logString("[bmp388] Connection failed\n");
		return 0;
	}
	if (!bmp388ReadTrim()) {
		logString("[bmp388] Trim read failed\n");
		return 0;
	}
	if (!bmp388Configure()) {
		logString("[bmp388] Config failed\n");
		return 0;
	}
	if (!baroCheckDataReady()) {
		logString("[bmp388] Data not ready\n");
		return 0;
	}
	logString("[bmp388] Init success\n");
	return 1;
}

static uint8_t bmp388Configure(void) {
	if (!bmp388WriteRegister(BMP388_REG_OSR, BMP388_OSR_VALUE)) {
		logString("[bmp388] OSR write failed\n");
		return 0;
	}
	if (!bmp388WriteRegister(BMP388_REG_ODR, BMP388_ODR_VALUE)) {
		logString("[bmp388] ODR write failed\n");
		return 0;
	}
	if (!bmp388WriteRegister(BMP388_REG_CONFIG, BMP388_IIR_VALUE)) {
		logString("[bmp388] CONFIG write failed\n");
		return 0;
	}
	// Enable sensors and enter normal mode last
	if (!bmp388WriteRegister(BMP388_REG_PWR_CTRL, BMP388_PWR_CTRL_VALUE)) {
		logString("[bmp388] PWR_CTRL write failed\n");
		return 0;
	}
	uint8_t err = 0;
	if (!bmp388ReadRegisters(BMP388_REG_ERR, &err, 1) || (err & BMP388_ERR_CONF)) {
		logString("[bmp388] Sensor rejected configuration\n");
		return 0;
	}
	return 1;
}

/* ------------------------------------------------------------------ */
/* Factory Trim                                                       */
/* ------------------------------------------------------------------ */
static uint16_t bmp388U16(const uint8_t *d) {
	return (uint16_t) (((uint16_t) d[1] << 8) | d[0]);
}

static uint8_t bmp388ReadTrim(void) {
	uint8_t d[BMP388_CALIB_DATA_LEN];
	if (!bmp388ReadRegisters(BMP388_REG_CALIB_DATA, d, BMP388_CALIB_DATA_LEN)) {
		return 0;
	}
	// A dead or floating bus reads as all 0x00 or all 0xFF
	uint16_t t1 = bmp388U16(&d[0]);
	if (t1 == 0x0000 || t1 == 0xFFFF) {
		return 0;
	}
	// All scale factors are powers of two
	bmp388Trim.t1 = ldexpf((float) t1, 8);
	bmp388Trim.t2 = ldexpf((float) bmp388U16(&d[2]), -30);
	bmp388Trim.t3 = ldexpf((float) (int8_t) d[4], -48);
	bmp388Trim.p1 = ldexpf((float) ((int16_t) bmp388U16(&d[5]) - 16384), -20);
	bmp388Trim.p2 = ldexpf((float) ((int16_t) bmp388U16(&d[7]) - 16384), -29);
	bmp388Trim.p3 = ldexpf((float) (int8_t) d[9], -32);
	bmp388Trim.p4 = ldexpf((float) (int8_t) d[10], -37);
	bmp388Trim.p5 = ldexpf((float) bmp388U16(&d[11]), 3);
	bmp388Trim.p6 = ldexpf((float) bmp388U16(&d[13]), -6);
	bmp388Trim.p7 = ldexpf((float) (int8_t) d[15], -8);
	bmp388Trim.p8 = ldexpf((float) (int8_t) d[16], -15);
	bmp388Trim.p9 = ldexpf((float) (int16_t) bmp388U16(&d[17]), -48);
	bmp388Trim.p10 = ldexpf((float) (int8_t) d[19], -48);
	bmp388Trim.p11 = ldexpf((float) (int8_t) d[20], -65);
	return 1;
}

/* ------------------------------------------------------------------ */
/* Compensation                                                       */
/* ------------------------------------------------------------------ */
static float bmp388CompensateTemperature(uint32_t raw) {
	float d = (float) raw - bmp388Trim.t1;
	float t = d * bmp388Trim.t2 + d * d * bmp388Trim.t3;
	return fminf(fmaxf(t, BMP388_TEMP_MIN_C), BMP388_TEMP_MAX_C);
}

/* Returns pressure in Pa. t is the compensated temperature in deg C */
static float bmp388CompensatePressure(uint32_t raw, float t) {
	float t2 = t * t;
	float t3 = t2 * t;
	float up = (float) raw;

	float offset = bmp388Trim.p5 + bmp388Trim.p6 * t + bmp388Trim.p7 * t2 + bmp388Trim.p8 * t3;
	float linear = up * (bmp388Trim.p1 + bmp388Trim.p2 * t + bmp388Trim.p3 * t2 + bmp388Trim.p4 * t3);
	float higherOrder = up * up * (bmp388Trim.p9 + bmp388Trim.p10 * t) + up * up * up * bmp388Trim.p11;

	return offset + linear + higherOrder;
}

/* ------------------------------------------------------------------ */
/* Altitude Calculation                                               */
/* ------------------------------------------------------------------ */
static void bmp388CalculateAltitude(void) {
	float currentPressure = deviceAltitudeData.pressure;
	if (!bmp388IsCalibrated) {
		bmp388CalibPSum += currentPressure;
		bmp388CalibCount++;
		if (bmp388CalibCount >= CALIB_SAMPLES) {
			bmp388GroundPressure = bmp388CalibPSum / bmp388CalibCount;
			float ratio = bmp388GroundPressure / convertPascalToHectoPascal(BMP388_SEALEVEL_PRESSURE);
			deviceAltitudeData.altitudeSLGround = BMP388_PRESSURE_GAS_CONST * (1.0f - powf(ratio, BMP388_PRESSURE_PWR_CONST));
			bmp388CalibPSum = 0.0f;
			bmp388CalibCount = 0;
			bmp388IsCalibrated = 1;
		}
		deviceAltitudeData.altitudeSL = 0.0f;
		return;
	}
	float ratio = currentPressure / bmp388GroundPressure;
	if (ratio > 0.9f && ratio < 1.2f) {
		deviceAltitudeData.altitudeSL = BMP388_PRESSURE_GAS_CONST * (1.0f - powf(ratio, BMP388_PRESSURE_PWR_CONST));
	}
}

/* ------------------------------------------------------------------ */
/* Data Processing                                                    */
/* ------------------------------------------------------------------ */
static uint8_t bmp388ProcessSample(void) {
	uint8_t *b = deviceAltitudeData.buffer;
	// Both values are unsigned 24-bit, pressure comes first
	uint32_t rawPressure = ((uint32_t) b[2] << 16) | ((uint32_t) b[1] << 8) | b[0];
	uint32_t rawTemperature = ((uint32_t) b[5] << 16) | ((uint32_t) b[4] << 8) | b[3];
	deviceAltitudeData.rawPressure = rawPressure;
	deviceAltitudeData.rawTemperature = (int32_t) rawTemperature;

	float temperature = bmp388CompensateTemperature(rawTemperature);
	float pressurePa = bmp388CompensatePressure(rawPressure, temperature);
	deviceAltitudeData.temperature = temperature;

	// Drop a failed or implausible sample: it must reach neither the altitude nor the ground calibration
	if (pressurePa < BMP388_PRESS_MIN_PA || pressurePa > BMP388_PRESS_MAX_PA) {
		return 0;
	}
	deviceAltitudeData.pressure = convertPascalToHectoPascal(pressurePa);
	bmp388CalculateAltitude();
	return 1;
}

/* ------------------------------------------------------------------ */
/* Data Load                                                          */
/* ------------------------------------------------------------------ */
uint8_t deviceBaroLoadData(void) {
	if (bmp388DataReady) {
		uint8_t isValid = bmp388ProcessSample();
		bmp388DataReady = 0; // Free the slot for the next transaction execution
		return isValid;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* Async Callback                                                     */
/* ------------------------------------------------------------------ */
void __deviceBaroBMP388Callback(uint8_t *buf, uint16_t len) {
	if (len >= BMP388_READ_LEN + BMP388_SPI_DUMMY_BYTES) {
		const uint8_t mask = BMP388_STATUS_DRDY_PRESS | BMP388_STATUS_DRDY_TEMP;
		const uint8_t *p = &buf[BMP388_SPI_DUMMY_BYTES];   // p[0] = STATUS, p[1..6] = data
		// Take the sample only if the chip flags both values as new
		if ((p[0] & mask) == mask) {
			memcpy(deviceAltitudeData.buffer, &p[1], BMP388_DATA_LEN);
			bmp388DataReady = 1;   // Data is safely inside memory bounds
		}
	}
	bmp388TxInFlight = 0;  // Open the SPI4 bus line state again
}

/* ------------------------------------------------------------------ */
/* Read                                                               */
/* ------------------------------------------------------------------ */
uint8_t deviceBaroRead(void) {
	// Decline execution if a DMA burst is active or unread data occupies the slot
	if (bmp388TxInFlight) {
		if (++bmp388TxStuckCount >= BMP388_TX_STUCK_CALLS) {
			spi4AbortTransfer();      // completion never came (DMA error): restart the bus, the next call reads again
			bmp388TxStuckCount = 0;
			bmp388TxInFlight = 0;
		}
		return 0;
	}
	bmp388TxStuckCount = 0;
	if (bmp388DataReady) {
		return 0;
	}
	bmp388TxInFlight = 1; // Secure bus lock before executing async command
	if (!spi4ReadRegisterAsync(BMP388_REG_STATUS, BMP388_READ_LEN + BMP388_SPI_DUMMY_BYTES,
			BMP388_DEVICE, __deviceBaroBMP388Callback)) {
		bmp388TxInFlight = 0; // Rollback lock if initialization rejected
		return 0;
	}
	return 1;
}

#endif
