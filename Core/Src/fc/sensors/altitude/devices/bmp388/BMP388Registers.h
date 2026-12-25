#ifndef SRC_FC_SENSORS_ALTITUDE_BMP388_BMP388REGISTERS_H_
#define SRC_FC_SENSORS_ALTITUDE_BMP388_BMP388REGISTERS_H_

#define BMP388_REG_CHIP_ID              0x00
#define BMP388_REG_REV_ID               0x01
#define BMP388_REG_ERR                  0x02
#define BMP388_REG_STATUS               0x03

#define BMP388_REG_PRESS_DATA_XLSB      0x04
#define BMP388_REG_PRESS_DATA_LSB       0x05
#define BMP388_REG_PRESS_DATA_MSB       0x06
#define BMP388_REG_TEMP_DATA_XLSB       0x07
#define BMP388_REG_TEMP_DATA_LSB        0x08
#define BMP388_REG_TEMP_DATA_MSB        0x09

#define BMP388_REG_EVENT                0x10
#define BMP388_REG_INT_STATUS           0x11
#define BMP388_REG_INT_CTRL             0x19
#define BMP388_REG_IF_CONF              0x1A
#define BMP388_REG_PWR_CTRL             0x1B
#define BMP388_REG_OSR                  0x1C
#define BMP388_REG_ODR                  0x1D
#define BMP388_REG_CONFIG               0x1F

#define BMP388_REG_CALIB_DATA           0x31
#define BMP388_CALIB_DATA_LEN           21

#define BMP388_REG_CMD                  0x7E

#define BMP388_CHIP_ID_VALUE            0x50
#define BMP388_SOFT_RESET_CMD           0xB6

#define BMP388_ERR_CONF                 0x04

#define BMP388_STATUS_CMD_RDY           0x10
#define BMP388_STATUS_DRDY_PRESS        0x20
#define BMP388_STATUS_DRDY_TEMP         0x40

/* Based on the BMP581 setup (100 Hz, temperature x1), with a lighter IIR filter.
 * The BMP581 uses pressure x8, which the BMP388 cannot sustain at 100 Hz,
 * so pressure oversampling is x2 here. */
/* OSR: bits[2:0] pressure, bits[5:3] temperature. Pressure x2, temperature x1 */
#define BMP388_OSR_VALUE                0x01
/* ODR: 0x01 = 100 Hz */
#define BMP388_ODR_VALUE                0x01
/* CONFIG: bits[3:1] IIR filter. 0x00 = off, 0x02 = coefficient 1, 0x04 = coefficient 3 */
#define BMP388_IIR_VALUE                0x00
/* PWR_CTRL: press_en | temp_en | normal mode */
#define BMP388_PWR_CTRL_VALUE           0x33

#endif /* SRC_FC_SENSORS_ALTITUDE_BMP388_BMP388REGISTERS_H_ */
