// imu_driver.h
// LSM6DS3TR-C 6-DoF IMU driver for TM4C123GH6PM
// Uses software I2C (bit-bang): SCL=PB6, SDA=PB7
// I2C address 0x6A (SA0 pin low) or 0x6B (SA0 pin high)
//
// Wiring:
//   IMU VIN  -> 3.3V
//   IMU GND  -> GND
//   IMU SCL  -> PB6 (software I2C)
//   IMU SDA  -> PB7 (software I2C)

#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <stdint.h>

// I2C device address (SA0 tied to GND for 0x6A)
#define LSM6_ADDR             0x6A

// Register addresses (from LSM6DS3TRC datasheet)
#define LSM6_WHOAMI           0x0F   // chip ID: reads back 0x6A
#define LSM6_CTRL1_XL         0x10   // accelerometer control
#define LSM6_CTRL2_G          0x11   // gyroscope control
#define LSM6_CTRL3_C          0x12   // main config (BDU, IF_INC, SW_RESET)
#define LSM6_STATUS_REG       0x1E   // data-ready flags
#define LSM6_OUTX_L_G         0x22   // gyro X low byte
#define LSM6_OUTY_L_G         0x24   // gyro Y low byte
#define LSM6_OUTZ_L_G         0x26   // gyro Z low byte
#define LSM6_OUTX_L_A         0x28   // accel X low byte
#define LSM6_OUTY_L_A         0x2A   // accel Y low byte
#define LSM6_OUTZ_L_A         0x2C   // accel Z low byte

// CTRL1_XL: ODR=104 Hz, FS=+/-2g
// bits [7:4]=0100 (104 Hz), [3:2]=00 (+/-2g)
#define LSM6_CTRL1_XL_104HZ_2G  0x40

// CTRL2_G: ODR=104 Hz, FS=250 dps
// bits [7:4]=0100 (104 Hz), [3:2]=00 (250 dps)
#define LSM6_CTRL2_G_104HZ_250  0x40

// CTRL3_C: BDU=1, IF_INC=1
// bit6=BDU, bit2=IF_INC
#define LSM6_CTRL3_C_NORM        0x44

// Expected WHO_AM_I response
#define LSM6_WHOAMI_VAL       0x6A

// Posture classification
typedef enum {
    POSTURE_GOOD = 0,
    POSTURE_FORWARD,    // leaning / slouching forward
    POSTURE_BACKWARD,   // leaning backward
    POSTURE_LEFT,       // leaning left
    POSTURE_RIGHT       // leaning right
} PostureState_t;

// ---------------------------------------------------------------------------
// IMU_Init
//   Initializes I2C0 and configures the LSM6DS3TR-C.
//   Returns 1 on success (correct WHO_AM_I), 0 if sensor not found.
// ---------------------------------------------------------------------------
int IMU_Init(void);

// ---------------------------------------------------------------------------
// IMU_ReadAccel
//   Returns raw 16-bit signed accelerometer values.
//   Full scale +/-2g, sensitivity ~0.061 mg/LSB (61 ug/LSB).
//   To convert to mg:  mg = raw * 61 / 1000
// ---------------------------------------------------------------------------
void IMU_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az);

// ---------------------------------------------------------------------------
// IMU_ReadGyro
//   Returns raw 16-bit signed gyroscope values.
//   Full scale +/-250 dps, sensitivity ~8.75 mdps/LSB.
//   To convert to mdps:  mdps = raw * 875 / 100
// ---------------------------------------------------------------------------
void IMU_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz);

// ---------------------------------------------------------------------------
// IMU_GetPosture
//   Classifies posture from accelerometer reading.
//   Assumes sensor is mounted on the upper back / chest, Z axis pointing up
//   when sitting/standing upright.
//   Threshold is ~0.3g = ~4918 LSB.
// ---------------------------------------------------------------------------
PostureState_t IMU_GetPosture(int16_t ax, int16_t ay, int16_t az);

// ---------------------------------------------------------------------------
// IMU_PostureStr
//   Returns a fixed-width 8-character string for the posture state.
// ---------------------------------------------------------------------------
const char* IMU_PostureStr(PostureState_t p);

#endif // IMU_DRIVER_H
