// imu_driver.c
// LSM6DS3TR-C I2C driver implementation for TM4C123GH6PM
// Uses Valvano's I2C0 library (sw/inc/I2C0.h)

#include "imu_driver.h"
#include "i2c_sw.h"          // software I2C on PB6 (SCL) and PB7 (SDA)
#include "../inc/SysTick.h"
#include <stdint.h>

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

// Write one byte (val) into IMU register (reg).
static void imu_write_reg(uint8_t reg, uint8_t val) {
    // I2C_Send2: sends slave_addr, then reg, then val in one transaction
    I2C_Send2(LSM6_ADDR, reg, val);
}

// Read one byte from IMU register (reg).
static uint8_t imu_read_reg(uint8_t reg) {
    I2C_Send1(LSM6_ADDR, reg);   // set internal register pointer
    return I2C_Recv(LSM6_ADDR);  // read one byte
}

// Read two consecutive bytes starting at reg_low (little-endian on LSM6DS3TRC).
// The LSM6DS3TRC sends the LOW byte first, then the HIGH byte (auto-increment).
// I2C_Recv2 returns (first_byte << 8) | second_byte = (LOW << 8) | HIGH.
// We reconstruct the correct signed 16-bit value: (HIGH << 8) | LOW.
static int16_t imu_read16(uint8_t reg_low) {
    I2C_Send1(LSM6_ADDR, reg_low);
    uint16_t raw = I2C_Recv2(LSM6_ADDR);  // raw = (LOW << 8) | HIGH
    // Swap bytes to get (HIGH << 8) | LOW
    return (int16_t)(((raw & 0x00FF) << 8) | (raw >> 8));
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

int IMU_Init(void) {
    I2C_Init();           // I2C0: PB2=SCL, PB3=SDA, 100 kHz @ 80 MHz

    SysTick80_Wait10ms(1); // 10 ms boot time

    // Verify device identity
    uint8_t id = imu_read_reg(LSM6_WHOAMI);
    if (id != LSM6_WHOAMI_VAL) {
        return 0;   // sensor not found or wrong device
    }

    // Software reset (bit 0 of CTRL3_C).  Registers return to defaults.
    imu_write_reg(LSM6_CTRL3_C, 0x01);
    SysTick80_Wait10ms(1); // wait for reset to complete

    // CTRL3_C: BDU=1 (block data update), IF_INC=1 (register auto-increment)
    // Default after reset already has IF_INC=1; set BDU as well.
    imu_write_reg(LSM6_CTRL3_C, LSM6_CTRL3_C_NORM);

    // CTRL1_XL: accel ODR = 104 Hz, FS = +/-2g
    imu_write_reg(LSM6_CTRL1_XL, LSM6_CTRL1_XL_104HZ_2G);

    // CTRL2_G: gyro ODR = 104 Hz, FS = 250 dps
    imu_write_reg(LSM6_CTRL2_G, LSM6_CTRL2_G_104HZ_250);

    SysTick80_Wait10ms(1); // wait for first sample
    return 1;
}

void IMU_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az) {
    *ax = imu_read16(LSM6_OUTX_L_A);
    *ay = imu_read16(LSM6_OUTY_L_A);
    *az = imu_read16(LSM6_OUTZ_L_A);
}

void IMU_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz) {
    *gx = imu_read16(LSM6_OUTX_L_G);
    *gy = imu_read16(LSM6_OUTY_L_G);
    *gz = imu_read16(LSM6_OUTZ_L_G);
}

PostureState_t IMU_GetPosture(int16_t ax, int16_t ay, int16_t az) {
    // At +/-2g FS: 1g ~ 16393 LSB.  Threshold ~0.3g = ~4918 LSB.
    // Sensor orientation assumed: Z pointing up when upright,
    // X pointing forward, Y pointing left (right-hand system).
    // Adjust axis mapping / sign to match your actual mounting.
    #define POSTURE_THRESH  4918

    if      (ax >  POSTURE_THRESH) return POSTURE_FORWARD;
    else if (ax < -POSTURE_THRESH) return POSTURE_BACKWARD;
    else if (ay >  POSTURE_THRESH) return POSTURE_LEFT;
    else if (ay < -POSTURE_THRESH) return POSTURE_RIGHT;
    return POSTURE_GOOD;
}

const char* IMU_PostureStr(PostureState_t p) {
    switch (p) {
        case POSTURE_GOOD:     return "GOOD    ";
        case POSTURE_FORWARD:  return "FORWARD ";
        case POSTURE_BACKWARD: return "BACK    ";
        case POSTURE_LEFT:     return "LEFT    ";
        case POSTURE_RIGHT:    return "RIGHT   ";
        default:               return "UNKNOWN ";
    }
}
