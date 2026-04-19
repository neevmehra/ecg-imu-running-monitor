// i2c_sw.h
// Software (bit-bang) I2C driver for TM4C123GH6PM
// Uses PB6 = SCL, PB7 = SDA  (open-drain, ~100 kHz @ 80 MHz bus)
//
// Drop-in replacement for Valvano's I2C0.h — same function signatures.
// Do NOT include I2C0.c in your project when using this file.
//
// Requires external pull-up resistors on SCL and SDA (typically 4.7 kΩ to 3.3V).
// The Adafruit LSM6DS3TR-C breakout has on-board pull-ups, so no extras needed.

#ifndef I2C_SW_H
#define I2C_SW_H

#include <stdint.h>

// Initialise PB6 (SCL) and PB7 (SDA) as open-drain GPIO outputs.
void I2C_Init(void);

// Send one byte to slave (sets internal register pointer).
// Returns 0 on success.
uint32_t I2C_Send1(int8_t slave, uint8_t data1);

// Send two bytes to slave (register address + value = write register).
// Returns 0 on success.
uint32_t I2C_Send2(int8_t slave, uint8_t data1, uint8_t data2);

// Send three bytes to slave.
// Returns 0 on success.
uint32_t I2C_Send3(int8_t slave, uint8_t data1, uint8_t data2, uint8_t data3);

// Receive one byte from slave.
// Call after I2C_Send1 to read a register.
uint8_t I2C_Recv(int8_t slave);

// Receive two bytes from slave, returned as (first_byte << 8) | second_byte.
// Call after I2C_Send1 to read two consecutive registers (auto-increment).
uint16_t I2C_Recv2(int8_t slave);

#endif // I2C_SW_H
