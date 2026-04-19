// i2c_sw.c
// Software (bit-bang) I2C on PB6 (SCL) and PB7 (SDA)
// TM4C123GH6PM @ 80 MHz, ~100 kHz I2C
//
// Both pins are configured as open-drain outputs.
// Writing 1 = pin floats high via pull-up resistor.
// Writing 0 = pin driven low by the MCU.

#include "i2c_sw.h"
#include "../inc/tm4c123gh6pm.h"
#include <stdint.h>

#define SCL_BIT  (1u << 6)   // PB6
#define SDA_BIT  (1u << 7)   // PB7

// ---------------------------------------------------------------------------
// Delay: ~5 us at 80 MHz (half-period for 100 kHz I2C)
// Each volatile loop iteration ≈ 4 cycles → 100 iterations ≈ 400 cycles = 5 us
// ---------------------------------------------------------------------------
static void i2c_delay(void) {
    volatile uint32_t i;
    for (i = 0; i < 100; i++) {}
}

// ---------------------------------------------------------------------------
// Pin helpers (open-drain via ODR register)
// ---------------------------------------------------------------------------
static void SCL_high(void) { GPIO_PORTB_DATA_R |=  SCL_BIT; }
static void SCL_low(void)  { GPIO_PORTB_DATA_R &= ~SCL_BIT; }
static void SDA_high(void) { GPIO_PORTB_DATA_R |=  SDA_BIT; }  // release
static void SDA_low(void)  { GPIO_PORTB_DATA_R &= ~SDA_BIT; }  // drive low
static int  SDA_read(void) { return (GPIO_PORTB_DATA_R & SDA_BIT) ? 1 : 0; }

// ---------------------------------------------------------------------------
// I2C primitives
// ---------------------------------------------------------------------------

// START: SDA falls while SCL is high
static void i2c_start(void) {
    SDA_high();
    i2c_delay();
    SCL_high();
    i2c_delay();
    SDA_low();
    i2c_delay();
    SCL_low();
    i2c_delay();
}

// STOP: SDA rises while SCL is high
static void i2c_stop(void) {
    SDA_low();
    i2c_delay();
    SCL_high();
    i2c_delay();
    SDA_high();
    i2c_delay();
}

// Write 8 bits MSB first, return 0 if slave ACKed, 1 if NACK
static int i2c_write_byte(uint8_t byte) {
    int i, ack;
    for (i = 7; i >= 0; i--) {
        if (byte & (1u << i)) SDA_high();
        else                  SDA_low();
        i2c_delay();
        SCL_high();
        i2c_delay();
        SCL_low();
        i2c_delay();
    }
    // Clock in ACK bit from slave
    SDA_high();          // release SDA so slave can drive it
    i2c_delay();
    SCL_high();
    i2c_delay();
    ack = SDA_read();    // 0 = ACK, 1 = NACK
    SCL_low();
    i2c_delay();
    return ack;          // 0 = success
}

// Read 8 bits MSB first; send ACK if more bytes follow, NACK for last byte
static uint8_t i2c_read_byte(int send_ack) {
    uint8_t byte = 0;
    int i;
    SDA_high();          // release SDA for slave to drive
    for (i = 7; i >= 0; i--) {
        i2c_delay();
        SCL_high();
        i2c_delay();
        if (SDA_read()) byte |= (1u << i);
        SCL_low();
    }
    // Send ACK or NACK
    if (send_ack) SDA_low();    // ACK: pull low
    else          SDA_high();   // NACK: release high
    i2c_delay();
    SCL_high();
    i2c_delay();
    SCL_low();
    i2c_delay();
    SDA_high();
    return byte;
}

// ---------------------------------------------------------------------------
// Public API  (matches Valvano I2C0.h signatures)
// ---------------------------------------------------------------------------

void I2C_Init(void) {
    SYSCTL_RCGCGPIO_R |= 0x02;             // enable Port B clock
    while ((SYSCTL_PRGPIO_R & 0x02) == 0) {}

    GPIO_PORTB_AFSEL_R &= ~(SCL_BIT | SDA_BIT); // plain GPIO, no peripheral
    GPIO_PORTB_AMSEL_R &= ~(SCL_BIT | SDA_BIT); // no analog
    GPIO_PORTB_DEN_R   |=  (SCL_BIT | SDA_BIT); // digital enable
    GPIO_PORTB_ODR_R   |=  (SCL_BIT | SDA_BIT); // open-drain on both pins
    GPIO_PORTB_DIR_R   |=  (SCL_BIT | SDA_BIT); // outputs
    GPIO_PORTB_DATA_R  |=  (SCL_BIT | SDA_BIT); // idle both high
}

// Send 1 byte (used to set register pointer before a read)
uint32_t I2C_Send1(int8_t slave, uint8_t data1) {
    i2c_start();
    i2c_write_byte((uint8_t)((slave << 1) & 0xFE)); // address + W
    i2c_write_byte(data1);
    i2c_stop();
    return 0;
}

// Send 2 bytes (register address + value = write one register)
uint32_t I2C_Send2(int8_t slave, uint8_t data1, uint8_t data2) {
    i2c_start();
    i2c_write_byte((uint8_t)((slave << 1) & 0xFE)); // address + W
    i2c_write_byte(data1);
    i2c_write_byte(data2);
    i2c_stop();
    return 0;
}

// Send 3 bytes
uint32_t I2C_Send3(int8_t slave, uint8_t data1, uint8_t data2, uint8_t data3) {
    i2c_start();
    i2c_write_byte((uint8_t)((slave << 1) & 0xFE));
    i2c_write_byte(data1);
    i2c_write_byte(data2);
    i2c_write_byte(data3);
    i2c_stop();
    return 0;
}

// Receive 1 byte (call after I2C_Send1 to read a register)
uint8_t I2C_Recv(int8_t slave) {
    uint8_t data;
    i2c_start();
    i2c_write_byte((uint8_t)((slave << 1) & 0xFE) | 0x01); // address + R
    data = i2c_read_byte(0); // NACK: only one byte
    i2c_stop();
    return data;
}

// Receive 2 bytes, returns (first_byte << 8) | second_byte
// Matches Valvano I2C0 behaviour so imu_driver.c byte-swap logic is unchanged
uint16_t I2C_Recv2(int8_t slave) {
    uint8_t d1, d2;
    i2c_start();
    i2c_write_byte((uint8_t)((slave << 1) & 0xFE) | 0x01); // address + R
    d1 = i2c_read_byte(1); // ACK: another byte follows
    d2 = i2c_read_byte(0); // NACK: last byte
    i2c_stop();
    return (uint16_t)((d1 << 8) | d2);
}
