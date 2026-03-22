#ifndef BMI270_H
#define BMI270_H

#include <stdint.h>
#include "imu.h"

int BMI270_Init(void);
int BMI270_Read(IMU_Data *data);

// Bosch's official BMI270 flow requires loading a configuration blob during init.
// Fill this function with the official blob if you want full standalone bring-up.
int BMI270_LoadConfig(const uint8_t *config, uint16_t length);

#endif
