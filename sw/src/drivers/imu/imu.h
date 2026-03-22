#ifndef IMU_H
#define IMU_H

#include <stdint.h>

typedef enum {
  IMU_BACKEND_BNO085_RVC = 0,
  IMU_BACKEND_BMI270 = 1
} IMU_Backend;

typedef struct {
  int16_t accel_x_raw;
  int16_t accel_y_raw;
  int16_t accel_z_raw;
  int16_t gyro_x_raw;
  int16_t gyro_y_raw;
  int16_t gyro_z_raw;
  int32_t accel_x_mg;
  int32_t accel_y_mg;
  int32_t accel_z_mg;
  int32_t gyro_x_dps;
  int32_t gyro_y_dps;
  int32_t gyro_z_dps;
  int32_t posture_deg;
  int32_t motion_score;
} IMU_Data;

int IMU_Init(void);
int IMU_Read(IMU_Data *data);
IMU_Backend IMU_GetBackend(void);

#endif
