#ifndef TELEMETRY_PROTOCOL_H
#define TELEMETRY_PROTOCOL_H

#include <stdint.h>

#define TELEMETRY_FRAME_MAX 160

typedef struct {
  int32_t heart_rate_bpm;
  int32_t signal_quality;
  int32_t ecg_raw;
  int32_t ecg_filtered;
  int32_t accel_x_mg;
  int32_t accel_y_mg;
  int32_t accel_z_mg;
  int32_t gyro_x_dps;
  int32_t gyro_y_dps;
  int32_t gyro_z_dps;
  int32_t posture_deg;
  int32_t motion_score;
} TelemetryFrame;

#endif
