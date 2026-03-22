#include <stdint.h>
#include "../common/telemetry_protocol.h"
#include "../drivers/ecg/ecg_driver.h"
#include "../drivers/imu/imu.h"
#include "../drivers/telemetry/esp_link.h"
#include "../../inc/LaunchPad.h"
#include "../../inc/SysTick.h"
#include "heart_monitor_app.h"

#define ECG_ADC_CHANNEL           9U
#define ECG_FRAME_SAMPLES         25U
#define ECG_SAMPLE_PERIOD_CYCLES  320000U

static void HeartMonitorApp_FillFrame(TelemetryFrame *frame, const IMU_Data *imu) {
  const ECG_State *ecg = ECG_GetState();

  frame->heart_rate_bpm = ecg->heart_rate_bpm;
  frame->signal_quality = ecg->signal_quality;
  frame->ecg_raw = (int32_t)ecg->latest_raw;
  frame->ecg_filtered = ecg->latest_filtered;
  frame->accel_x_mg = imu->accel_x_mg;
  frame->accel_y_mg = imu->accel_y_mg;
  frame->accel_z_mg = imu->accel_z_mg;
  frame->gyro_x_dps = imu->gyro_x_dps;
  frame->gyro_y_dps = imu->gyro_y_dps;
  frame->gyro_z_dps = imu->gyro_z_dps;
  frame->posture_deg = imu->posture_deg;
  frame->motion_score = imu->motion_score;
}

void HeartMonitorApp_Init(void) {
  ECG_Init(ECG_ADC_CHANNEL);
  ESPLink_Init();
  if (IMU_Init()) {
    LaunchPad_Output(RED);
    ESPLink_SendStatus("imu_init_failed");
  } else {
    LaunchPad_Output(GREEN);
    ESPLink_SendStatus("ready");
  }
}

void HeartMonitorApp_Run(void) {
  IMU_Data imu;
  TelemetryFrame frame;
  uint32_t i;

  while (1) {
    for (i = 0; i < ECG_FRAME_SAMPLES; i++) {
      ECG_ProcessSample();
      SysTick_Wait(ECG_SAMPLE_PERIOD_CYCLES);
    }

    if (IMU_Read(&imu)) {
      LaunchPad_Output(YELLOW);
      ESPLink_SendStatus("imu_read_failed");
      imu.accel_x_mg = 0;
      imu.accel_y_mg = 0;
      imu.accel_z_mg = 0;
      imu.gyro_x_dps = 0;
      imu.gyro_y_dps = 0;
      imu.gyro_z_dps = 0;
      imu.posture_deg = 0;
      imu.motion_score = 0;
    } else {
      if (ECG_GetState()->signal_quality > 50U) {
        LaunchPad_Output(GREEN);
      } else {
        LaunchPad_Output(BLUE);
      }
    }

    HeartMonitorApp_FillFrame(&frame, &imu);
    ESPLink_SendFrame(&frame);
  }
}
