#include <stdint.h>
#include <stdio.h>
#include "../../../inc/UART2.h"
#include "esp_link.h"

void ESPLink_Init(void) {
  UART2_Init(9600);
}

void ESPLink_SendFrame(const TelemetryFrame *frame) {
  char buffer[TELEMETRY_FRAME_MAX];
  if (frame == 0) {
    return;
  }

  snprintf(buffer, sizeof(buffer), "%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
           (long)frame->heart_rate_bpm,
           (long)frame->signal_quality,
           (long)frame->ecg_raw,
           (long)frame->ecg_filtered,
           (long)frame->accel_x_mg,
           (long)frame->accel_y_mg,
           (long)frame->accel_z_mg,
           (long)frame->gyro_x_dps,
           (long)frame->gyro_y_dps,
           (long)frame->gyro_z_dps,
           (long)frame->posture_deg,
           (long)frame->motion_score);
  UART2_OutString(buffer);
  UART2_FinishOutput();
}

void ESPLink_SendStatus(const char *status) {
  if (status == 0) {
    return;
  }
  UART2_OutString("STATUS,");
  UART2_OutString((char *)status);
  UART2_OutChar('\n');
  UART2_FinishOutput();
}
