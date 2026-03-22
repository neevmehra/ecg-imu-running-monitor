#include <stdint.h>
#include "../../../inc/UART1.h"
#include "../../../inc/tm4c123gh6pm.h"
#include "bno085_rvc.h"

#define BNO085_RVC_PACKET_SIZE 19U
#define BNO085_RVC_HEADER_LO   0xAA
#define BNO085_RVC_HEADER_HI   0xAA

static uint8_t BNO085_RVC_Checksum(const uint8_t *packet) {
  uint8_t checksum = 0;
  uint32_t i;
  for (i = 2; i < 18U; i++) {
    checksum = (uint8_t)(checksum + packet[i]);
  }
  return checksum;
}

static int16_t BNO085_RVC_Int16(const uint8_t *packet, uint32_t offset) {
  return (int16_t)(((uint16_t)packet[offset + 1U] << 8) | packet[offset]);
}

static int32_t BNO085_RVC_ClampPosture(int32_t pitch_centideg) {
  int32_t deg = pitch_centideg / 100;
  if (deg > 90) {
    return 90;
  }
  if (deg < -90) {
    return -90;
  }
  return deg;
}

static int32_t BNO085_RVC_MotionScore(const IMU_Data *data) {
  int32_t ax = data->accel_x_mg;
  int32_t ay = data->accel_y_mg;
  int32_t az = data->accel_z_mg - 1000;
  if (ax < 0) ax = -ax;
  if (ay < 0) ay = -ay;
  if (az < 0) az = -az;
  return ax + ay + az;
}

int BNO085_RVC_Init(void) {
  UART1_Init(115200);
  return 0;
}

int BNO085_RVC_Read(IMU_Data *data) {
  uint8_t packet[BNO085_RVC_PACKET_SIZE];
  uint32_t index = 0;

  if (data == 0) {
    return 1;
  }

  while (1) {
    while ((UART1_FR_R & UART_FR_RXFE) != 0U) {
    }
    packet[0] = (uint8_t)(UART1_DR_R & 0xFFU);
    if (packet[0] == BNO085_RVC_HEADER_LO) {
      while ((UART1_FR_R & UART_FR_RXFE) != 0U) {
      }
      packet[1] = (uint8_t)(UART1_DR_R & 0xFFU);
      if (packet[1] == BNO085_RVC_HEADER_HI) {
        break;
      }
    }
  }

  for (index = 2; index < BNO085_RVC_PACKET_SIZE; index++) {
    while ((UART1_FR_R & UART_FR_RXFE) != 0U) {
    }
    packet[index] = (uint8_t)(UART1_DR_R & 0xFFU);
  }

  if (BNO085_RVC_Checksum(packet) != packet[18]) {
    return 1;
  }

  data->gyro_x_raw = 0;
  data->gyro_y_raw = 0;
  data->gyro_z_raw = 0;
  data->gyro_x_dps = 0;
  data->gyro_y_dps = 0;
  data->gyro_z_dps = 0;

  data->accel_x_raw = BNO085_RVC_Int16(packet, 9);
  data->accel_y_raw = BNO085_RVC_Int16(packet, 11);
  data->accel_z_raw = BNO085_RVC_Int16(packet, 13);
  data->accel_x_mg = data->accel_x_raw;
  data->accel_y_mg = data->accel_y_raw;
  data->accel_z_mg = data->accel_z_raw;
  data->posture_deg = BNO085_RVC_ClampPosture((int32_t)BNO085_RVC_Int16(packet, 5));
  data->motion_score = BNO085_RVC_MotionScore(data);
  return 0;
}
