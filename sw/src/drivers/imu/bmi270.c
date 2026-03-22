#include <stdint.h>
#include "../../../inc/I2CB1.h"
#include "../../../inc/SysTick.h"
#include "bmi270.h"

#define BMI270_I2C_ADDR          0x68
#define BMI270_REG_CHIP_ID       0x00
#define BMI270_REG_ERR_REG       0x02
#define BMI270_REG_STATUS        0x21
#define BMI270_REG_ACC_DATA      0x0C
#define BMI270_REG_GYR_DATA      0x12
#define BMI270_REG_INIT_CTRL     0x59
#define BMI270_REG_INIT_ADDR_0   0x5B
#define BMI270_REG_INIT_ADDR_1   0x5C
#define BMI270_REG_INIT_DATA     0x5E
#define BMI270_REG_ACC_CONF      0x40
#define BMI270_REG_GYR_CONF      0x42
#define BMI270_REG_PWR_CONF      0x7C
#define BMI270_REG_PWR_CTRL      0x7D
#define BMI270_REG_CMD           0x7E

#define BMI270_CHIP_ID_VALUE     0x24
#define BMI270_SOFT_RESET        0xB6

static uint8_t bmi270_config_loaded;

static int BMI270_WriteRegister(uint8_t reg, uint8_t value) {
  return I2C0_Send2((int8_t)BMI270_I2C_ADDR, reg, value);
}

static int BMI270_ReadRegister(uint8_t reg, uint8_t *value) {
  int status;
  status = I2C0_Send1(BMI270_I2C_ADDR, reg);
  if (status) {
    return status;
  }
  return I2C0_Recv(BMI270_I2C_ADDR, value, 1U);
}

static int BMI270_ReadRegisters(uint8_t reg, uint8_t *buffer, uint32_t count) {
  int status;
  status = I2C0_Send1(BMI270_I2C_ADDR, reg);
  if (status) {
    return status;
  }
  return I2C0_Recv(BMI270_I2C_ADDR, buffer, count);
}

static int16_t BMI270_Int16(uint8_t lsb, uint8_t msb) {
  return (int16_t)(((uint16_t)msb << 8) | lsb);
}

static int32_t BMI270_Abs32(int32_t value) {
  return (value < 0) ? -value : value;
}

static int32_t BMI270_PostureEstimate(const IMU_Data *data) {
  int32_t ratio = (data->accel_x_mg * 90) / 1000;
  if (ratio > 90) {
    return 90;
  }
  if (ratio < -90) {
    return -90;
  }
  return ratio;
}

int BMI270_LoadConfig(const uint8_t *config, uint16_t length) {
  uint16_t offset = 0;
  uint16_t block;
  uint8_t tx[33];

  if ((config == 0) || (length == 0U)) {
    return 1;
  }

  if (BMI270_WriteRegister(BMI270_REG_INIT_CTRL, 0x00)) {
    return 1;
  }

  while (offset < length) {
    block = (uint16_t)(length - offset);
    if (block > 32U) {
      block = 32U;
    }

    if (BMI270_WriteRegister(BMI270_REG_INIT_ADDR_0, (uint8_t)((offset / 2U) & 0x0F))) {
      return 1;
    }
    if (BMI270_WriteRegister(BMI270_REG_INIT_ADDR_1, (uint8_t)(((offset / 2U) >> 4) & 0xFF))) {
      return 1;
    }
    tx[0] = BMI270_REG_INIT_DATA;
    for (uint16_t i = 0; i < block; i++) {
      tx[i + 1U] = config[offset + i];
    }
    if (I2C0_SendData(BMI270_I2C_ADDR, tx, (uint32_t)(block + 1U)) != 0) {
      return 1;
    }

    offset = (uint16_t)(offset + block);
  }

  if (BMI270_WriteRegister(BMI270_REG_INIT_CTRL, 0x01)) {
    return 1;
  }

  bmi270_config_loaded = 1U;
  return 0;
}

int BMI270_Init(void) {
  uint8_t chip_id = 0;

  I2C0_Init(400000, 80000000);

  if (BMI270_ReadRegister(BMI270_REG_CHIP_ID, &chip_id)) {
    return 1;
  }
  if (chip_id != BMI270_CHIP_ID_VALUE) {
    return 1;
  }

  if (BMI270_WriteRegister(BMI270_REG_CMD, BMI270_SOFT_RESET)) {
    return 1;
  }
  SysTick_Wait(160000U);

  if (BMI270_WriteRegister(BMI270_REG_PWR_CONF, 0x00)) {
    return 1;
  }

  // Bosch's official SensorAPI requires the BMI270 config blob to be loaded
  // before the accel/gyro path is fully functional.
  if (!bmi270_config_loaded) {
    return 2;
  }

  if (BMI270_WriteRegister(BMI270_REG_ACC_CONF, 0xA8)) {
    return 1;
  }
  if (BMI270_WriteRegister(BMI270_REG_GYR_CONF, 0xA9)) {
    return 1;
  }
  if (BMI270_WriteRegister(BMI270_REG_PWR_CTRL, 0x0E)) {
    return 1;
  }

  return 0;
}

int BMI270_Read(IMU_Data *data) {
  uint8_t buffer[12];

  if ((data == 0) || BMI270_ReadRegisters(BMI270_REG_ACC_DATA, buffer, 12U)) {
    return 1;
  }

  data->accel_x_raw = BMI270_Int16(buffer[0], buffer[1]);
  data->accel_y_raw = BMI270_Int16(buffer[2], buffer[3]);
  data->accel_z_raw = BMI270_Int16(buffer[4], buffer[5]);
  data->gyro_x_raw = BMI270_Int16(buffer[6], buffer[7]);
  data->gyro_y_raw = BMI270_Int16(buffer[8], buffer[9]);
  data->gyro_z_raw = BMI270_Int16(buffer[10], buffer[11]);

  data->accel_x_mg = ((int32_t)data->accel_x_raw * 1000) / 16384;
  data->accel_y_mg = ((int32_t)data->accel_y_raw * 1000) / 16384;
  data->accel_z_mg = ((int32_t)data->accel_z_raw * 1000) / 16384;
  data->gyro_x_dps = ((int32_t)data->gyro_x_raw * 2000) / 32768;
  data->gyro_y_dps = ((int32_t)data->gyro_y_raw * 2000) / 32768;
  data->gyro_z_dps = ((int32_t)data->gyro_z_raw * 2000) / 32768;
  data->posture_deg = BMI270_PostureEstimate(data);
  data->motion_score = BMI270_Abs32(data->accel_x_mg) +
                       BMI270_Abs32(data->accel_y_mg) +
                       BMI270_Abs32(data->accel_z_mg - 1000);
  return 0;
}
