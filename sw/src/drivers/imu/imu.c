#include "imu.h"
#include "imu_config.h"
#include "bmi270.h"
#include "bno085_rvc.h"

int IMU_Init(void) {
#if IMU_USE_BNO085_RVC
  return BNO085_RVC_Init();
#else
  return BMI270_Init();
#endif
}

int IMU_Read(IMU_Data *data) {
#if IMU_USE_BNO085_RVC
  return BNO085_RVC_Read(data);
#else
  return BMI270_Read(data);
#endif
}

IMU_Backend IMU_GetBackend(void) {
#if IMU_USE_BNO085_RVC
  return IMU_BACKEND_BNO085_RVC;
#else
  return IMU_BACKEND_BMI270;
#endif
}
