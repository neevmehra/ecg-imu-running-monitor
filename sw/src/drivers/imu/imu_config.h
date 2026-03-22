#ifndef IMU_CONFIG_H
#define IMU_CONFIG_H

#define IMU_USE_BNO085_RVC 1
#define IMU_USE_BMI270     0

#if (IMU_USE_BNO085_RVC == IMU_USE_BMI270)
#error "Select exactly one IMU backend"
#endif

#endif
