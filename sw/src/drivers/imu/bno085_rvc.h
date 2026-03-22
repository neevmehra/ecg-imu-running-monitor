#ifndef BNO085_RVC_H
#define BNO085_RVC_H

#include "imu.h"

int BNO085_RVC_Init(void);
int BNO085_RVC_Read(IMU_Data *data);

#endif
