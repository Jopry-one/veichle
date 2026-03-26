#ifndef __IMU_H
#define __IMU_H

#include "zf_common_headfile.h"
#include "zf_device_icm20602.h"
#include <math.h>
#include <stdint.h>

#define RAD_TO_DEG      57.2957795f
#define ALPHA           0.96f
typedef struct
{
    float AX;
    float AY;
    float AZ;
    float GX;
    float GY;
    float GZ;
} param_imu;

typedef struct
{
    float Pitch;
    float Roll;
    float Yaw;
} param_Angle;

extern float GZ_error;
extern param_imu imu_data;
extern param_Angle imu_Angle;

void IMU_getEuleranAngles(void);
void IMU_qlp(void);

#endif





