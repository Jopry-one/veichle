#include "IMU.h"

#define KP              20.0f    /* 宏说明: KP */
#define KI              0.001f    /* 宏说明: KI */
#define IMU_SAMPLE_DT   0.005f    /* 宏说明: IMU_SAMPLE_DT */
#define IMU_HALF_DT     (IMU_SAMPLE_DT * 0.5f)    /* 宏说明: IMU_HALF_DT */

float GZ_error = 0.0f;
param_imu imu_data;
param_Angle imu_Angle;

static float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static float exInt = 0.0f;
static float eyInt = 0.0f;
static float ezInt = 0.0f;

/*==================== 函数定义区 ====================*/
/**
 * @brief 执行imu_clampf
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param value 参数，含义请结合调用上下文与实现逻辑。
 * @param low 参数，含义请结合调用上下文与实现逻辑。
 * @param high 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
static float imu_clampf(float value, float low, float high)
{
    if(value < low) return low;
    if(value > high) return high;
    return value;
}

/**
 * @brief 执行fast_inv_sqrt
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param x 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
static float fast_inv_sqrt(float x)
{
    float halfx;
    float y;
    long i;

    if(x <= 0.0f)
    {
        return 0.0f;
    }

    halfx = 0.5f * x;
    y = x;
    i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

/**
 * @brief 获取IMU_GetValues
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
static void IMU_GetValues(void)
{
    icm20602_get_acc();
    icm20602_get_gyro();

    imu_data.AX = ((float)icm20602_acc_x) / 2048.0f;
    imu_data.AY = ((float)icm20602_acc_y) / 2048.0f;
    imu_data.AZ = ((float)icm20602_acc_z) / 2048.0f;

    imu_data.GX = ((float)icm20602_gyro_x) * 0.001064f;
    imu_data.GY = ((float)icm20602_gyro_y) * 0.001064f;
    imu_data.GZ = ((float)icm20602_gyro_z - GZ_error) * 0.001064f;

    if(fabsf(imu_data.GZ) < 0.0015f)
    {
        imu_data.GZ = 0.0f;
    }
}

/**
 * @brief 更新IMU_AHRSupdate
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param imu_temp 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
static void IMU_AHRSupdate(param_imu *imu_temp)
{
    float ax, ay, az;
    float gx, gy, gz;
    float vx, vy, vz;
    float ex, ey, ez;
    float q0, q1, q2, q3;
    float norm;

    ax = imu_temp->AX;
    ay = imu_temp->AY;
    az = imu_temp->AZ;
    gx = imu_temp->GX;
    gy = imu_temp->GY;
    gz = imu_temp->GZ;

    q0 = q[0];
    q1 = q[1];
    q2 = q[2];
    q3 = q[3];

    norm = fast_inv_sqrt(ax * ax + ay * ay + az * az);
    if(norm == 0.0f)
    {
        return;
    }

    ax *= norm;
    ay *= norm;
    az *= norm;

    vx = 2.0f * (q1 * q3 - q0 * q2);
    vy = 2.0f * (q2 * q3 + q0 * q1);
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    ex = (ay * vz - az * vy);
    ey = (az * vx - ax * vz);
    ez = (ax * vy - ay * vx);

    exInt += KI * ex;
    eyInt += KI * ey;
    ezInt += KI * ez;

    gx += KP * ex + exInt;
    gy += KP * ey + eyInt;
    gz += KP * ez + ezInt;

    q0 = q0 + (-q1 * gx - q2 * gy - q3 * gz) * IMU_HALF_DT;
    q1 = q1 + ( q0 * gx + q2 * gz - q3 * gy) * IMU_HALF_DT;
    q2 = q2 + ( q0 * gy - q1 * gz + q3 * gx) * IMU_HALF_DT;
    q3 = q3 + ( q0 * gz + q1 * gy - q2 * gx) * IMU_HALF_DT;

    norm = fast_inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if(norm == 0.0f)
    {
        return;
    }

    q[0] = q0 * norm;
    q[1] = q1 * norm;
    q[2] = q2 * norm;
    q[3] = q3 * norm;
}

/**
 * @brief 获取IMU_getEuleranAngles
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void IMU_getEuleranAngles(void)
{
    float pitch_sin;

    IMU_GetValues();
    IMU_AHRSupdate(&imu_data);

    pitch_sin = -2.0f * q[1] * q[3] + 2.0f * q[0] * q[2];
    pitch_sin = imu_clampf(pitch_sin, -1.0f, 1.0f);

    imu_Angle.Pitch = asinf(pitch_sin) * RAD_TO_DEG;
    imu_Angle.Roll = atan2f(2.0f * q[2] * q[3] + 2.0f * q[0] * q[1],
                            -2.0f * q[1] * q[1] - 2.0f * q[2] * q[2] + 1.0f) * RAD_TO_DEG;

    // Yaw from quaternion ([-180, 180])
    imu_Angle.Yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                           1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) * RAD_TO_DEG;
}

/**
 * @brief 执行IMU_qlp
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void IMU_qlp(void)
{
    int i;
    const int sample_count = 300;

    GZ_error = 0.0f;

    for(i = 0; i < sample_count; i++)
    {
        icm20602_get_gyro();
        GZ_error += (float)icm20602_gyro_z;
        system_delay_ms(5);
    }

    GZ_error /= (float)sample_count;

    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
    exInt = 0.0f;
    eyInt = 0.0f;
    ezInt = 0.0f;

    imu_Angle.Pitch = 0.0f;
    imu_Angle.Roll = 0.0f;
    imu_Angle.Yaw = 0.0f;
}






