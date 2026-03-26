#include "Velocity.h"

/*==================== 宏定义区 ====================*/
#define VELOCITY_LOOP_DT          (0.005f)    /* 宏说明: VELOCITY_LOOP_DT */
#define VELOCITY_DUTY_LIMIT       (9000.0f)    /* 宏说明: VELOCITY_DUTY_LIMIT */
#define VELOCITY_TARGET_SPEED_MAX (3.5f)    /* 宏说明: VELOCITY_TARGET_SPEED_MAX */

velocity_ctrl_t g_velocity_ctrl;

// Clamp helper to keep controller states in safe range.
/*==================== 函数定义区 ====================*/
/**
 * @brief 执行velocity_clampf
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param value 参数，含义请结合调用上下文与实现逻辑。
 * @param low 参数，含义请结合调用上下文与实现逻辑。
 * @param high 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
static float velocity_clampf(float value, float low, float high)
{
    if(value < low)
    {
        return low;
    }
    if(value > high)
    {
        return high;
    }
    return value;
}

/**
 * @brief 初始化Velocity_Init
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Velocity_Init(void)
{
    memset(&g_velocity_ctrl, 0, sizeof(g_velocity_ctrl));

    // Target shaping gains.
    g_velocity_ctrl.roll_boost_gain = 0.05f;
    g_velocity_ctrl.roughness_slowdown_gain = 0.20f;

    // Speed PI(D) gains and open-loop feed-forward.
    g_velocity_ctrl.speed_kp = 1800.0f;
    g_velocity_ctrl.speed_ki = 0.0f;
    g_velocity_ctrl.speed_kd = 0.0f;
    g_velocity_ctrl.feedforward_gain = 2600.0f;//
    g_velocity_ctrl.integral_limit = 2500.0f;
}

/**
 * @brief 设置Velocity_Reset
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Velocity_Reset(void)
{
    g_velocity_ctrl.path_speed_mps = 0.0f;
    g_velocity_ctrl.ideal_speed_mps = 0.0f;
    g_velocity_ctrl.measured_speed_mps = 0.0f;
    g_velocity_ctrl.speed_units = 0.0f;
    g_velocity_ctrl.integral = 0.0f;
    g_velocity_ctrl.prev_error = 0.0f;
    g_velocity_ctrl.duty_cmd = 0;
}

/**
 * @brief 获取Velocity_BuildTarget
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param base_speed_mps 参数，含义请结合调用上下文与实现逻辑。
 * @param roll_deg 参数，含义请结合调用上下文与实现逻辑。
 * @param roughness 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
float Velocity_BuildTarget(float base_speed_mps, float roll_deg, float roughness)
{
    float slowdown_ratio;
    float target_speed;

    // 1) Add a mild boost on large roll to preserve cornering momentum.
    target_speed = base_speed_mps + fabsf(roll_deg) * g_velocity_ctrl.roll_boost_gain;

    // 2) Reduce speed when road roughness estimate increases.
    slowdown_ratio = 1.0f - velocity_clampf(roughness * g_velocity_ctrl.roughness_slowdown_gain, 0.0f, 0.45f);
    target_speed *= slowdown_ratio;

    // 3) Keep target in controller-supported range.
    return velocity_clampf(target_speed, 0.0f, VELOCITY_TARGET_SPEED_MAX);
}

/**
 * @brief 计算Velocity_calculate
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param base_speed 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
float Velocity_calculate(float base_speed)
{
    // Legacy helper retained for compatibility.
    return Velocity_BuildTarget(base_speed, imu_Angle.Roll, 0.0f);
}

/**
 * @brief 更新Velocity_Update
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param target_speed_mps 参数，含义请结合调用上下文与实现逻辑。
 * @param measured_speed_mps 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
int16 Velocity_Update(float target_speed_mps, float measured_speed_mps)
{
    float error;
    float derivative;
    float output;

    g_velocity_ctrl.path_speed_mps = target_speed_mps;
    g_velocity_ctrl.ideal_speed_mps = target_speed_mps;
    g_velocity_ctrl.measured_speed_mps = measured_speed_mps;

    // Near-zero target: stop command and clear integrator once vehicle settles.
    if(target_speed_mps < 0.05f)
    {
        if(fabsf(measured_speed_mps) < 0.05f)
        {
            Velocity_Reset();
        }
        g_velocity_ctrl.duty_cmd = 0;
        return 0;
    }

    error = target_speed_mps - measured_speed_mps;
    derivative = (error - g_velocity_ctrl.prev_error) / VELOCITY_LOOP_DT;

    // Integral term with anti-windup clamp.
    g_velocity_ctrl.integral += error * g_velocity_ctrl.speed_ki * VELOCITY_LOOP_DT;
    g_velocity_ctrl.integral = velocity_clampf(g_velocity_ctrl.integral,
                                               -g_velocity_ctrl.integral_limit,
                                               g_velocity_ctrl.integral_limit);

    // Duty = feed-forward + PI(D).
    output = target_speed_mps * g_velocity_ctrl.feedforward_gain
           + error * g_velocity_ctrl.speed_kp
           + g_velocity_ctrl.integral
           + derivative * g_velocity_ctrl.speed_kd;

    output = velocity_clampf(output, 0.0f, VELOCITY_DUTY_LIMIT);

    g_velocity_ctrl.prev_error = error;
    g_velocity_ctrl.duty_cmd = (int16)output;

    return g_velocity_ctrl.duty_cmd;
}


