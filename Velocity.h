#ifndef CODE_VELOCITY_H_
#define CODE_VELOCITY_H_

#include "zf_common_headfile.h"

// Longitudinal speed controller state.
// Unit conventions:
// - speed in m/s
// - duty command in motor duty ticks
// - gains in duty-per-(state unit)
/*==================== 类型定义区 ====================*/
/** @brief 对外公开的数据类型定义。 */
typedef struct
{
    float path_speed_mps;           // path planner requested speed
    float ideal_speed_mps;          // speed after shaping/filtering (currently same as target)
    float measured_speed_mps;       // measured vehicle speed
    float speed_units;              // reserved raw speed unit channel
    float roll_boost_gain;          // extra speed gain by |roll| to preserve momentum
    float roughness_slowdown_gain;  // slowdown gain by roughness estimate
    float speed_kp;                 // speed loop proportional gain
    float speed_ki;                 // speed loop integral gain
    float speed_kd;                 // speed loop derivative gain
    float feedforward_gain;         // open-loop duty per target speed
    float integral_limit;           // anti-windup clamp
    float integral;                 // integral accumulator
    float prev_error;               // previous speed error
    int16 duty_cmd;                 // final duty command
} velocity_ctrl_t;

extern velocity_ctrl_t g_velocity_ctrl;

/*==================== 接口声明区 ====================*/
/**
 * @brief 初始化Velocity_Init（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Velocity_Init(void);
/**
 * @brief 设置Velocity_Reset（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Velocity_Reset(void);

// Build final speed target by fusing path speed + body attitude + road roughness.
/**
 * @brief 获取Velocity_BuildTarget（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param base_speed_mps 参数，含义请结合调用上下文与实现逻辑。
 * @param roll_deg 参数，含义请结合调用上下文与实现逻辑。
 * @param roughness 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
float Velocity_BuildTarget(float base_speed_mps, float roll_deg, float roughness);

// Compatibility wrapper for old call sites.
/**
 * @brief 计算Velocity_calculate（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param base_speed 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
float Velocity_calculate(float base_speed);

// Run speed PI(D) update and return duty command.
/**
 * @brief 更新Velocity_Update（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param target_speed_mps 参数，含义请结合调用上下文与实现逻辑。
 * @param measured_speed_mps 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
int16 Velocity_Update(float target_speed_mps, float measured_speed_mps);

#endif /* CODE_VELOCITY_H_ */


