#include "Menu.h"

#define MENU_PAGE_MAX                 (3)     // 菜单最大页面数
#define AUTO_LOOP_DT                  (0.005f)// 自动控制周期（5ms）
#define AUTO_DEG_TO_RAD               (0.01745329252f)// 角度转换：度→弧度
#define AUTO_SPEED_SCALE_MPS_PER_UNIT (0.0010f)// 速度转换：原始单位→m/s
#define AUTO_RIGHT_MOTOR_SIGN         (-1.0f)// 右电机方向修正（符号）
#define AUTO_TILT_STOP_DEG            (30.0f)// 倾斜保护阈值：超过该角度停止运动
#define AUTO_YAW_FUSION_GAIN_MIN      (0.010f)// 偏航融合增益最小值（抗干扰）
#define AUTO_YAW_FUSION_GAIN_MAX      (0.060f)// 偏航融合增益最大值（快速收敛）
#define AUTO_NAV_CONFIDENCE_MIN       (0.35f)// 导航置信度最小值（低于此值停止路径跟踪）

// 自动运行状态枚举
#define AUTO_STATE_IDLE               (0)// 空闲状态：未运行
#define AUTO_STATE_RUNNING            (1)// 运行状态：正在执行路径跟踪
#define AUTO_STATE_FINISHED           (2)// 完成状态：已完成路径跟踪

// 驱动模式枚举
#define DRIVE_MODE_NONE               (0)// 无驱动模式
#define DRIVE_MODE_TEACH              (1)// 示教模式：记录路径点
#define DRIVE_MODE_REPLAY             (2)// 回放模式：跟踪示教路径

// 示教点结构体定义
#define TEACH_POINT_MAX               (160)// 示教点最大数量
#define TEACH_SAMPLE_TICK             (4)// 示教采样周期：4个控制周期（20ms）采样一次
#define TEACH_SAMPLE_DIST_M           (0.10f)// 示教采样距离：每隔0.10m采样一次
#define TEACH_MANUAL_SPEED_STEP       (0.12f)// 示教手动速度调整步长：每次调整0.12m/s
#define TEACH_MANUAL_SPEED_MAX        (2.80f)// 示教手动速度最大值：2.80m/s
#define TEACH_TURN_STEP_DEG           (8.0f)// 示教转向调整步长：每次调整8度
#define REPLAY_REACH_DIST_M           (0.18f)// 回放路径点到达判定距离：0.18m

// 自动导航状态结构体定义
typedef struct
{
    float x_m;// 位置X坐标（米）
    float y_m;// 位置Y坐标（米）
    float distance_m;// 累计行驶距离（米）

    float yaw_deg;// 当前偏航角（度）
    float yaw_origin_abs_deg;// 原始偏航角绝对值（度）
    float yaw_bias_dps;// 偏航角速率偏置（度/秒）
    float yaw_rate_dps;// 当前偏航角速率（度/秒）
    float yaw_abs_last_deg;// 上一周期偏航角绝对值（度）
    float yaw_ahrs_deg;// AHRS融合后的偏航角（度）

    float nav_confidence;// 导航置信度
    float speed_mps;// 当前速度（m/s）
    float speed_raw_mps;// 原始速度（m/s）
    float speed_units;// 速度单位（原始单位）
    float roughness;// 道路粗糙度
    float accel_norm_g;// 归一化加速度

    float target_heading_deg;// 目标航向角（度）
    float target_speed_mps;// 目标速度（m/s）
    float path_error_m;// 路径误差（米）
    int16 motor_duty_cmd;// 电机占空比命令

    float manual_speed_cmd;// 示教手动速度命令（m/s）

    uint8 auto_state;// 自动运行状态
    uint8 drive_mode;// 驱动模式

    uint16 teach_point_count;// 示教点数量
    uint16 replay_index;// 回放索引
} auto_nav_state_t;

static auto_nav_state_t g_auto_nav;// 全局自动导航状态变量
static char g_status_text[24] = "READY";// 状态文本显示缓冲区

static float g_teach_x[TEACH_POINT_MAX];// 示教点X坐标数组
static float g_teach_y[TEACH_POINT_MAX];// 示教点Y坐标数组
static float g_teach_speed[TEACH_POINT_MAX];// 示教点速度数组

// 将输入值限制在指定范围内
static float menu_clampf(float value, float low, float high)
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

// 将角度限制在-180到180度范围内
static float menu_wrap_deg(float angle_deg)
{
    while(angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while(angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

// 计算目标角度与当前角度的差值，并进行范围包装
static float menu_angle_diff(float target_deg, float current_deg)
{
    return menu_wrap_deg(target_deg - current_deg);// 计算目标角度与当前角度的差值，并进行范围包装
}

// 计算向量(dx, dy)的角度（度）
static float menu_deg_from_vec(float dx, float dy)
{
    return atan2f(dy, dx) * RAD_TO_DEG;// 计算向量(dx, dy)的角度（度）
}

// 计算导航置信度，基于道路粗糙度和倾斜角度的惩罚值
static float menu_calc_nav_confidence(float roughness, float roll_deg)
{
    float penalty;// 置信度惩罚值

    penalty = menu_clampf(roughness * 0.10f, 0.0f, 0.45f)
            + menu_clampf(fabsf(roll_deg) * 0.010f, 0.0f, 0.35f);// 置信度惩罚由道路粗糙度和倾斜角度共同决定，分别按比例计算并限制在一定范围内

    return 1.0f - menu_clampf(penalty, 0.0f, 1.0f - AUTO_NAV_CONFIDENCE_MIN);// 最终置信度为1减去惩罚值，确保不低于AUTO_NAV_CONFIDENCE_MIN
}
// 获取当前自动运行状态的文本描述
static const char *menu_get_state_name(void)// 获取当前自动运行状态的文本描述
{
    switch(g_auto_nav.auto_state)// 根据当前自动运行状态返回对应的文本描述
    {
        case AUTO_STATE_RUNNING:  return "RUN  ";// 运行状态
        case AUTO_STATE_FINISHED: return "DONE ";// 完成状态
        default:                  return "IDLE ";// 空闲状态
    }
}
// 获取当前驱动模式的文本描述
static const char *menu_get_drive_name(void)
{
    switch(g_auto_nav.drive_mode)
    {
        case DRIVE_MODE_TEACH:  return "TEACH ";// 示教模式
        case DRIVE_MODE_REPLAY: return "REPLAY";// 回放模式
        default:                return "NONE  ";// 无驱动模式
    }
}

// 更新状态文本显示，包含自动运行状态和驱动模式
static void menu_set_status(const char *text)
{
    size_t index;// 文本索引变量

    // 将状态文本缓冲区清空为全空格，保留最后一个字符用于字符串结束符
    memset(g_status_text, ' ', sizeof(g_status_text) - 1);
    // 确保状态文本以空字符结尾，防止字符串溢出
    g_status_text[sizeof(g_status_text) - 1] = '\0';

    // 将输入文本复制到状态文本缓冲区，直到遇到字符串结束符或达到缓冲区限制
    for(index = 0; index < sizeof(g_status_text) - 1 && text[index] != '\0'; ++index)
    {
        g_status_text[index] = text[index];
    }
}

// 获取当前状态文本，用于显示在界面上
static void menu_apply_motor_duty(int16 vehicle_duty)
{
    int16 native_right_duty;// 右电机占空比命令（原始单位）

    // 将输入的车辆占空比命令限制在0到9000之间，确保不超过电机控制的安全范围
    vehicle_duty = (int16)menu_clampf((float)vehicle_duty, 0.0f, 9000.0f);
    // 计算右电机的原始占空比命令，考虑右电机的方向修正
    native_right_duty = (int16)(AUTO_RIGHT_MOTOR_SIGN * (float)vehicle_duty);
    // 单后驱车型：左电机固定为0，仅向右电机下发驱动占空比。
    small_driver_set_duty(0, native_right_duty);
}


// 获取车辆速度反馈（原始单位），/??并进行方向修正??/
static float menu_get_vehicle_speed_units(void)
{
    float right_vehicle_units;// 右电机速度（原始单位）
    right_vehicle_units = (float)motor_value.receive_right_speed_data;
//    // 从接收的数据中获取右电机的速度值，并根据右电机的方向修正符号，得到车辆的速度反馈（原始单位）
//    right_vehicle_units = AUTO_RIGHT_MOTOR_SIGN * (float)motor_value.receive_right_speed_data;
    return right_vehicle_units;// 返回车辆速度反馈（原始单位）
}

// 该函数用于将局部航向角应用到全局导航状态中，并更新平衡控制器的目标偏航角
static void menu_apply_heading_target(float heading_local_deg)
{  
    // 将局部航向角限制在-180到180度范围内，并赋值给全局导航状态的目标航向角
    g_auto_nav.target_heading_deg = menu_wrap_deg(heading_local_deg);
    // 更新平衡控制器的目标偏航角为全局导航状态的目标航向角，确保平衡控制器以正确的航向进行控制
    g_balance_ctrl.turn_rate_cmd = 0.0f;
    g_balance_ctrl.target_yaw_deg = menu_wrap_deg(g_auto_nav.yaw_origin_abs_deg + g_auto_nav.target_heading_deg);
}

// 该函数用于将电机占空比命令应用到车辆控制中，并通过底层接口下发给电机驱动器
static void menu_reset_estimator(void)
{// 重置全局导航状态中的位置、距离、速度等估计值，确保导航系统从一个已知的初始状态开始运行
    g_auto_nav.x_m = 0.0f;// 位置X坐标重置为0米
    g_auto_nav.y_m = 0.0f;
    g_auto_nav.distance_m = 0.0f;

    g_auto_nav.yaw_deg = 0.0f;// 当前偏航角重置为0度
    g_auto_nav.yaw_origin_abs_deg = imu_Angle.Yaw;// 原始偏航角绝对值重置为当前IMU测量的偏航角，作为导航的参考起点
    g_auto_nav.yaw_bias_dps = 0.0f;// 偏航角速率偏置重置为0度/秒
    g_auto_nav.yaw_rate_dps = 0.0f;// 当前偏航角速率重置为0度/秒
    g_auto_nav.yaw_abs_last_deg = imu_Angle.Yaw;// 上一周期偏航角绝对值重置为当前IMU测量的偏航角，作为导航的参考起点
    g_auto_nav.yaw_ahrs_deg = 0.0f;// AHRS融合后的偏航角重置为0度
    g_auto_nav.nav_confidence = 1.0f;// 导航置信度重置为1.0，表示完全可信

    g_auto_nav.speed_mps = 0.0f;// 当前速度重置为0米/秒
    g_auto_nav.speed_raw_mps = 0.0f;// 原始速度重置为0米/秒
    g_auto_nav.speed_units = 0.0f;// 速度单位重置为0，表示没有有效的速度反馈
    g_auto_nav.roughness = 0.0f;// 道路粗糙度重置为0，表示没有检测到道路粗糙度
    g_auto_nav.accel_norm_g = 1.0f;// 归一化加速度重置为1g，表示静止状态

    g_auto_nav.target_heading_deg = 0.0f;// 目标航向角重置为0度，表示默认朝向
    g_auto_nav.target_speed_mps = 0.0f;// 目标速度重置为0米/秒，表示不运动
    g_auto_nav.path_error_m = 0.0f;// 路径误差重置为0米，表示在路径上
    g_auto_nav.motor_duty_cmd = 0;// 电机占空比命令重置为0，表示不驱动

    Velocity_Reset();// 重置速度控制器的状态，确保速度控制从一个已知的初始状态开始运行
    menu_apply_heading_target(0.0f);// 将目标航向角重置为0度，确保导航系统以默认朝向开始运行
}

// 该函数用于在发生异常或需要停止运动时，安全地停止车辆并更新状态显示
static void menu_stop_motion(const char *reason)
{
    // 将全局导航状态设置为IDLE状态，表示车辆处于空闲状态，不进行路径跟踪
    g_auto_nav.auto_state = AUTO_STATE_IDLE;
    g_auto_nav.drive_mode = DRIVE_MODE_NONE;// 将驱动模式设置为NONE，表示没有有效的驱动模式
    g_auto_nav.target_speed_mps = 0.0f;// 将目标速度设置为0米/秒，表示停止运动
    g_auto_nav.manual_speed_cmd = 0.0f;// 将示教手动速度命令设置为0米/秒，确保示教模式下也停止运动
    g_auto_nav.motor_duty_cmd = 0;// 将电机占空比命令设置为0，确保电机停止驱动

    Balance_SetMode(BALANCE_MODE_THREE_LOOP);// 将平衡控制模式设置为三环模式，确保在停止运动时仍然保持平衡控制的稳定性
    Velocity_Reset();//`重置速度控制器的状态，确保速度控制在停止运动时处于一个已知的初始状态
    menu_apply_heading_target(g_auto_nav.yaw_deg);// 将当前偏航角作为目标航向角，确保在停止运动时保持当前朝向
    menu_apply_motor_duty(0);// 将电机占空比命令设置为0，确保电机停止驱动
    menu_set_status(reason);// 更新状态文本显示，显示停止运动的原因
}

// 该函数用于在完成路径跟踪后，安全地停止车辆并更新状态显示
static void menu_finish_replay(void)
{
    // 将全局导航状态设置为FINISHED状态，表示路径跟踪已完成
    g_auto_nav.auto_state = AUTO_STATE_FINISHED;
    // 将驱动模式设置为NONE，表示没有有效的驱动模式
    g_auto_nav.drive_mode = DRIVE_MODE_NONE;
    // 将目标速度设置为0米/秒，表示停止运动
    g_auto_nav.target_speed_mps = 0.0f;
    // 将示教手动速度命令设置为0米/秒，确保示教模式下也停止运动
    g_auto_nav.manual_speed_cmd = 0.0f;
    // 将电机占空比命令设置为0，确保电机停止驱动
    g_auto_nav.motor_duty_cmd = 0;
    // 将平衡控制模式设置为三环模式，确保在停止运动时仍然保持平衡控制的稳定性
    Balance_SetMode(BALANCE_MODE_THREE_LOOP);
    // 重置速度控制器的状态，确保速度控制在停止运动时处于一个已知的初始状态
    Velocity_Reset();
    // 将当前偏航角作为目标航向角，确保在停止运动时保持当前朝向
    menu_apply_heading_target(g_auto_nav.yaw_deg);
    // 将电机占空比命令设置为0，确保电机停止驱动
    menu_apply_motor_duty(0);
    // 更新状态文本显示，显示路径跟踪完成的状态
    menu_set_status("REPLAY DONE");
}

// 该函数用于清除示教点数据，重置示教点数组和计数器
static void menu_teach_clear_points(void)
{
    // 将示教点数组中的X坐标、Y坐标和速度数据全部清零，确保没有残留的示教点数据
    memset(g_teach_x, 0, sizeof(g_teach_x));
    // 将示教点数组中的Y坐标数据全部清零，确保没有残留的示教点数据
    memset(g_teach_y, 0, sizeof(g_teach_y));
    // 将示教点数组中的速度数据全部清零，确保没有残留的示教点数据
    memset(g_teach_speed, 0, sizeof(g_teach_speed));
    // 将示教点计数器重置为0，表示当前没有有效的示教点
    g_auto_nav.teach_point_count = 0;
}

// 该函数用于将一个示教点添加到示教点数组中，并更新 示教点 计数器
// 输入参数包括示教点的X坐标、Y坐标和速度，函数会将这些数据存储在全局示教点数组中，
// 并确保不超过最大示教点数量的限制
// 该函数还会对输入的速度进行限制，确保示教点的速度不超过预设的最大值
// 该函数在示教过程中被调用，用于记录示教路径上的关键点，以便后续的路径回放和跟踪使用
static void menu_teach_push_point(float x_m, float y_m, float speed_mps)
{  
    // 定义一个局部变量idx，用于存储当前示教点的索引位置
    uint16 idx;
    // 检查当前示教点数量是否已经达到最大限制，如果已经达到，则不再添加新的示教点，直接返回
    if(g_auto_nav.teach_point_count >= TEACH_POINT_MAX)
    {
        return;
    }
// 将输入的示教点数据存储在全局示教点数组中，使用当前示教点数量作为索引位置
    idx = g_auto_nav.teach_point_count;
    g_teach_x[idx] = x_m;/// 将输入的X坐标存储在示教点数组中
    g_teach_y[idx] = y_m;// 将输入的Y坐标存储在示教点数组中
    // 将输入的速度进行限制，并存储在示教点数组中，确保示教点的速度不超过预设的最大值
    g_teach_speed[idx] = menu_clampf(speed_mps, 0.0f, TEACH_MANUAL_SPEED_MAX);
    // 将示教点计数器加1，表示已经成功添加了一个新的示教点
    g_auto_nav.teach_point_count = (uint16)(idx + 1);
}

// 该函数用于根据当前的自动导航状态和示教点数据，判断是否需要记录一个新的示教点，
// 并在必要时将当前状态作为一个新的示教点添加到示教点数组中
// 输入参数force_write用于强制记录一个示教点，通常在开始示教或需要立即记录当前状态时调用
static void menu_teach_record_point_if_needed(uint8 force_write)
{
    float dx;// 位置X坐标与最后一个示教点的差值
    float dy;// 位置Y坐标与最后一个示教点的差值
    float dist;// 当前位置与最后一个示教点的距离
    static uint8 sample_div = 0;// 静态变量，用于示教采样周期的计数

    // 如果force_write参数为真，表示需要强制记录一个示教点，
    //此时直接将当前状态作为一个新的示教点添加到示教点数组中，并重置采样计数器
    if(force_write)
    {  // 强制记录一个示教点，通常在开始示教或需要立即记录当前状态时调用
        menu_teach_push_point(g_auto_nav.x_m, g_auto_nav.y_m, g_auto_nav.speed_mps);
        sample_div = 0;// 重置示教采样周期的计数器，确保下一个示教点的记录按照正常的采样周期进行
        return;// 直接将当前状态作为一个新的示教点添加到示教点数组中，并重置采样计数器
    }
    // 如果当前没有任何示教点，表示这是第一个示教点，直接记录当前状态作为第一个示教点，并重置采样计数器
    if(g_auto_nav.teach_point_count == 0)
    {
            // 如果当前没有任何示教点，表示这是第一个示教点，直接记录当前状态作为第一个示教点，并重置采样计数器
        menu_teach_push_point(g_auto_nav.x_m, g_auto_nav.y_m, g_auto_nav.speed_mps);
        // 将当前状态作为第一个示教点添加到示教点数组中，并重置采样计数器，确保后续的示教点记录按照正常的采样周期进行
        sample_div = 0;
        return;
    }
    // 如果当前已经有示教点，首先将采样计数器加1，并判断是否达到了示教采样周期的要求，如果没有达到，则直接返回，不记录新的示教点
    sample_div++;
    if(sample_div < TEACH_SAMPLE_TICK)
    {
        return;
    }
    sample_div = 0;//如果达到了示教采样周期的要求，重置采样计数器，并计算当前位置与最后一个示教点之间的距离，如果距离超过了预设的示教采样距离，则将当前状态作为一个新的示教点添加到示教点数组中

    dx = g_auto_nav.x_m - g_teach_x[g_auto_nav.teach_point_count - 1];
    dy = g_auto_nav.y_m - g_teach_y[g_auto_nav.teach_point_count - 1];
    dist = sqrtf(dx * dx + dy * dy);
// 如果距离超过了预设的示教采样距离，则将当前状态作为一个新的示教点添加到示教点数组中，确保示教路径上记录的点之间有足够的空间分布，以便后续的路径回放和跟踪使用
    if(dist >= TEACH_SAMPLE_DIST_M)
    {
        menu_teach_push_point(g_auto_nav.x_m, g_auto_nav.y_m, g_auto_nav.speed_mps);
    }
}

// 该函数用于开始示教模式，初始化导航状态并设置相关参数，以便记录示教路径
static void menu_start_teach(void)
{// 开始示教模式，初始化导航状态并设置相关参数，以便记录示教路径
    menu_reset_estimator();
    // 清除现有的示教点数据，确保示教路径从一个干净的状态开始记录
    menu_teach_clear_points();
    // 强制记录一个示教点，确保示教路径的起点被记录下来，作为后续路径回放和跟踪的参考
    menu_teach_record_point_if_needed(1);
// 设置示教手动速度命令为一个默认值，确保在示教过程中有一个合理的初始速度，便于操作和记录示教路径
    g_auto_nav.manual_speed_cmd = 0.8f;
    g_auto_nav.replay_index = 0;// 将回放索引重置为0，确保后续的路径回放从第一个示教点开始
    g_auto_nav.drive_mode = DRIVE_MODE_TEACH;// 将驱动模式设置为TEACH，表示当前处于示教模式
    g_auto_nav.auto_state = AUTO_STATE_RUNNING;// 将自动运行状态设置为RUNNING，表示示教模式正在运行

    Balance_SetEnable(1);// 启用平衡控制，确保在示教过程中车辆能够保持平衡
    Balance_SetMode(BALANCE_MODE_THREE_LOOP);// 将平衡控制模式设置为三环模式，确保在示教过程中车辆能够获得更稳定的平衡控制效果

    g_balance_ctrl.target_roll_deg = 0.0f;// 将平衡控制器的目标滚转角设置为0度，确保在示教过程中车辆保持水平状态
    g_balance_ctrl.target_roll_rate_dps = 0.0f;// 将平衡控制器的目标滚转角速率设置为0度/秒，确保在示教过程中车辆保持稳定状态
    menu_apply_heading_target(g_auto_nav.yaw_deg);// 将当前偏航角作为目标航向角，确保在示教过程中车辆以当前朝向进行控制
    menu_set_status("TEACH RUN");// 更新状态文本显示，显示示教模式正在运行的状态
}

// 该函数用于开始路径回放模式，初始化导航状态并设置相关参数，以便按照示教路径进行跟踪
static void menu_start_replay(void)
{ // 开始路径回放模式，初始化导航状态并设置相关参数，以便按照示教路径进行跟踪
    if(g_auto_nav.teach_point_count < 2)
    {//如果示教点数量不足以进行路径回放（至少需要两个点），则无法开始回放模式，直接更新状态显示并返回
        menu_set_status("NO PATH");
        return;
    }
// 重置导航状态的估计值，确保路径回放从一个已知的初始状态开始运行
    menu_reset_estimator();
// 将回放索引重置为1，确保路径回放从第一个示教点开始（索引0是起点），并设置驱动模式和自动运行状态，表示路径回放正在运行
    g_auto_nav.replay_index = 1;
    g_auto_nav.drive_mode = DRIVE_MODE_REPLAY;// 将驱动模式设置为REPLAY，表示当前处于路径回放模式
    g_auto_nav.auto_state = AUTO_STATE_RUNNING;// 将自动运行状态设置为RUNNING，表示路径回放正在运行

    Balance_SetEnable(1);// 启用平衡控制，确保在路径回放过程中车辆能够保持平衡
    Balance_SetMode(BALANCE_MODE_THREE_LOOP);// 将平衡控制模式设置为三环模式，确保在路径回放过程中车辆能够获得更稳定的平衡控制效果

    g_balance_ctrl.target_roll_deg = 0.0f;// 将平衡控制器的目标滚转角设置为0度，确保在路径回放过程中车辆保持水平状态
    g_balance_ctrl.target_roll_rate_dps = 0.0f;// 将平衡控制器的目标滚转角速率设置为0度/秒，确保在路径回放过程中车辆保持稳定状态
    menu_set_status("REPLAY RUN");// 更新状态文本显示，显示路径回放模式正在运行的状态
}

// 该函数用于在路径回放模式下，根据当前的导航状态和示教点数据，计算目标航向角和目标速度，并更新导航状态以跟踪示教路径
// 该函数会根据当前的回放索引，计算当前位置与当前示教点之间的距离，并判断是否需要切换到下一个示教点，确保路径跟踪的连续性和准确性
// 该函数还会根据当前示教点的速度数据，计算目标速度，并应用到导航状态中，以便车辆能够按照示教路径的速度进行跟踪
// 该函数在路径回放模式下被周期性调用，用于实时更新导航状态并控制车辆按照示教路径进行跟踪
static void menu_replay_step(void)
{
    uint16 idx;
    float dx;
    float dy;
    float dist;
    float heading_deg;
    float base_speed_mps;

    idx = g_auto_nav.replay_index;
    if(idx >= g_auto_nav.teach_point_count)
    {
        menu_finish_replay();
        return;
    }

    dx = g_teach_x[idx] - g_auto_nav.x_m;
    dy = g_teach_y[idx] - g_auto_nav.y_m;
    dist = sqrtf(dx * dx + dy * dy);

    while(dist < REPLAY_REACH_DIST_M && idx + 1 < g_auto_nav.teach_point_count)
    {
        idx++;
        dx = g_teach_x[idx] - g_auto_nav.x_m;
        dy = g_teach_y[idx] - g_auto_nav.y_m;
        dist = sqrtf(dx * dx + dy * dy);
    }

    g_auto_nav.replay_index = idx;
    g_auto_nav.path_error_m = dist;

    if(idx == g_auto_nav.teach_point_count - 1 && dist < REPLAY_REACH_DIST_M)
    {
        menu_finish_replay();
        return;
    }

    heading_deg = menu_deg_from_vec(dx, dy);
    menu_apply_heading_target(heading_deg);

    base_speed_mps = g_teach_speed[idx];
    base_speed_mps = menu_clampf(base_speed_mps, 0.25f, TEACH_MANUAL_SPEED_MAX);

    if(idx + 1 >= g_auto_nav.teach_point_count)
    {
        base_speed_mps *= 0.65f;
    }

    g_auto_nav.target_speed_mps = Velocity_BuildTarget(base_speed_mps, imu_Angle.Roll, g_auto_nav.roughness);
}

// 该函数用于初始化菜单系统，重置导航状态并设置初始参数，以便进入准备状态
// 该函数会在系统启动时被调用，确保导航系统处于一个已知的初始状态，并准备好接受用户输入进行示教或路径回放
// 该函数还会从存储中读取示教点数据，确保在系统重启后能够恢复之前的示教路径，提供连续的用户体验
void Menu_Init(void)
{
    // 将全局导航状态变量清零，确保所有状态值都被初始化为默认值，避免未定义的行为
    memset(&g_auto_nav, 0, sizeof(g_auto_nav));
    // 初始化平衡控制器的参数，确保平衡控制器从一个已知的初始状态开始运行
    Velocity_Init();
    Balance_SetEnable(1);// 启用平衡控制，确保系统能够保持平衡状态
// 从存储中读取示教点数据，确保在系统重启后能够恢复之前的示教路径，提供连续的用户体验
    menu_teach_clear_points();
    // 从存储中读取示教点数据，确保在系统重启后能够恢复之前的示教路径，提供连续的用户体验
    g_auto_nav.teach_point_count = FLASH_teach_read(g_teach_x, g_teach_y, g_teach_speed, TEACH_POINT_MAX);
// 初始化参数页面和调整方向的计数器，确保菜单系统从一个已知的初始状态开始，准备好接受用户输入进行参数调整
    param_page = 0;// 参数页面重置为0，表示默认显示第一个参数页面
    k = 0;// 调整方向的计数器重置为0，确保参数调整从一个已知的初始状态开始

// 根据读取的示教点数量，更新状态文本显示，如果有有效的示教路径，则显示"PATH READY"，否则显示"READY"，提示用户当前的系统状态
    menu_set_status(g_auto_nav.teach_point_count > 1 ? "PATH READY" : "READY");
    menu_reset_estimator();// 重置导航状态的估计值，确保系统从一个已知的初始状态开始运行
    menu_apply_motor_duty(0);// 将电机占空比命令设置为0，确保电机在初始化时不驱动
}

// 该函数用于处理用户输入的按键，根据当前的参数页面和按键类型，调整相应的参数值或执行特定的操作
// 该函数会根据按键的不同，执行参数调整、示教点记录、路径回放控制等操作，确保用户能够通过按键交互来调整系统参数和控制示教路径的记录与回放
// 该函数还会根据当前的自动导航状态和驱动模式，判断是否需要停止运动或执行其他安全操作，确保系统在不同状态下的安全性和稳定性
// 该函数在用户按键事件发生时被调用，用于实时处理用户输入并更新系统状态和参数，以便提供一个交互式的菜单系统，允许用户调整参数、记录示教点和控制路径回放
// 输入参数key表示用户按下的按键类型，函数会根据按键类型和当前状态执行相应的操作
// 例如，按键1用于切换调整方向，按键2-5用于调整不同的参数值，按键6用于切换参数页面，按键3和5在回放模式下用于停止运动，等等
// 该函数还会根据当前的自动导航状态和驱动模式，判断是否需要执行特定的操作，例如在回放模式下按键3和5用于停止运动，在示教模式下按键2-5用于调整示教手动速度和目标航向角等参数
// 该函数通过一系列的条件判断和参数调整，确保用户能够通过按键交互来控制系统的行为，并提供一个灵活的菜单系统来调整参数和控制示教路径的记录与回放
// 该函数还会更新状态文本显示，提示用户当前的操作和系统状态，例如在调整参数时显示相应的参数名称，在停止运动时显示停止原因，在路径回放完成时显示完成状态等，提供一个直观的用户界面反馈
void Menu_HandleKey(uint8 key)
{
    int direction;// 参数调整的方向，1表示增加，-1表示减少

    if(KEY_NONE == key)
    {
        return;
    }

    if(KEY_6 == key)
    {
        param_page ++;
        if(param_page > MENU_PAGE_MAX)
        {
            param_page = 0;
        }
        return;
    }

    if(AUTO_STATE_RUNNING == g_auto_nav.auto_state && DRIVE_MODE_REPLAY == g_auto_nav.drive_mode)
    {
        if(KEY_3 == key || KEY_5 == key)
        {
            menu_stop_motion("REPLAY STOP");
        }
        return;
    }

    direction = ((k & 1) == 0) ? 1 : -1;   //按位与

    if(param_page != 3 && KEY_1 == key)
    {
        k ++;
        return;
    }

    switch(param_page)
    {
        case 0:
        {
            switch(key)
            {
                case KEY_2: g_balance_ctrl.angle_pd.kp = menu_clampf(g_balance_ctrl.angle_pd.kp + 0.5f * direction, 0.0f, 400.0f); break;
                case KEY_3: g_balance_ctrl.angle_pd.kd = menu_clampf(g_balance_ctrl.angle_pd.kd + 0.0001f * direction, 0.0f, 1.0f); break;
                case KEY_4: g_balance_ctrl.rate_pd.kp  = menu_clampf(g_balance_ctrl.rate_pd.kp  + 0.001f * direction, 0.0f, 10.0f); break;
                case KEY_5: g_balance_ctrl.rate_pd.kd  = menu_clampf(g_balance_ctrl.rate_pd.kd  + 0.00001f * direction, 0.0f, 1.0f); break;
                default: break;
            }
            menu_set_status("BALANCE TUNE");
        } break;

        case 1:
        {
            switch(key)
            {
                case KEY_2: g_balance_ctrl.turn_pd.kp         = menu_clampf(g_balance_ctrl.turn_pd.kp + 0.05f * direction, 0.0f, 10.0f); break;
                case KEY_3: g_balance_ctrl.turn_pd.kd         = menu_clampf(g_balance_ctrl.turn_pd.kd + 0.002f * direction, 0.0f, 2.0f); break;
                case KEY_4: g_balance_ctrl.direct_servo_pd.kp = menu_clampf(g_balance_ctrl.direct_servo_pd.kp + 0.2f * direction, 0.0f, 30.0f); break;
                case KEY_5: g_balance_ctrl.direct_servo_pd.kd = menu_clampf(g_balance_ctrl.direct_servo_pd.kd + 0.005f * direction, 0.0f, 5.0f); break;
                default: break;
            }
            menu_set_status("TURN TUNE");
        } break;

        case 2:
        {
            switch(key)
            {
                case KEY_2: FLASH_write();             menu_set_status("FLASH SAVE"); break;
                case KEY_3: clear_flash_data();        menu_set_status("FLASH CLEAR"); break;
                case KEY_4: FLASH_read();              menu_set_status("FLASH LOAD"); break;
                case KEY_5: FLASH_teach_clear();       menu_set_status("PATH CLR");   break;
                default: break;
            }
        } break;

        case 3:
        {
            if(AUTO_STATE_RUNNING == g_auto_nav.auto_state && DRIVE_MODE_TEACH == g_auto_nav.drive_mode)
            {
                switch(key)
                {
                    case KEY_2:
                    {
                        g_auto_nav.manual_speed_cmd = menu_clampf(g_auto_nav.manual_speed_cmd + TEACH_MANUAL_SPEED_STEP, 0.0f, TEACH_MANUAL_SPEED_MAX);
                        menu_set_status("TEACH SPD+");
                    } break;

                    case KEY_3:
                    {
                        menu_teach_record_point_if_needed(1);
                        menu_stop_motion("TEACH STOP");
                    } break;

                    case KEY_4:
                    {
                        menu_apply_heading_target(g_auto_nav.target_heading_deg - TEACH_TURN_STEP_DEG);
                        menu_set_status("TEACH LEFT");
                    } break;

                    case KEY_5:
                    {
                        menu_apply_heading_target(g_auto_nav.target_heading_deg + TEACH_TURN_STEP_DEG);
                        menu_set_status("TEACH RIGHT");
                    } break;

                    default: break;
                }
            }
            else
            {
                switch(key)
                {
                    case KEY_2: menu_start_teach(); break;
                    case KEY_3: menu_start_replay(); break;

                    case KEY_4:
                    {
                        if(FLASH_teach_write(g_teach_x, g_teach_y, g_teach_speed, g_auto_nav.teach_point_count))
                        {
                            menu_set_status("PATH SAVED");
                        }
                        else
                        {
                            menu_set_status("SAVE FAIL");
                        }
                    } break;

                    case KEY_5:
                    {
                        g_auto_nav.teach_point_count = FLASH_teach_read(g_teach_x, g_teach_y, g_teach_speed, TEACH_POINT_MAX);
                        menu_set_status(g_auto_nav.teach_point_count > 1 ? "PATH LOADED" : "NO FLASH");
                    } break;

                    default: break;
                }
            }
        } break;

        default: break;
    }
}

// 该函数用于在自动导航模式下，根据当前的IMU数据和导航状态，计算车辆的速度、航向角和位置等导航信息，并根据当前的自动导航状态和驱动模式，计算目标速度和电机占空比命令，以便控制车辆按照预期的路径进行运动
// 该函数会根据当前的IMU数据计算车辆的加速度和陀螺仪数据，并通过融合算法计算当前的航向角和导航置信度，以便更准确地估计车辆的状态和位置
// 该函数还会根据当前的自动导航状态和驱动模式，判断是否需要停止运动或调整目标速度，并将计算得到的电机占空比命令应用到车辆控制中，以便实现路径跟踪和示教路径的回放
// 该函数在自动导航模式下被周期性调用，用于实时更新导航状态并控制车辆按照预期的路径进行运动，确保系统能够根据IMU数据和导航状态进行动态调整，以实现更准确和稳定的路径跟踪
// 输入参数为无，函数会直接访问全局的IMU数据和导航状态变量，并根据这些数据进行计算和控制
void Menu_ControlTick5ms(void)
{
    float raw_vehicle_speed_units;// 原始速度单位，从速度传感器或估计器获取的速度值
    float raw_vehicle_speed_mps;// 原始速度转换为米/秒的值，通过将原始速度单位乘以一个预设的转换因子（AUTO_SPEED_SCALE_MPS_PER_UNIT）得到，确保速度值以标准的物理单位表示，便于后续的计算和控制
    float roughness_raw;// 道路粗糙度的原始值，通过计算加速度的归一化值与1g的差值，以及陀螺仪数据的加权绝对值之和得到，表示当前道路的粗糙程度，数值越大表示道路越不平坦，对导航置信度和控制策略有影响
    float gyro_yaw_dps;// 陀螺仪测量的偏航角速率，单位为度/秒，通过将IMU数据中的Z轴陀螺仪值乘以一个转换因子（RAD_TO_DEG）得到，表示车辆当前的旋转速度，对航向角的估计和控制有重要影响
    float yaw_abs_delta_deg;// 当前偏航角与上一次绝对偏航角之间的差值，单位为度，通过计算当前IMU测量的偏航角与上一次记录的偏航角之间的差值得到，表示车辆在当前时间步内的旋转变化，对航向角的估计和融合有重要影响
    float yaw_predict_deg;// 通过当前的航向角和偏航角速率预测的下一时刻的航向角，单位为度，通过将当前的航向角加上偏航角速率乘以时间步长（AUTO_LOOP_DT）得到，表示根据当前的旋转速度预测车辆在下一时刻的朝向，对航向角的融合和控制有重要影响
    float yaw_residual_deg;// 航向角的残差值，单位为度，通过计算AHRS系统估计的航向角与预测的航向角之间的差值得到，表示当前航向角估计与预测之间的误差，对航向角的融合和调整有重要影响
    float yaw_fusion_gain;// 航向角融合增益，通过根据当前的道路粗糙度计算得到，表示在航向角融合过程中对AHRS估计的信任程度，数值越大表示对AHRS估计的信任越高，对航向角的调整越敏感

    raw_vehicle_speed_units = menu_get_vehicle_speed_units();
    raw_vehicle_speed_mps = raw_vehicle_speed_units * AUTO_SPEED_SCALE_MPS_PER_UNIT;

    g_auto_nav.speed_units = raw_vehicle_speed_units;
    g_auto_nav.speed_raw_mps = raw_vehicle_speed_mps;
    g_auto_nav.speed_mps += 0.18f * (raw_vehicle_speed_mps - g_auto_nav.speed_mps);    //LPS

    g_auto_nav.accel_norm_g = sqrtf(imu_data.AX * imu_data.AX + imu_data.AY * imu_data.AY + imu_data.AZ * imu_data.AZ);// 计算加速度的归一化值，单位为g，通过计算IMU数据中的三个轴向的加速度分量的平方和的平方根得到，表示当前的加速度大小，对道路粗糙度的估计和导航置信度有重要影响
    roughness_raw = fabsf(g_auto_nav.accel_norm_g - 1.0f) * 1.5f
                  + fabsf(imu_data.GX) * 1.2f
                  + fabsf(imu_data.GY) * 1.2f
                  + fabsf(imu_data.GZ) * 0.8f;
    g_auto_nav.roughness += 0.08f * (roughness_raw - g_auto_nav.roughness);

    gyro_yaw_dps = imu_data.GZ * RAD_TO_DEG;
    if(AUTO_STATE_RUNNING == g_auto_nav.auto_state       //it is running
    && fabsf(menu_angle_diff(g_auto_nav.target_heading_deg, g_auto_nav.yaw_deg)) < 4.0f // the error of the YAW is little
    && fabsf(imu_Angle.Roll) < 6.0f                 // the body of the vehicle doesn't tilt
    && g_auto_nav.target_speed_mps > 1.0f      //the velocity isn't very high
    && fabsf(gyro_yaw_dps) < 10.0f) //陀螺没剧烈转
    {
        // 当车辆处于运行状态且满足特定条件时，逐渐调整偏航角速率的偏置值，以补偿陀螺仪的零偏误差，确保航向角的估计更加准确和稳定
        g_auto_nav.yaw_bias_dps += 0.002f * gyro_yaw_dps;
        g_auto_nav.yaw_bias_dps = menu_clampf(g_auto_nav.yaw_bias_dps, -2.0f, 2.0f);
    }

    yaw_abs_delta_deg = menu_angle_diff(imu_Angle.Yaw, g_auto_nav.yaw_abs_last_deg);
    g_auto_nav.yaw_abs_last_deg = imu_Angle.Yaw;
    g_auto_nav.yaw_ahrs_deg = menu_wrap_deg(g_auto_nav.yaw_ahrs_deg + yaw_abs_delta_deg);

    g_auto_nav.yaw_rate_dps = gyro_yaw_dps - g_auto_nav.yaw_bias_dps;
    yaw_predict_deg = menu_wrap_deg(g_auto_nav.yaw_deg + g_auto_nav.yaw_rate_dps * AUTO_LOOP_DT);  //上一次角度 + 陀螺角速度 × 时间

    yaw_fusion_gain = AUTO_YAW_FUSION_GAIN_MAX - menu_clampf(g_auto_nav.roughness * 0.006f, 0.0f, 0.035f);// 根据路面粗糙度自动变
    yaw_fusion_gain = menu_clampf(yaw_fusion_gain, AUTO_YAW_FUSION_GAIN_MIN, AUTO_YAW_FUSION_GAIN_MAX);
    yaw_residual_deg = menu_angle_diff(g_auto_nav.yaw_ahrs_deg, yaw_predict_deg);
    g_auto_nav.yaw_deg = menu_wrap_deg(yaw_predict_deg + yaw_fusion_gain * yaw_residual_deg);//陀螺预测值 + 融合系数 × (AHRS值 - 预测值)

    g_auto_nav.nav_confidence = menu_calc_nav_confidence(g_auto_nav.roughness, imu_Angle.Roll);
    g_auto_nav.x_m += g_auto_nav.speed_mps * g_auto_nav.nav_confidence * cosf(g_auto_nav.yaw_deg * AUTO_DEG_TO_RAD) * AUTO_LOOP_DT;
    g_auto_nav.y_m += g_auto_nav.speed_mps * g_auto_nav.nav_confidence * sinf(g_auto_nav.yaw_deg * AUTO_DEG_TO_RAD) * AUTO_LOOP_DT;
    g_auto_nav.distance_m += fabsf(g_auto_nav.speed_mps) * g_auto_nav.nav_confidence * AUTO_LOOP_DT;

    if(AUTO_STATE_RUNNING == g_auto_nav.auto_state && fabsf(imu_Angle.Roll) > AUTO_TILT_STOP_DEG)
    {
        menu_stop_motion("ROLL STOP");
    }

    if(AUTO_STATE_RUNNING == g_auto_nav.auto_state)
    {
        if(DRIVE_MODE_TEACH == g_auto_nav.drive_mode)
        {
            g_auto_nav.target_speed_mps = Velocity_BuildTarget(g_auto_nav.manual_speed_cmd, imu_Angle.Roll, g_auto_nav.roughness);
        }

        g_auto_nav.motor_duty_cmd = Velocity_Update(g_auto_nav.target_speed_mps, g_auto_nav.speed_mps);
    }
    else
    {
        g_auto_nav.target_speed_mps = 0.0f;
        g_auto_nav.motor_duty_cmd = 0;
    }

    menu_apply_motor_duty(g_auto_nav.motor_duty_cmd);
}

// 该函数用于在自动导航模式下，根据当前的导航状态和示教点数据，判断是否需要记录一个新的示教点，或者执行路径回放的步骤，以便实时更新导航状态并控制车辆按照预期的路径进行运动
void Menu_ControlTick25ms(void)
{
    static uint8 speed_query_div = 0;

    speed_query_div ++;
    if(speed_query_div >= 2)
    {
        speed_query_div = 0;
        small_driver_get_speed();
    }

    if(AUTO_STATE_RUNNING != g_auto_nav.auto_state)
    {
        return;
    }

    if(DRIVE_MODE_TEACH == g_auto_nav.drive_mode)
    {
        menu_teach_record_point_if_needed(0);
    }   else if(DRIVE_MODE_REPLAY == g_auto_nav.drive_mode)
    {
        menu_replay_step();
    }
}

// 该函数用于更新菜单显示，根据当前的参数页面和导航状态，显示相应的参数值和状态信息，以便用户能够直观地了解当前的系统状态和参数设置
// 该函数会根据当前的参数页面显示不同的参数值，例如在第一个页面显示平衡控制的参数，在第二个页面显示转向控制的参数，在第三个页面显示示教路径的相关信息，在第四个页面显示示教路径的记录和回放状态等，提供一个直观的用户界面反馈
void Menu_Draw(void)
{
    static int last_page = -1;

    if(last_page != param_page)
    {
        ips200_clear();
        last_page = param_page;
    }

    ips200_show_string(0, 200, "                        ");
    ips200_show_string(0, 200, g_status_text);
    ips200_show_string(0, 220, "PG");
    ips200_show_int(24, 220, param_page, 1);
    ips200_show_string(60, 220, (k & 1) ? "-" : "+");
    ips200_show_string(90, 220, menu_get_state_name());
    ips200_show_string(150, 220, menu_get_drive_name());

    switch(param_page)
    {
        case 0:
        {
            ips200_show_string(0,   0, "P0 BALANCE");
            ips200_show_string(0,  20, "ROLL"); ips200_show_float(60,  20, imu_Angle.Roll, 2, 3);
            ips200_show_string(0,  40, "YAW "); ips200_show_float(60,  40, g_auto_nav.yaw_deg, 3, 3);
            ips200_show_string(0,  80, "A_KP"); ips200_show_float(70,  80, g_balance_ctrl.angle_pd.kp, 3, 3);
            ips200_show_string(0, 100, "A_KD"); ips200_show_float(70, 100, g_balance_ctrl.angle_pd.kd, 1, 5);
            ips200_show_string(0, 120, "R_KP"); ips200_show_float(70, 120, g_balance_ctrl.rate_pd.kp, 1, 5);
            ips200_show_string(0, 140, "R_KD"); ips200_show_float(70, 140, g_balance_ctrl.rate_pd.kd, 1, 5);
            ips200_show_string(0, 170, "K1 +/-  K6 PAGE");
        } break;

        case 1:
        {
            ips200_show_string(0,   0, "P1 TURN");
            ips200_show_string(0,  70, "T_KP"); ips200_show_float(70,  70, g_balance_ctrl.turn_pd.kp, 1, 4);
            ips200_show_string(0,  90, "T_KD"); ips200_show_float(70,  90, g_balance_ctrl.turn_pd.kd, 1, 4);
            ips200_show_string(0, 110, "S_KP"); ips200_show_float(70, 110, g_balance_ctrl.direct_servo_pd.kp, 2, 3);
            ips200_show_string(0, 130, "S_KD"); ips200_show_float(70, 130, g_balance_ctrl.direct_servo_pd.kd, 1, 4);
            ips200_show_string(0, 150, "VFF "); ips200_show_float(70, 150, g_velocity_ctrl.feedforward_gain, 4, 1);
            ips200_show_string(0, 170, "RB  "); ips200_show_float(70, 170, g_velocity_ctrl.roll_boost_gain, 1, 3);
        } break;

        case 2:
        {
            ips200_show_string(0,   0, "P2 FLASH");
            ips200_show_string(0,  20, "K2 PARA SAVE");
            ips200_show_string(0,  40, "K3 ERASE ALL");
            ips200_show_string(0,  60, "K4 PARA LOAD");
            ips200_show_string(0,  80, "K5 PATH CLEAR");
            ips200_show_string(0, 120, "SPD "); ips200_show_float(70, 120, g_auto_nav.speed_mps, 1, 3);
            ips200_show_string(0, 140, "DIST"); ips200_show_float(70, 140, g_auto_nav.distance_m, 2, 3);
            ips200_show_string(0, 160, "X   "); ips200_show_float(70, 160, g_auto_nav.x_m, 2, 3);
            ips200_show_string(0, 180, "Y   "); ips200_show_float(70, 180, g_auto_nav.y_m, 2, 3);
        } break;

        case 3:
        {
            ips200_show_string(0,   0, "P3 TEACH/REPLAY");
            ips200_show_string(0,  20, "PTS "); ips200_show_int(60, 20, g_auto_nav.teach_point_count, 3);
            ips200_show_string(0,  40, "IDX "); ips200_show_int(60, 40, g_auto_nav.replay_index, 3);
            ips200_show_string(0,  60, "SPD "); ips200_show_float(70, 60, g_auto_nav.speed_mps, 1, 3);
            ips200_show_string(0,  80, "CMD "); ips200_show_float(70, 80, g_auto_nav.target_speed_mps, 1, 3);
            ips200_show_string(0, 100, "MAN "); ips200_show_float(70, 100, g_auto_nav.manual_speed_cmd, 1, 3);
            ips200_show_string(0, 120, "YAW "); ips200_show_float(70, 120, g_auto_nav.yaw_deg, 3, 3);
            ips200_show_string(0, 140, "ERR "); ips200_show_float(70, 140, g_auto_nav.path_error_m, 1, 3);

            if(AUTO_STATE_RUNNING == g_auto_nav.auto_state && DRIVE_MODE_TEACH == g_auto_nav.drive_mode)
            {
                ips200_show_string(0, 170, "K2 SPD+ K3 STOP");
                ips200_show_string(0, 190, "K4 LEFT K5 RIGHT");
            }
            else
            {
                ips200_show_string(0, 170, "K2 TEACH K3 REPLAY");
                ips200_show_string(0, 190, "K4 SAVE  K5 LOAD ");
            }
        } break;

        default: break;
    }
}




