#ifndef CODE_PINGHENG_H_
#define CODE_PINGHENG_H_ 

#include "zf_common_headfile.h"


#define BALANCE_MODE_THREE_LOOP   (0)   // 三环控制模式：航向外环 -> 俯仰内环 -> 直接控制舵机的PD（两环模式没有这个）
#define BALANCE_MODE_TWO_LOOP     (1)   // 两环控制模式：航向外环 -> 直接控制舵机的PD（不使用俯仰内环）


typedef struct
{
    float kp;            // proportional gain
    float kd;            // derivative gain
    float dt;            // loop period (seconds)
    float prev_error;    // previous error for D-term
    float out_limit;     // absolute output clamp
} balance_pd_t;

//平衡控制结构体，包含三套PD参数（角度、角速度、航向）和当前状态变量
typedef struct
{
    balance_pd_t angle_pd;          // roll angle outer-loop PD (20ms)
    balance_pd_t rate_pd;           // roll rate inner-loop PD (5ms)
    balance_pd_t turn_pd;           // yaw/heading loop PD (25ms)
    balance_pd_t direct_servo_pd;   // direct roll->servo PD (5ms, two-loop mode)

    float target_roll_deg;          // commanded roll angle (deg)
    float target_roll_rate_dps;     // commanded roll rate (deg/s)

    float roll_rate_after_fliter;   // low-pass filtered roll rate (deg/s)
    float roll_rate_fliter_alpha;   // LPF coefficient for roll rate

    float Roll_after_filter;        // low-pass filtered roll angle (deg)

    float target_yaw_deg;           // yaw target in global frame (deg)
    float turn_rate_cmd;            // requested yaw rate feed-in (deg/s)

    float servo_center;             // servo neutral position
    float servo_cmd;                // final servo command

    float servo_left_limit;         // left mechanical/software limit
    float servo_right_limit;        // right mechanical/software limit

    uint8 enable;                   // 1: controller enabled, 0: bypass to center
    uint8 mode;                     // BALANCE_MODE_THREE_LOOP / BALANCE_MODE_TWO_LOOP
} balance_ctrl_t;

extern balance_ctrl_t g_balance_ctrl;
extern float servo_offset;

//平衡控制初始化，设置PD参数和初始状态
void Balance_Init(void);
//`设置平衡控制使能状态，1为启用，0为禁用
void Balance_SetEnable(uint8 enable);
//设置平衡控制模式，支持三环模式（航向外环 -> 俯仰内环 -> 直接控制舵机）
//和两环模式（航向外环 -> 直接控制舵机）
void Balance_SetMode(uint8 mode);
//设置目标滚转角度，函数内部会限制命令在安全范围内
void Balance_SetTargetRoll(float target_roll_deg);
//重置偏航目标，通常在重新锁定航向时调用以避免微分环节的冲击
void Balance_ResetYawTarget(float target_yaw_deg);


//外环周期20ms，处理滚转角度控制
void Balance_OuterLoop_20ms(void);
/**
 * @brief ִ��Balance_InnerLoop_5ms��������
 * @details �ؼ�������߽紦����ο���������ע�͡�
 * @return void �޷���ֵ��
 */
void Balance_InnerLoop_5ms(void);
/**
 * @brief ִ��Balance_TurnOuterLoop_25ms��������
 * @details �ؼ�������߽紦����ο���������ע�͡�
 * @return void �޷���ֵ��
 */
void Balance_TurnOuterLoop_25ms(void);

#endif /* CODE_PINGHENG_H_ */


