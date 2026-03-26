/**
 * @file Servo.h
 * @brief 舵机控制接口与参数宏定义
 * @details
 * 本文件注释遵循工业级 C 语言工程规范，覆盖文件功能、宏定义、结构体、函数接口及关键逻辑。
 * 修改本文件功能时，请同步维护注释，确保设计意图与实现一致。
 */

#ifndef SERVO_H_
/*==================== 宏定义区 ====================*/
#define SERVO_H_    /* 宏说明: SERVO_H_ */

#include "zf_common_headfile.h"

#define SERVO_PWM               (ATOM0_CH0_P21_2)                         // 定义主板上舵机对应引脚
#define SERVO_FREQ              (300)                                           // 定义主板上舵机频率  请务必注意范围 50-300


// 79为水平值 减小和最大值不能超过92 否则会发生抖动
// 定义主板上舵机活动范围 角度 减小的值为左转最多的
#define SERVO_CENTER             (75)    /* 宏说明: SERVO_CENTER */
#define SERVO_L_MAX             (SERVO_CENTER-70)    /* 宏说明: SERVO_L_MAX */
// 定义主板上舵机活动范围 角度 增加的值为右转最多的
#define SERVO_R_MAX             (SERVO_CENTER+85)    /* 宏说明: SERVO_R_MAX */



#define SERVO_DUTY(x)         ((float)PWM_DUTY_MAX / (1000.0 / (float)SERVO_FREQ) * (0.5 + (float)(x) / 90.0))    /* 宏说明: SERVO_DUTY */


/*==================== 接口声明区 ====================*/
/**
 * @brief 初始化Servo_Init（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param servo_motor_duty 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void Servo_Init(float servo_motor_duty);
/**
 * @brief 执行Servo_Leftmove（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param servo_motor_duty 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void Servo_Leftmove(float *servo_motor_duty);
/**
 * @brief 执行Servo_Rightmove（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param servo_motor_duty 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void Servo_Rightmove(float *servo_motor_duty);
/**
 * @brief 执行Servo_Text（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param servo_motor_duty 参数，含义请结合调用上下文与实现逻辑。
 * @param servo_motor_dir 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void Servo_Text(float *servo_motor_duty,float *servo_motor_dir);
/**
 * @brief 执行zzz（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param ddd 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void zzz(float ddd);

extern float servo_motor_dir;
extern float servo_motor_duty;


#endif /* SERVO_H_ */


