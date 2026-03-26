/**
 * @file Key.h
 * @brief 按键扫描接口与键值定义
 * @details
 * 本文件注释遵循工业级 C 语言工程规范，覆盖文件功能、宏定义、结构体、函数接口及关键逻辑。
 * 修改本文件功能时，请同步维护注释，确保设计意图与实现一致。
 */

#ifndef KEY_H_
/*==================== 宏定义区 ====================*/
#define KEY_H_    /* 宏说明: KEY_H_ */


// 全局变量定义
#define KEY_NONE     0   // 无按键
#define KEY_1        1   // '1'键
#define KEY_2        2   // '2'键
#define KEY_3        3   // '3'键
#define KEY_4        4   // '4'键
#define KEY_5        5   // '5'键
#define KEY_6        6   // '6'键
#define KEY_7        7   // '7'键
#define KEY_8        8   // '8'键
#define KEY_9        9   // '9'键
#define KEY_POINT    10  // '.'键
#define KEY_0        11  // '0'键
#define KEY_HASH     12  // '#'键

// 外部变量声明
extern uint8_t Key_Num;
extern uint8_t SHIFT_ON;
extern uint8_t SCAN_ENABLE;
extern volatile int Motor;
extern volatile int k;
extern volatile int param_page;
extern int speed;
// 函数声明
/*==================== 接口声明区 ====================*/
/**
 * @brief 初始化Key_Init（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Key_Init(void);
/**
 * @brief 获取Key_GetState（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint8_t Key_GetState(void);
/**
 * @brief 执行周期调度Key_Tick（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Key_Tick(void);
/**
 * @brief 获取Key_GetNum（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint8_t Key_GetNum(void);
//void car_start(void);

#endif /* KEY_H_ */


