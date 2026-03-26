#ifndef CODE_MENU_H_
/*==================== 宏定义区 ====================*/
#define CODE_MENU_H_    /* 宏说明: CODE_MENU_H_ */

#include "zf_common_headfile.h"

// Menu module lifecycle:
// 1) Menu_Init(): initialize UI, teach/replay states, and load saved path.
// 2) Menu_HandleKey(): handle one key event (tuning + teach/replay control).
// 3) Menu_ControlTick5ms(): estimator and speed-loop update.
// 4) Menu_ControlTick25ms(): teach sampling / replay point tracking.
// 5) Menu_Draw(): render pages and telemetry.

/*==================== 接口声明区 ====================*/
/**
 * @brief 初始化Menu_Init（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */

void Menu_Init(void);
/**
 * @brief 处理Menu_HandleKey（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param key 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void Menu_HandleKey(uint8 key);
/**
 * @brief 执行周期调度Menu_ControlTick5ms（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Menu_ControlTick5ms(void);
/**
 * @brief 执行周期调度Menu_ControlTick25ms（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Menu_ControlTick25ms(void);
/**
 * @brief 绘制Menu_Draw（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Menu_Draw(void);

#endif /* CODE_MENU_H_ */


