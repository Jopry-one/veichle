/**
 * @file Flash.h
 * @brief 参数与示教轨迹Flash接口声明
 * @details
 * 本文件注释遵循工业级 C 语言工程规范，覆盖文件功能、宏定义、结构体、函数接口及关键逻辑。
 * 修改本文件功能时，请同步维护注释，确保设计意图与实现一致。
 */
#ifndef CODE_FLASH_H_
/*==================== 宏定义区 ====================*/
#define CODE_FLASH_H_    /* 宏说明: CODE_FLASH_H_ */

#include "zf_common_headfile.h"

#define FLASH_SECTION_INDEX         (0)    /* 宏说明: FLASH_SECTION_INDEX */
#define FLASH_PAGE_INDEX            (11)    /* 宏说明: FLASH_PAGE_INDEX */

/*==================== 接口声明区 ====================*/
/**
 * @brief 读取FLASH_read（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void FLASH_read(void);
/**
 * @brief 写入FLASH_write（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void FLASH_write(void);
/**
 * @brief 清理clear_flash_data（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void clear_flash_data(void);

/**
 * @brief 写入FLASH_teach_write（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param x_list 参数，含义请结合调用上下文与实现逻辑。
 * @param y_list 参数，含义请结合调用上下文与实现逻辑。
 * @param speed_list 参数，含义请结合调用上下文与实现逻辑。
 * @param count 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint8 FLASH_teach_write(const float *x_list, const float *y_list, const float *speed_list, uint16 count);
/**
 * @brief 读取FLASH_teach_read（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param x_list 参数，含义请结合调用上下文与实现逻辑。
 * @param y_list 参数，含义请结合调用上下文与实现逻辑。
 * @param speed_list 参数，含义请结合调用上下文与实现逻辑。
 * @param max_count 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint16 FLASH_teach_read(float *x_list, float *y_list, float *speed_list, uint16 max_count);
/**
 * @brief 清理FLASH_teach_clear（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void FLASH_teach_clear(void);

#endif /* CODE_FLASH_H_ */


