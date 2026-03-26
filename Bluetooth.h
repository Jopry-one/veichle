/**
 * @file Bluetooth.h
 * @brief 蓝牙串口相关接口与全局数据声明
 * @details
 * 本文件注释遵循工业级 C 语言工程规范，覆盖文件功能、宏定义、结构体、函数接口及关键逻辑。
 * 修改本文件功能时，请同步维护注释，确保设计意图与实现一致。
 */
#ifndef BLUETOOTH_H_
/*==================== 宏定义区 ====================*/
#define BLUETOOTH_H_    /* 宏说明: BLUETOOTH_H_ */

#include "zf_common_headfile.h"



/*==================== 接口声明区 ====================*/
/**
 * @brief 初始化Init_uart（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Init_uart(void);
/**
 * @brief 执行Send_test（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Send_test(void);
/**
 * @brief 处理uart_rx_interrupt_handler（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void uart_rx_interrupt_handler (void);
/**
 * @brief 获取Get_Data（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
float Get_Data(void);
/**
 * @brief 执行USART_PID_Adjust（声明）
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void USART_PID_Adjust(void);


extern uint8 uart_get_data[64];                                                        // 串口接收数据缓冲区
extern uint8 fifo_get_data[64];                                                        // fifo 输出读出缓冲区

extern uint8  get_data;                                                      // 接收数据变量
extern uint32 fifo_data_count;                                              // fifo 数据个数

extern fifo_struct uart_data_fifo;

#define UART_INDEX              (UART_2   )    /* 宏说明: UART_INDEX */
#define UART_BAUDRATE           (115200)    /* 宏说明: UART_BAUDRATE */
#define UART_TX_PIN             (UART2_TX_P10_5  )    /* 宏说明: UART_TX_PIN */
#define UART_RX_PIN             (UART2_RX_P10_6  )    /* 宏说明: UART_RX_PIN */

#endif /* BLUETOOTH_H_ */


