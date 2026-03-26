/**
 * @file Key.c
 * @brief 按键扫描与IIC键盘驱动实现
 * @details
 * 本文件注释遵循工业级 C 语言工程规范，覆盖文件功能、宏定义、结构体、函数接口及关键逻辑。
 * 修改本文件功能时，请同步维护注释，确保设计意图与实现一致。
 */
#include "zf_common_headfile.h"

uint8_t Key_Num = 0;  // 按键值（0表示无按键，其他对应具体按键）
uint8_t SHIFT_ON = 0;
uint8_t SCAN_ENABLE = 0;
int speed  =  100;
// CH455 I2C引脚定义
/*==================== 宏定义区 ====================*/
#define IMU_SCL  P13_1      //OLED配套按键？
#define IMU_SDA  P13_2    /* 宏说明: IMU_SDA */

#define SDAIN        gpio_get_level(IMU_SDA)    /* 宏说明: SDAIN */
#define I2C_SDA_H    gpio_set_level(IMU_SDA, 1);    /* 宏说明: I2C_SDA_H */
#define I2C_SCL_H    gpio_set_level(IMU_SCL, 1);    /* 宏说明: I2C_SCL_H */
#define I2C_SDA_L    gpio_set_level(IMU_SDA, 0);    /* 宏说明: I2C_SDA_L */
#define I2C_SCL_L    gpio_set_level(IMU_SCL, 0);    /* 宏说明: I2C_SCL_L */
#define SDA_Out      gpio_init(IMU_SDA, GPO,1,GPO_PUSH_PULL);    /* 宏说明: SDA_Out */
#define SDA_In       gpio_init(IMU_SDA, GPI,0,GPI_FLOATING_IN);    /* 宏说明: SDA_In */

// 按键状态定义（与STM32版本逻辑对齐，0表示无按键）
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

// 保留原始宏定义（未使用）
#define ZERO   0    /* 宏说明: ZERO */
#define ONE    1    /* 宏说明: ONE */
#define TWO    2    /* 宏说明: TWO */
#define THREE  3    /* 宏说明: THREE */
#define FOUR   4    /* 宏说明: FOUR */
#define FIVE   5    /* 宏说明: FIVE */
#define SIX    6    /* 宏说明: SIX */
#define SEVEN  7    /* 宏说明: SEVEN */
#define EIGHT  8    /* 宏说明: EIGHT */
#define NINE   9    /* 宏说明: NINE */
#define UP     10    /* 宏说明: UP */
#define DOWN   11    /* 宏说明: DOWN */
#define LEFT   12    /* 宏说明: LEFT */
#define RIGHT  13    /* 宏说明: RIGHT */
#define OK     14    /* 宏说明: OK */
#define BACK   15    /* 宏说明: BACK */
#define MINUS  16    /* 宏说明: MINUS */
#define POINT  17    /* 宏说明: POINT */

// 保留结构体定义（未使用）
/*==================== 类型定义区 ====================*/
/** @brief 自定义数据类型定义，描述模块核心数据组织形式。 */
typedef struct
{
    uint8 key_state ;
    uint8 key_value ;
    uint8 key_function ;
}key_infor_t;

// 保留电机控制相关变量
volatile int Motor = 0;
volatile int  k = 0;
volatile int param_page = 0;

// I2C通信延时
/*==================== 函数定义区 ====================*/
/**
 * @brief 执行ch455_iic_delay
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param i 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
static void ch455_iic_delay(int i)
{
    int t = i;
    while(t--);
}
#define nop()     ch455_iic_delay(100)    /* 宏说明: nop */
#define nops()    ch455_iic_delay(100)    /* 宏说明: nops */

// CH455 I2C初始化
/**
 * @brief 初始化ch455_iic_init
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void ch455_iic_init(void)
{
    gpio_init(IMU_SCL, GPO, 1, GPO_PUSH_PULL);
    gpio_init(IMU_SDA, GPO, 1, GPO_PUSH_PULL);
    system_delay_ms(500);
    gpio_init(IMU_SCL, GPO, 0, GPO_PUSH_PULL);
    gpio_init(IMU_SDA, GPO, 0, GPO_PUSH_PULL);
}

// I2C开始信号
/**
 * @brief 启动IIC_start
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void IIC_start(void)
{
    I2C_SCL_L;
    I2C_SDA_H;
    nop();
    I2C_SCL_H;
    nops();
    I2C_SDA_L;
    nops();
    I2C_SCL_L;
}

// I2C停止信号
/**
 * @brief 停止IIC_stop
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void IIC_stop(void)
{
    I2C_SCL_L;
    nop();
    I2C_SDA_L;
    nop();
    I2C_SCL_H;
    nops();
    I2C_SDA_H;
    nops();
    I2C_SCL_L;
}

// I2C写入1字节
/**
 * @brief 写入Write_IIC_Byte
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param c 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void Write_IIC_Byte(unsigned char c)
{
    uint8 i;

    for(i = 0;i < 8;i++)
    {
        I2C_SCL_L;
        if((c << i) & 0x80)
        {
          I2C_SDA_H; //判断发送位
        }
        else
        {
          I2C_SDA_L;
        }
        nop();
        I2C_SCL_H;     //时钟总线为高电平时读取数据
        nops();
        I2C_SCL_L;
    }
    nops();
    I2C_SDA_H; //发送完8bit，释放总线准备接收应答位
    nop();
    I2C_SCL_H;
    nops();     //sda上数据即是从应答位
    I2C_SCL_L; //不考虑从应答位|但要控制好时序
}


// I2C读取1字节
/**
 * @brief 读取IIC_read_byte
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint8_t IIC_read_byte(void)
{
    uint8_t i, c = 0;
    I2C_SCL_L;
    nop();
    I2C_SDA_H;
    SDA_In;
    for(i = 0; i < 8; i++)
    {
        nop();
        I2C_SCL_L;
        nops();
        I2C_SCL_H;
        nop();
        c <<= 1;
        if(SDAIN) c += 1;
    }
    I2C_SCL_L;
    SDA_Out;
    return c;
}

// IIC写操作（保留但未使用）
/**
 * @brief 写入IMU_WriteRegister
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param SlaveID 参数，含义请结合调用上下文与实现逻辑。
 * @param reg 参数，含义请结合调用上下文与实现逻辑。
 * @param Data 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void IMU_WriteRegister(uint8 SlaveID, uint8 reg, uint8 Data)
{
    IIC_start();
    Write_IIC_Byte(SlaveID << 1); //写入设备ID及写信号
    Write_IIC_Byte(reg);
    Write_IIC_Byte(Data);
    IIC_stop();
}

// IIC读操作（保留但未使用）
/**
 * @brief 读取IMU_ReadRegister
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param SlaveID 参数，含义请结合调用上下文与实现逻辑。
 * @param reg 参数，含义请结合调用上下文与实现逻辑。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint8 IMU_ReadRegister(uint8 SlaveID, uint8 reg)
{
    uint8 ret;
    IIC_start();
    Write_IIC_Byte(SlaveID << 1); //写入设备ID及写信号
    Write_IIC_Byte(reg);
    IIC_start();
    Write_IIC_Byte((SlaveID << 1) + 1); //写入设备ID及读信号
    ret = IIC_read_byte();
    IIC_stop();
    return ret;
}

// 写CH455寄存器
/**
 * @brief 写入Key_write
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @param addr 参数，含义请结合调用上下文与实现逻辑。
 * @param dat 参数，含义请结合调用上下文与实现逻辑。
 * @return void 无返回值。
 */
void Key_write(unsigned char addr, unsigned char dat)
{
    IIC_start();
    Write_IIC_Byte(addr);
    Write_IIC_Byte(dat);
    IIC_stop();
}

// 按键初始化（CH455初始化）
void Key_Init(void)//按键初始化
{
    ch455_iic_init();
    I2C_SCL_H;
    system_delay_ms(20);
    I2C_SDA_H;
    system_delay_ms(500);
    Key_write(0x48, 0x4d);  // CH455配置
    system_delay_ms(10);
}

// 读取CH455原始键值（转换为状态码：0表示无按键）
/**
 * @brief 获取Key_GetRawState
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
static uint8_t Key_GetRawState(void)
{
    uint8_t dat;
    IIC_start();
    Write_IIC_Byte(0x4f);  // 读取CH455按键寄存器
    dat = IIC_read_byte();
    IIC_stop();  // 移除原1ms延时，避免阻塞定时逻辑

    // 原始值映射为状态码（与STM32版本的"状态"概念对齐）
    switch(dat)
    {
        case 85:  return KEY_1;
        case 86:  return KEY_2;
        case 87:  return KEY_3;
        case 93:  return KEY_4;
        case 94:  return KEY_5;
        case 95:  return KEY_6;
        case 101: return KEY_7;
        case 102: return KEY_8;
        case 103: return KEY_9;
        case 109: return KEY_POINT;
        case 110: return KEY_0;
        case 111: return KEY_HASH;
        default:  return KEY_NONE;  // 无按键时返回0
    }
}

/**
 * @brief 获取Key_GetState
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint8_t Key_GetState(void)
{
    return Key_GetRawState();  // 直接返回处理后的状态码
}

/**
 * @brief 执行周期调度Key_Tick
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return void 无返回值。
 */
void Key_Tick(void)
{
    static uint8_t Count = 0;
    static uint8_t CurrentState = KEY_NONE;  // 当前状态
    static uint8_t PreviousState = KEY_NONE; // 上一次状态

    Count++;
    if(Count >= 2)  // 累计15次定时周期后更新状态（消抖）
    {
        Count = 0;
        PreviousState = CurrentState;
        CurrentState = Key_GetState();  // 读取当前状态

        if(CurrentState == KEY_NONE && PreviousState != KEY_NONE)
        {
            Key_Num = PreviousState;  // 记录按键值
        }
    }
}


/**
 * @brief 获取Key_GetNum
 * @details 关键步骤与边界处理请参考函数体内注释。
 * @return 返回值含义请结合实现中的返回路径与错误处理判断。
 */
uint8_t Key_GetNum(void)
{
    uint8_t Temp = 0;
    if(Key_Num != KEY_NONE)
    {
        Temp = Key_Num;
        Key_Num = KEY_NONE;
    }
    return Temp;
}

//void car_start(void)
//{
//    if(Motor % 2 == 0)
//    {
//        Motor_Control(0, 0);
//    }
//    else
//    {
//        Motor_Control(speed, speed);
//    }
//}






