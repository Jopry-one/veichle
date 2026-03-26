/// @file Flash.c
/// @brief Flash parameter storage and teach/replay path storage implementation
/// @details This file contains the implementation for storing and retrieving flash parameters and teach/replay paths.

/// @file Flash.c
/// @brief Flash参数存储与教学/回放路径存储实现
/// @details 本文件实现了平衡控制参数和教学路径的Flash读写、擦除功能，
///          通过魔术字校验数据有效性，使用联合缓冲区实现float/uint32的便捷访问
#include "zf_common_headfile.h"

/*==================== 宏定义 ====================*/
#define FLASH_PARAM_MAGIC          (0x5A5AA55Au)    ///< 平衡参数魔术字（用于校验数据有效性）
#define FLASH_PARAM_MAGIC_IDX      (510)             ///< 平衡参数魔术字在Flash页中的存储索引

#define FLASH_TEACH_PAGE_INDEX     (10)              ///< 教学路径存储的Flash页索引
#define FLASH_TEACH_MAGIC          (0x54524344u)    ///< 教学路径魔术字（"TRCD"，用于校验数据有效性）
#define FLASH_TEACH_COUNT_IDX      (509)             ///< 教学点数量在Flash页中的存储索引
#define FLASH_TEACH_MAGIC_IDX      (510)             ///< 教学路径魔术字在Flash页中的存储索引
#define FLASH_TEACH_POINT_WORDS    (3)               ///< 单个教学点占用的32位字数量（x坐标 + y坐标 + 速度）
#define FLASH_TEACH_POINT_MAX      (160)             ///< 教学点最大数量

/**
 * @brief 填充Flash缓冲区为0xFFFFFFFF
 * @details Flash擦除后默认值为0xFFFFFFFF，此函数用于初始化缓冲区，
 *          确保未使用的区域保持擦除状态
 */
static void flash_fill_buffer_ff(void)
{
    uint16 i;

    // 遍历整个Flash页缓冲区，将每个32位字设为0xFFFFFFFF
    for(i = 0; i < EEPROM_PAGE_LENGTH; ++i)
    {
        flash_union_buffer[i].uint32_type = 0xFFFFFFFFu;
    }
}

/**
 * @brief 写入平衡控制参数到Flash
 * @details 执行流程：
 *          1. 检查Flash页是否有效（非全FF），有效则先擦除
 *          2. 填充缓冲区为0xFFFFFFFF
 *          3. 将平衡控制参数（rate_pd、angle_pd、turn_pd的kp/kd）写入缓冲区
 *          4. 写入魔术字用于后续校验
 *          5. 将缓冲区内容写入Flash页
 */
void FLASH_write(void)
{
    // 检查Flash页是否有效（非全FF），有效则先擦除
    if(flash_check(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX))
    {
        flash_erase_page(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);
    }

    // 填充缓冲区为0xFFFFFFFF（初始化）
    flash_fill_buffer_ff();

    // 将平衡控制参数写入缓冲区（按索引顺序存储）
    flash_union_buffer[0].float_type = g_balance_ctrl.rate_pd.kp;   // 速率环kp
    flash_union_buffer[1].float_type = g_balance_ctrl.rate_pd.kd;   // 速率环kd
    flash_union_buffer[2].float_type = g_balance_ctrl.angle_pd.kp;  // 角度环kp
    flash_union_buffer[3].float_type = g_balance_ctrl.angle_pd.kd;  // 角度环kd
    flash_union_buffer[4].float_type = g_balance_ctrl.turn_pd.kp;   // 转向环kp
    // 写入魔术字（用于后续读取时校验数据有效性）
    flash_union_buffer[FLASH_PARAM_MAGIC_IDX].uint32_type = FLASH_PARAM_MAGIC;

    // 将缓冲区内容写入Flash页
    flash_write_page_from_buffer(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);
}

/**
 * @brief 从Flash读取平衡控制参数
 * @details 执行流程：
 *          1. 检查Flash页是否有效（非全FF），无效则直接返回
 *          2. 填充缓冲区为0xFFFFFFFF
 *          3. 将Flash页内容读取到缓冲区
 *          4. 校验魔术字，不匹配则直接返回（数据无效）
 *          5. 将参数从缓冲区读取到全局平衡控制结构体
 */
void FLASH_read(void)
{
    // 检查Flash页是否有效（非全FF），无效则直接返回
    if(!flash_check(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX))
    {
        return;
    }

    // 填充缓冲区为0xFFFFFFFF（初始化）
    flash_fill_buffer_ff();
    // 将Flash页内容读取到缓冲区
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);

    // 校验魔术字，不匹配则说明数据无效，直接返回
    if(flash_union_buffer[FLASH_PARAM_MAGIC_IDX].uint32_type != FLASH_PARAM_MAGIC)
    {
        return;
    }

    // 将参数从缓冲区读取到全局平衡控制结构体
    g_balance_ctrl.rate_pd.kp  = flash_union_buffer[0].float_type;  // 速率环kp
    g_balance_ctrl.rate_pd.kd  = flash_union_buffer[1].float_type;  // 速率环kd
    g_balance_ctrl.angle_pd.kp = flash_union_buffer[2].float_type;  // 角度环kp
    g_balance_ctrl.angle_pd.kd = flash_union_buffer[3].float_type;  // 角度环kd
    g_balance_ctrl.turn_pd.kp  = flash_union_buffer[4].float_type;  // 转向环kp
}

/**
 * @brief 写入教学路径到Flash
 * @param x_list 教学点x坐标数组（单位：米）
 * @param y_list 教学点y坐标数组（单位：米）
 * @param speed_list 教学点速度数组（单位：m/s）
 * @param count 教学点数量
 * @return 1=写入成功，0=写入失败（参数为空指针）
 * @details 执行流程：
 *          1. 校验参数指针，空指针则返回失败
 *          2. 限幅教学点数量（不超过最大值）
 *          3. 检查Flash页是否有效，有效则先擦除
 *          4. 填充缓冲区为0xFFFFFFFF
 *          5. 逐个写入教学点（x、y、speed）
 *          6. 写入教学点数量和魔术字
 *          7. 将缓冲区内容写入Flash页
 */
uint8 FLASH_teach_write(const float *x_list, const float *y_list, const float *speed_list, uint16 count)
{
    uint16 i;
    uint16 base;
    uint16 write_count;

    // 校验参数指针，空指针则返回失败
    if(0 == x_list || 0 == y_list || 0 == speed_list)
    {
        return 0;
    }

    // 限幅教学点数量（不超过最大值）
    write_count = count;
    if(write_count > FLASH_TEACH_POINT_MAX)
    {
        write_count = FLASH_TEACH_POINT_MAX;
    }

    // 检查Flash页是否有效，有效则先擦除
    if(flash_check(FLASH_SECTION_INDEX, FLASH_TEACH_PAGE_INDEX))
    {
        flash_erase_page(FLASH_SECTION_INDEX, FLASH_TEACH_PAGE_INDEX);
    }

    // 填充缓冲区为0xFFFFFFFF（初始化）
    flash_fill_buffer_ff();

    // 逐个写入教学点（每个教学点占用3个32位字：x、y、speed）
    for(i = 0; i < write_count; ++i)
    {
        base = (uint16)(i * FLASH_TEACH_POINT_WORDS);  // 计算当前教学点在缓冲区的起始索引
        flash_union_buffer[base + 0].float_type = x_list[i];      // 写入x坐标
        flash_union_buffer[base + 1].float_type = y_list[i];      // 写入y坐标
        flash_union_buffer[base + 2].float_type = speed_list[i];  // 写入速度
    }

    // 写入教学点数量和魔术字
    flash_union_buffer[FLASH_TEACH_COUNT_IDX].uint32_type = (uint32)write_count;  // 写入教学点数量
    flash_union_buffer[FLASH_TEACH_MAGIC_IDX].uint32_type = FLASH_TEACH_MAGIC;    // 写入魔术字

    // 将缓冲区内容写入Flash页
    flash_write_page_from_buffer(FLASH_SECTION_INDEX, FLASH_TEACH_PAGE_INDEX);
    return 1;  // 写入成功
}

/**
 * @brief 从Flash读取教学路径
 * @param x_list 输出x坐标数组（单位：米）
 * @param y_list 输出y坐标数组（单位：米）
 * @param speed_list 输出速度数组（单位：m/s）
 * @param max_count 最大读取数量（数组容量）
 * @return 实际读取的教学点数量
 * @details 执行流程：
 *          1. 校验参数指针和max_count，无效则返回0
 *          2. 检查Flash页是否有效，无效则返回0
 *          3. 填充缓冲区为0xFFFFFFFF
 *          4. 将Flash页内容读取到缓冲区
 *          5. 校验魔术字，不匹配则返回0
 *          6. 读取教学点数量并限幅（不超过最大值和max_count）
 *          7. 逐个读取教学点到数组
 */
uint16 FLASH_teach_read(float *x_list, float *y_list, float *speed_list, uint16 max_count)
{
    uint16 i;
    uint16 base;
    uint16 read_count;

    // 校验参数指针和max_count，无效则返回0
    if(0 == x_list || 0 == y_list || 0 == speed_list || 0 == max_count)
    {
        return 0;
    }

    // 检查Flash页是否有效，无效则返回0
    if(!flash_check(FLASH_SECTION_INDEX, FLASH_TEACH_PAGE_INDEX))
    {
        return 0;
    }

    // 填充缓冲区为0xFFFFFFFF（初始化）
    flash_fill_buffer_ff();
    // 将Flash页内容读取到缓冲区
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, FLASH_TEACH_PAGE_INDEX);

    // 校验魔术字，不匹配则说明数据无效，返回0
    if(flash_union_buffer[FLASH_TEACH_MAGIC_IDX].uint32_type != FLASH_TEACH_MAGIC)
    {
        return 0;
    }

    // 读取教学点数量并限幅（不超过最大值和max_count）
    read_count = (uint16)flash_union_buffer[FLASH_TEACH_COUNT_IDX].uint32_type;
    if(read_count > FLASH_TEACH_POINT_MAX)
    {
        read_count = FLASH_TEACH_POINT_MAX;
    }
    if(read_count > max_count)
    {
        read_count = max_count;
    }

    // 逐个读取教学点到数组
    for(i = 0; i < read_count; ++i)
    {
        base = (uint16)(i * FLASH_TEACH_POINT_WORDS);  // 计算当前教学点在缓冲区的起始索引
        x_list[i] = flash_union_buffer[base + 0].float_type;      // 读取x坐标
        y_list[i] = flash_union_buffer[base + 1].float_type;      // 读取y坐标
        speed_list[i] = flash_union_buffer[base + 2].float_type;  // 读取速度
    }

    return read_count;  // 返回实际读取的教学点数量
}

/**
 * @brief 清空Flash中的教学路径
 * @details 擦除教学路径存储的Flash页（FLASH_TEACH_PAGE_INDEX）
 */
void FLASH_teach_clear(void)
{
    // 检查Flash页是否有效，有效则擦除
    if(flash_check(FLASH_SECTION_INDEX, FLASH_TEACH_PAGE_INDEX))
    {
        flash_erase_page(FLASH_SECTION_INDEX, FLASH_TEACH_PAGE_INDEX);
    }
}

/**
 * @brief 清空所有Flash数据
 * @details 擦除前12页Flash数据（包含平衡参数和教学路径等所有存储内容）
 */
void clear_flash_data(void)
{
    int i;

    // 循环擦除前12页Flash
    for(i = 0; i < 12; ++i)
    {
        flash_erase_page(FLASH_SECTION_INDEX, i);
    }
}
