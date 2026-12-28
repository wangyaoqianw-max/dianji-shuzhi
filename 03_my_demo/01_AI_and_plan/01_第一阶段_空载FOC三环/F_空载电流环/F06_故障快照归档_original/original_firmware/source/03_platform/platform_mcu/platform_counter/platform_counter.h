/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_counter.h
 * @brief 声明自由运行计数器的读取、差值和单位换算接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_COUNTER_H
#define PLATFORM_COUNTER_H

/* ============================ 头文件依赖 ============================ */

#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 启动自由运行计数器。
 * @note 在开始给编码器等板级采样打时间戳前调用。
 */
void platform_counter_init(void);

/**
 * @brief 读取自由运行计数器。
 * @return 当前 32 位原始计数，回绕周期由计数频率决定。
 */
uint32_t platform_counter_get_ticks(void);

/**
 * @brief 计算从指定计数值起经过的计数，处理一次回绕。
 * @param[in] startTicks 起始计数。
 * @return 经过的计数，最大值对应 100 毫秒。
 */
uint32_t platform_counter_elapsed_ticks(uint32_t startTicks);

/**
 * @brief 将当前原始计数换算为微秒。
 * @return 当前计数对应的微秒值。
 * @note 用于显示或记录。在原始计数回绕时跳变，计算间隔时使用差值接口。
 */
uint32_t platform_counter_get_us(void);

/**
 * @brief 计算从起始计数到当前的微秒间隔。
 * @param[in] startTicks 起始计数。
 * @return 间隔，最大为 100000 微秒。
 */
uint32_t platform_counter_elapsed_us(uint32_t startTicks);

/**
 * @brief 将计数换算为微秒。
 * @param[in] ticks 待换算的计数。
 * @return 微秒数。
 */
uint32_t platform_counter_ticks_to_us(uint32_t ticks);

#endif /* PLATFORM_COUNTER_H */
