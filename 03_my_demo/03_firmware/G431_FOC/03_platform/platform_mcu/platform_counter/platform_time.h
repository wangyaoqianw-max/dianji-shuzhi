/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_time.h
 * @brief 声明主循环使用的毫秒时基接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_TIME_H
#define PLATFORM_TIME_H

/* ============================ 头文件依赖 ============================ */

#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 读取启动以来的毫秒计数。
 * @return 32 位毫秒计数，自然回绕。
 */
uint32_t platform_time_now_ms(void);

/** @brief 在启动阶段启用 DWT 核心周期计数器。 */
void platform_time_init_cycles(void);

/** @brief 读取 32 位核心周期计数，跨回绕用无符号减法求间隔。 */
uint32_t platform_time_now_cycles(void);

#endif /* PLATFORM_TIME_H */
