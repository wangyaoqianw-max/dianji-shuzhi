/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_time_g431.c
 * @brief 映射 STM32G431 的 HAL 毫秒时基。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "platform_time.h"

#include "main.h"

uint32_t platform_time_now_ms(void)
{
    return HAL_GetTick();
}

void platform_time_init_cycles(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t platform_time_now_cycles(void)
{
    return DWT->CYCCNT;
}
