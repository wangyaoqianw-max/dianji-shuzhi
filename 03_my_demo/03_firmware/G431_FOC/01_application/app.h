/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file app.h
 * @brief 声明裸机应用的节拍与轮询入口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef G431_FOC_APP_H
#define G431_FOC_APP_H

#include <stdbool.h>
#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 推进一步 UART 和 CAN FD 验证逻辑，由主循环调用。
 */
void app_poll(void);

/**
 * @brief 在 1 ms 系统节拍中分频发布遥测快照。
 */
void app_on_tick(void);

/* ADC 注入序列结束后调用，raw 仅在本次回调内有效。 */
void app_on_current_sample(const uint16_t raw[3]);

/** @brief 锁存 nFAULT 故障并关断 PWM。可从 EXTI 中断调用。 */
void app_on_driver_fault(bool fromExti, uint32_t cycles, uint32_t pins, uint32_t bdtr);
void app_on_driver_exti(uint32_t cycles, uint32_t pins, uint32_t bdtr, bool pendingBeforeSleep);

/** @brief 返回本次启动以来的 nFAULT 锁存状态。 */
bool app_driver_fault_is_latched(void);

#endif /* G431_FOC_APP_H */
