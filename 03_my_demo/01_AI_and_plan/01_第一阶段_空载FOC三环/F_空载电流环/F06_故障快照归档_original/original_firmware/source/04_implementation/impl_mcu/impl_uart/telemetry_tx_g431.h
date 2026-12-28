/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file telemetry_tx_g431.h
 * @brief 声明 G431 上的遥测发送与临界区回调。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef TELEMETRY_TX_G431_H
#define TELEMETRY_TX_G431_H

/* ============================ 头文件依赖 ============================ */

#include "telemetry_tx.h"

/* ============================ 对外接口 ============================== */

/**
 * @brief 将帧交给 USART1 中断发送。
 * @param[in] context 本次发送对应的 telemetry_tx 实例。
 * @param[in] frame 帧缓冲区，发送完成前由 USART1 持有读取权。
 * @param[in] length 帧字节数，范围为 1 至 UINT16_MAX。
 * @return USART1 接受帧时返回 true，拒绝时帧归调用方管理。
 */
bool telemetry_tx_g431_start(void *context, const uint8_t *frame, size_t length);

/**
 * @brief 屏蔽可屏蔽中断并保存原状态。
 * @param[in] context 遥测实例，临界区回调无需读取。
 * @return 进入时的 PRIMASK。
 */
uintptr_t telemetry_tx_g431_enter_critical(void *context);

/**
 * @brief 恢复进入临界区前的中断状态。
 * @param[in] context 遥测实例，临界区回调无需读取。
 * @param[in] previousState 同次进入时返回的 PRIMASK。
 */
void telemetry_tx_g431_exit_critical(void *context, uintptr_t previousState);

#endif /* TELEMETRY_TX_G431_H */
