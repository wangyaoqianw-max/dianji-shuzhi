/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file telemetry_tx_g431.c
 * @brief 接入 USART1 异步发送完成事件和 MCU 临界区。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "telemetry_tx_g431.h"

#include "usart.h"

/* ============================ 内部状态 ============================== */

static telemetry_tx_t *g_activeTelemetry;

/* ============================ 对外接口 ============================== */

bool telemetry_tx_g431_start(void *context, const uint8_t *frame, size_t length)
{
    if (length == 0U || length > UINT16_MAX) {
        return false;
    }

    const uintptr_t previousState = telemetry_tx_g431_enter_critical(context);
    const bool isAccepted = HAL_UART_Transmit_IT(&huart1, frame, (uint16_t)length) == HAL_OK;
    if (isAccepted) {
        g_activeTelemetry = context;
    }
    telemetry_tx_g431_exit_critical(context, previousState);
    return isAccepted;
}

uintptr_t telemetry_tx_g431_enter_critical(void *context)
{
    (void)context;
    const uint32_t previousState = __get_PRIMASK();
    __disable_irq();
    return previousState;
}

void telemetry_tx_g431_exit_critical(void *context, uintptr_t previousState)
{
    (void)context;
    __set_PRIMASK((uint32_t)previousState);
}

/* ============================ HAL 回调 ============================== */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1 && g_activeTelemetry != NULL) {
        telemetry_tx_t *telemetry = g_activeTelemetry;
        g_activeTelemetry = NULL;
        telemetry_tx_on_tx_result(telemetry, true);
    }
}
