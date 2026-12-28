/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_uart_g431.c
 * @brief 将平台串口发送接入 STM32G431 USART1。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "platform_uart.h"

#include "usart.h"

bool platform_uart_send(const uint8_t *data, uint16_t length, uint32_t timeoutMs)
{
    return HAL_UART_Transmit(&huart1, data, length, timeoutMs) == HAL_OK;
}

bool platform_uart_receive_byte(uint8_t *data)
{
    const uint32_t status = USART1->ISR;
    if ((status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        (void)USART1->RDR;
        return false;
    }
    if ((status & USART_ISR_RXNE) == 0U) {
        return false;
    }
    *data = (uint8_t)USART1->RDR;
    return true;
}
