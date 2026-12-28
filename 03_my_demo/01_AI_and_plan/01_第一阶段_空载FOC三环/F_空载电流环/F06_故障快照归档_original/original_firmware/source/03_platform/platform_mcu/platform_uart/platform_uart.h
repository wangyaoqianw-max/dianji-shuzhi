/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_uart.h
 * @brief 声明轮询发送字节缓冲区的串口接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_UART_H
#define PLATFORM_UART_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 在主循环中阻塞发送串口数据。
 * @param[in] data 含 length 个有效字节的只读缓冲区。
 * @param[in] length 发送长度，单位为字节。
 * @param[in] timeoutMs 超时，单位为毫秒。
 * @return 全部字节发送完成时返回 true。失败时可能已发送部分数据。
 * @note 返回后调用方可复用缓冲区。
 */
bool platform_uart_send(const uint8_t *data, uint16_t length, uint32_t timeoutMs);

/* 非阻塞读取 USART1 的一个字节；传输错误时丢弃当前字节。 */
bool platform_uart_receive_byte(uint8_t *data);

#endif /* PLATFORM_UART_H */
