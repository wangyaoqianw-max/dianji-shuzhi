/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_spi.h
 * @brief 声明编码器 SPI 事务接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_SPI_H
#define PLATFORM_SPI_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 执行一次带片选的 16 位事务。
 * @param[in] tx 待发送的帧。
 * @param[out] rx 接收到的帧。
 * @param[out] midpointCycles 事务起止时刻的核心周期计数中点。
 * @return 成功返回 true，失败时不更新输出。
 */
typedef bool (*platform_spi_transfer16_t)(uint16_t tx, uint16_t *rx, uint32_t *midpointCycles);

void platform_spi_encoder_init(void);
bool platform_spi_encoder_transfer16(uint16_t tx, uint16_t *rx, uint32_t *midpointCycles);

#endif
