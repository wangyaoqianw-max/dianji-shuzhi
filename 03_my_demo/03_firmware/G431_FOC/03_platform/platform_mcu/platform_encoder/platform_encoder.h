/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_encoder.h
 * @brief 声明编码器协议接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_ENCODER_H
#define PLATFORM_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "platform_spi.h"

void platform_encoder_init(platform_spi_transfer16_t transfer);
/**
 * @brief 读取通过一致性和偶校验的角度样本。
 * @param[out] angle 14 位原始角度计数。
 * @param[out] status 编码器状态寄存器原值。
 * @param[out] sampleCycles 角度低字节 SPI 事务的中点时间。
 * @return 样本有效时返回 true。
 */
bool platform_encoder_read_raw(uint16_t *angle, uint8_t *status, uint32_t *sampleCycles);

#endif
