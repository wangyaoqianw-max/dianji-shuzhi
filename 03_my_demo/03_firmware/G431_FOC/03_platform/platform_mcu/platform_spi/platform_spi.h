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

#include <stdint.h>

typedef enum {
    PLATFORM_SPI_OK,
    PLATFORM_SPI_RX_TIMEOUT,
    PLATFORM_SPI_BUSY_TIMEOUT,
    PLATFORM_SPI_DEADLINE,
    PLATFORM_SPI_DMA_ERROR,
    PLATFORM_SPI_COMPLETION_UNCERTAIN,
    PLATFORM_SPI_RESULT_COUNT
} platform_spi_result_t;

typedef void (*platform_spi_done_t)(platform_spi_result_t result, uint16_t rx,
                                     uint32_t midpointCycles);
typedef void (*platform_spi_start16_t)(uint16_t tx, uint32_t deadlineCycles,
                                       platform_spi_done_t done);

void platform_spi_encoder_init(void);
void platform_spi_encoder_start16(uint16_t tx, uint32_t deadlineCycles,
                                  platform_spi_done_t done);

#endif
