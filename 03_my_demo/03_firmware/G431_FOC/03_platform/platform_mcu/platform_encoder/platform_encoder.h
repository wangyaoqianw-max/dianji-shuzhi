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

#define PLATFORM_ENCODER_READ_BUDGET_US 60U

typedef enum {
    PLATFORM_ENCODER_OK,
    PLATFORM_ENCODER_SPI_FAILURE,
    PLATFORM_ENCODER_COHERENCE_FAILURE,
    PLATFORM_ENCODER_PARITY_FAILURE,
    PLATFORM_ENCODER_DEADLINE
} platform_encoder_failure_t;

typedef struct {
    platform_encoder_failure_t reason;
    platform_spi_result_t spiResult;
    uint32_t startCycles;
    uint32_t elapsedCycles;
    uint8_t stage; /* 1=首高字节，2=低字节，3=复核高字节，4=状态 */
    uint8_t retries;
    uint8_t high;
    uint8_t low;
    uint8_t highAgain;
    uint8_t status;
} platform_encoder_read_diag_t;

typedef struct {
    uint32_t coherenceMismatches;
    uint32_t recoveredSamples;
    uint32_t maxElapsedCycles;
} platform_encoder_read_stats_t;

platform_encoder_read_diag_t platform_encoder_last_read_diag(void);
platform_encoder_read_stats_t platform_encoder_read_stats(void);
void platform_encoder_init(platform_spi_start16_t start);
bool platform_encoder_start(void);

/* Only the foreground consumes results. The ISR never overwrites an unread result. */
typedef enum {
    PLATFORM_ENCODER_PENDING,
    PLATFORM_ENCODER_VALID,
    PLATFORM_ENCODER_INVALID
} platform_encoder_result_t;

platform_encoder_result_t platform_encoder_take(uint16_t *angle, uint8_t *status,
                                                  uint32_t *sampleCycles);

#endif
