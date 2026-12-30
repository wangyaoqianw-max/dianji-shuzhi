/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_encoder.h
 * @brief 声明编码器反馈快照。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef SERVICE_ENCODER_H
#define SERVICE_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#define ENCODER_COUNTS_PER_TURN 16384

typedef struct {
    uint16_t raw;
    uint8_t status;
    bool valid;
    bool speedValid;       /**< 测速窗口已经完整建立。 */
    uint32_t sampleCycles; /**< 角度低字节 SPI 事务中点。 */
    float mechanicalRad;
    float relativeRad;
    float electricalRad;
    float speedRadS;
} service_encoder_sample_t;

/** @brief 主循环执行一次 SPI 采样，更新连续位置和测速快照。 */
bool service_encoder_poll(void);

/** @brief 读取最近快照，角度无效时保留上次有效位置。 */
service_encoder_sample_t service_encoder_get_sample(void);

#endif
