/******************************************************************************
 * Copyright (c) 2026 telemetry_tx contributors
 * @file telemetry_tx.c
 * @brief 最新快照交接与单帧异步发送。
 * @author telemetry_tx contributors
 * @date 2026-12-21
 * @version 0.1.0
 *
 * @par 依赖
 * telemetry_tx.h 提供公共接口，string.h 用于复制完整快照。
 *
 * @par 缓冲交接
 * 待发槽接收新样本，工作快照供发送服务编码，帧缓冲在发送结果回报前保持有效。
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "telemetry_tx.h"

#include <string.h>

/* ============================ 初始化 ================================ */

bool telemetry_tx_init(telemetry_tx_t *telemetry, const telemetry_tx_config_t *config)
{
    if (telemetry == NULL || config == NULL) {
        return false;
    }

    if (config->encode == NULL ||
        config->start == NULL ||
        config->enterCritical == NULL ||
        config->exitCritical == NULL) {
        return false;
    }

    if (config->pendingValues == NULL ||
        config->workingValues == NULL ||
        config->frame == NULL ||
        config->frameCapacity == 0U ||
        config->channelCount == 0U ||
        config->channelCount > SIZE_MAX / sizeof(float)) {
        return false;
    }

    *telemetry = (telemetry_tx_t){ .config = *config };
    return true;
}

/* ============================ 采样快照发布 ========================== */

void telemetry_tx_publish(telemetry_tx_t *telemetry, const float *values)
{
    const telemetry_tx_config_t *config = &telemetry->config;
    const size_t sampleSize = config->channelCount * sizeof(float);
    const uintptr_t previousState = config->enterCritical(config->userContext);

    if (telemetry->hasPending) {
        telemetry->stats.skippedCount++;
    }

    memcpy(config->pendingValues, values, sampleSize);
    telemetry->hasPending = true;
    config->exitCritical(config->userContext, previousState);
}

/* ============================ 主循环发送服务 ======================== */

void telemetry_tx_process(telemetry_tx_t *telemetry)
{
    const telemetry_tx_config_t *config = &telemetry->config;
    const size_t sampleSize = config->channelCount * sizeof(float);
    uintptr_t previousState = config->enterCritical(config->userContext);

    if (telemetry->isSending || !telemetry->hasPending) {
        config->exitCritical(config->userContext, previousState);
        return;
    }

    /* 在同一临界区内复制待发快照并清除标记，避免新发布的样本被一并清掉。 */
    memcpy(config->workingValues, config->pendingValues, sampleSize);
    telemetry->hasPending = false;
    config->exitCritical(config->userContext, previousState);

    /* 工作快照由发送服务独占，编码时采样入口可以继续更新待发槽。 */
    const size_t frameLength = config->encode(
        config->userContext,
        config->workingValues,
        config->channelCount,
        config->frame,
        config->frameCapacity);

    if (frameLength == 0U || frameLength > config->frameCapacity) {
        previousState = config->enterCritical(config->userContext);
        telemetry->stats.encodeFailureCount++;
        config->exitCritical(config->userContext, previousState);
        return;
    }

    /* 启动回调可能同步回报结果，因此要先标记帧缓冲已被占用。 */
    previousState = config->enterCritical(config->userContext);
    telemetry->isSending = true;
    config->exitCritical(config->userContext, previousState);

    if (config->start(config->userContext, config->frame, frameLength)) {
        return;
    }

    /* 启动期间可能发布了新样本。只有待发槽为空时才放回旧样本。 */
    previousState = config->enterCritical(config->userContext);
    telemetry->isSending = false;
    telemetry->stats.startFailureCount++;
    if (telemetry->hasPending) {
        telemetry->stats.skippedCount++;
    } else {
        memcpy(config->pendingValues, config->workingValues, sampleSize);
        telemetry->hasPending = true;
    }
    config->exitCritical(config->userContext, previousState);
}

/* ============================ 发送结果与统计 ======================== */

void telemetry_tx_on_tx_result(telemetry_tx_t *telemetry, bool isSuccessful)
{
    const telemetry_tx_config_t *config = &telemetry->config;
    const uintptr_t previousState = config->enterCritical(config->userContext);

    if (telemetry->isSending) {
        telemetry->isSending = false;
        if (isSuccessful) {
            telemetry->stats.completedCount++;
        } else {
            telemetry->stats.transferFailureCount++;
        }
    }
    config->exitCritical(config->userContext, previousState);
}

telemetry_tx_stats_t telemetry_tx_get_stats(telemetry_tx_t *telemetry)
{
    const telemetry_tx_config_t *config = &telemetry->config;
    const uintptr_t previousState = config->enterCritical(config->userContext);
    const telemetry_tx_stats_t stats = telemetry->stats;

    config->exitCritical(config->userContext, previousState);
    return stats;
}
