/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_calibration.c
 * @brief 实现零电流采样统计与编码器参考坐标换算。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "service_calibration.h"

#include <math.h>

#include "control_config.h"

/* ============================ 内部状态 ============================== */

#define CALIBRATION_TURN_RAD 6.28318530718f

static calibration_snapshot_t g_snapshot = {
    .offset = {CONTROL_CURRENT_ZERO_A_RAW, CONTROL_CURRENT_ZERO_B_RAW, CONTROL_CURRENT_ZERO_C_RAW},
    .direction = 1,
};
static uint32_t g_sum[3];
static uint16_t g_minimum[3];
static uint16_t g_maximum[3];

static float calibration_wrap(float angleRad)
{
    const float wrapped = fmodf(angleRad, CALIBRATION_TURN_RAD);
    return wrapped < 0.0f ? wrapped + CALIBRATION_TURN_RAD : wrapped;
}

/* ============================ 对外接口 ============================== */

void service_calibration_start_current(void)
{
    for (unsigned int i = 0U; i < 3U; ++i) {
        g_sum[i] = 0U;
        g_minimum[i] = UINT16_MAX;
        g_maximum[i] = 0U;
    }
    g_snapshot.sampleCount = 0U;
    g_snapshot.state = CALIBRATION_CURRENT_COLLECTING;
}

void service_calibration_on_current_sample(const uint16_t raw[3])
{
    if (g_snapshot.state != CALIBRATION_CURRENT_COLLECTING) {
        return;
    }
    for (unsigned int i = 0U; i < 3U; ++i) {
        g_sum[i] += raw[i];
        if (raw[i] < g_minimum[i]) {
            g_minimum[i] = raw[i];
        }
        if (raw[i] > g_maximum[i]) {
            g_maximum[i] = raw[i];
        }
    }
    if (++g_snapshot.sampleCount < CONTROL_CURRENT_ZERO_SAMPLES) {
        return;
    }

    uint16_t offset[3];
    for (unsigned int i = 0U; i < 3U; ++i) {
        const uint32_t span = (uint32_t)g_maximum[i] - g_minimum[i];
        offset[i] = (uint16_t)((g_sum[i] + CONTROL_CURRENT_ZERO_SAMPLES / 2U) /
                              CONTROL_CURRENT_ZERO_SAMPLES);
        if (span > CONTROL_CURRENT_ZERO_MAX_SPAN ||
            offset[i] < CONTROL_CURRENT_ZERO_MIN_RAW ||
            offset[i] > CONTROL_CURRENT_ZERO_MAX_RAW) {
            g_snapshot.state = CALIBRATION_CURRENT_REJECTED;
            return;
        }
    }
    for (unsigned int i = 0U; i < 3U; ++i) {
        g_snapshot.offset[i] = offset[i];
    }
    g_snapshot.state = CALIBRATION_CURRENT_DONE;
}

void service_calibration_abort_current(void)
{
    if (g_snapshot.state == CALIBRATION_CURRENT_COLLECTING) {
        g_snapshot.state = CALIBRATION_CURRENT_ABORTED;
    }
}

calibration_snapshot_t service_calibration_get_snapshot(void)
{
    return g_snapshot;
}

bool service_calibration_set_current_offsets(const uint16_t offset[3])
{
    for (unsigned int i = 0U; i < 3U; ++i) {
        if (offset[i] < CONTROL_CURRENT_ZERO_MIN_RAW || offset[i] > CONTROL_CURRENT_ZERO_MAX_RAW) {
            return false;
        }
    }
    for (unsigned int i = 0U; i < 3U; ++i) {
        g_snapshot.offset[i] = offset[i];
    }
    return true;
}

bool service_calibration_set_direction(int8_t direction)
{
    if (direction != -1 && direction != 1) {
        return false;
    }
    if (direction != g_snapshot.direction) {
        g_snapshot.direction = direction;
        g_snapshot.mechanicalZeroValid = false;
        g_snapshot.electricalReferenceValid = false;
        g_snapshot.mechanicalZeroRad = 0.0f;
        g_snapshot.electricalOffsetRad = 0.0f;
    }
    return true;
}

void service_calibration_set_mechanical_zero(float mechanicalRad)
{
    g_snapshot.mechanicalZeroRad = mechanicalRad;
    g_snapshot.mechanicalZeroValid = true;
}

void service_calibration_set_electrical_reference(float rawElectricalRad, float knownElectricalRad)
{
    g_snapshot.electricalOffsetRad =
        calibration_wrap((float)g_snapshot.direction * rawElectricalRad - knownElectricalRad);
    g_snapshot.electricalReferenceValid = true;
}

void service_calibration_invalidate_electrical_reference(void)
{
    g_snapshot.electricalReferenceValid = false;
}

float service_calibration_apply_electrical(float rawElectricalRad)
{
    return calibration_wrap((float)g_snapshot.direction * rawElectricalRad -
                            g_snapshot.electricalOffsetRad);
}

float service_calibration_apply_mechanical(float mechanicalRad)
{
    return (float)g_snapshot.direction * (mechanicalRad - g_snapshot.mechanicalZeroRad);
}
