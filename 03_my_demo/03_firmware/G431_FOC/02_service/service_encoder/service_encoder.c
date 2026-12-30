/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_encoder.c
 * @brief 管理编码器反馈、解绕与测速。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#include "service_encoder.h"

#include "board_config.h"
#include "motor_config.h"
#include "platform_encoder.h"

#define ENCODER_RAD_PER_COUNT (6.28318530718f / (float)ENCODER_COUNTS_PER_TURN)
#define ENCODER_SPEED_WINDOW_SAMPLES 6U
#define ENCODER_MAX_SAMPLE_GAP_CYCLES ((BOARD_TIMER_CLOCK_HZ / 1000U) * 5U)

static service_encoder_sample_t g_sample;

bool service_encoder_poll(void)
{
    static bool hasPrevious;
    static uint16_t previous;
    static int64_t relativeCount;
    static uint32_t previousCycles;
    static uint32_t windowCycles[ENCODER_SPEED_WINDOW_SAMPLES];
    static int64_t windowCounts[ENCODER_SPEED_WINDOW_SAMPLES];
    static uint32_t windowHead;
    static uint32_t windowCount;
    uint16_t angle = 0U;
    uint8_t status = 0U;
    uint32_t sampleCycles = 0U;

    const platform_encoder_result_t result = platform_encoder_take(&angle, &status, &sampleCycles);
    if (result == PLATFORM_ENCODER_PENDING) return false;
    g_sample.valid = result == PLATFORM_ENCODER_VALID;
    g_sample.speedValid = false;
    g_sample.speedRadS = 0.0f;
    if (!g_sample.valid) {
        hasPrevious = false;
        windowCount = 0U;
        return true;
    }

    const uint32_t interval = sampleCycles - previousCycles;
    if (hasPrevious && interval != 0U && interval <= ENCODER_MAX_SAMPLE_GAP_CYCLES) {
        int32_t delta = (int32_t)angle - (int32_t)previous;
        if (delta > ENCODER_COUNTS_PER_TURN / 2) {
            delta -= ENCODER_COUNTS_PER_TURN;
        } else if (delta < -ENCODER_COUNTS_PER_TURN / 2) {
            delta += ENCODER_COUNTS_PER_TURN;
        }
        relativeCount += delta;
    } else {
        /* 丢样后重新建立测速窗口，缺失期间的位移不计入连续位置。 */
        windowCount = 0U;
    }
    previous = angle;
    previousCycles = sampleCycles;
    hasPrevious = true;

    windowCycles[windowHead] = sampleCycles;
    windowCounts[windowHead] = relativeCount;
    windowHead = (windowHead + 1U) % ENCODER_SPEED_WINDOW_SAMPLES;
    if (windowCount < ENCODER_SPEED_WINDOW_SAMPLES) {
        ++windowCount;
    }
    if (windowCount == ENCODER_SPEED_WINDOW_SAMPLES) {
        const uint32_t duration = sampleCycles - windowCycles[windowHead];
        if (duration != 0U) {
            g_sample.speedRadS = (float)(relativeCount - windowCounts[windowHead]) *
                                 ENCODER_RAD_PER_COUNT *
                                 ((float)BOARD_TIMER_CLOCK_HZ / (float)duration);
            g_sample.speedValid = true;
        }
    }

    g_sample.raw = angle;
    g_sample.status = status;
    g_sample.sampleCycles = sampleCycles;
    g_sample.mechanicalRad = (float)angle * ENCODER_RAD_PER_COUNT;
    g_sample.relativeRad = (float)relativeCount * ENCODER_RAD_PER_COUNT;
    const uint32_t electricalCount =
        ((uint32_t)angle * MOTOR_POLE_PAIRS) % (uint32_t)ENCODER_COUNTS_PER_TURN;
    g_sample.electricalRad = (float)electricalCount * ENCODER_RAD_PER_COUNT;
    return true;
}

service_encoder_sample_t service_encoder_get_sample(void)
{
    return g_sample;
}
