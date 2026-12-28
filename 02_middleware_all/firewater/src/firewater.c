/******************************************************************************
 * Copyright (c) 2026 FireWater component contributors
 * @file firewater.c
 * @brief 校验、计量并生成 FireWater 文本帧。
 * @author FireWater component contributors
 * @date 2026-12-21
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "firewater.h"

#include <float.h>
#include <locale.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ============================ 帧格式常量 ============================ */

#define FIREWATER_DECIMAL_DIGITS 3
#define FIREWATER_MIN_CHANNEL_SIZE (1U + 1U + FIREWATER_DECIMAL_DIGITS + 1U)

/* 预留最大整数位、舍入进位、负号、小数点、小数位和格式化结束符。 */
#define FIREWATER_VALUE_CAPACITY (FLT_MAX_10_EXP + FIREWATER_DECIMAL_DIGITS + 5)

/* ============================ 波形帧编码 ============================ */

size_t firewater_encode(
    void *userContext,
    const float *values,
    size_t channelCount,
    uint8_t *frame,
    size_t frameCapacity)
{
    (void)userContext;

    if (values == NULL || frame == NULL || channelCount == 0U ||
        channelCount > frameCapacity / FIREWATER_MIN_CHANNEL_SIZE) {
        return 0U;
    }

    /* 逗号用于分隔通道，不能同时出现在数值的小数点位置。 */
    if (strcmp(localeconv()->decimal_point, ".") != 0) {
        return 0U;
    }

    size_t frameLength = 0U;
    for (size_t index = 0U; index < channelCount; index++) {
        if (!isfinite(values[index])) {
            return 0U;
        }

        const int length = snprintf(NULL, 0U, "%.*f", FIREWATER_DECIMAL_DIGITS, (double)values[index]);

        /* 为当前通道预留逗号或 LF，先校验剩余容量再累计长度。 */
        if (length < 0 || (size_t)length >= frameCapacity - frameLength) {
            return 0U;
        }
        frameLength += (size_t)length + 1U;
    }

    /* 逐通道使用临时字符串，调用方只需为线上字节留空间。 */
    char valueText[FIREWATER_VALUE_CAPACITY];
    size_t offset = 0U;
    for (size_t index = 0U; index < channelCount; index++) {
        const int length = snprintf(valueText, sizeof(valueText), "%.*f",
                                    FIREWATER_DECIMAL_DIGITS, (double)values[index]);

        if (length < 0 || (size_t)length >= sizeof(valueText)) {
            return 0U;
        }

        memcpy(&frame[offset], valueText, (size_t)length);
        offset += (size_t)length;
        frame[offset] = (index == channelCount - 1U) ? '\n' : ',';
        offset++;
    }

    return frameLength;
}
