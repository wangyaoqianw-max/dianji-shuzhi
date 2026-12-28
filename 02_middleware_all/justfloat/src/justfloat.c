/******************************************************************************
 * Copyright (c) 2026 JustFloat component contributors
 * @file justfloat.c
 * @brief 校验输入并生成 JustFloat 波形帧。
 * @author JustFloat component contributors
 * @date 2026-12-21
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "justfloat.h"

#include <float.h>
#include <string.h>

/* ============================ 格式约束与协议常量 ==================== */

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MIN_EXP != -125 || FLT_MAX_EXP != 128
#error "JustFloat requires IEEE-754 binary32 float"
#endif

typedef char justfloat_float_size_check_t[(sizeof(float) == sizeof(uint32_t)) ? 1 : -1];

#define JUSTFLOAT_WORD_SIZE 4U
#define JUSTFLOAT_TAIL_WORD UINT32_C(0x7F800000)

/* ============================ 内部字节处理 ========================== */

static uint32_t justfloat_read_word(const float *value)
{
    uint32_t word;

    /* 复制对象表示，保留原始浮点位模式并避免指针类型重解释。 */
    memcpy(&word, value, sizeof(word));
    return word;
}

static void justfloat_write_word(uint8_t *output, uint32_t word)
{
    output[0] = (uint8_t)word;
    output[1] = (uint8_t)(word >> 8U);
    output[2] = (uint8_t)(word >> 16U);
    output[3] = (uint8_t)(word >> 24U);
}

/* ============================ 波形帧编码 ============================ */

size_t justfloat_encode(
    void *userContext,
    const float *values,
    size_t channelCount,
    uint8_t *frame,
    size_t frameCapacity)
{
    (void)userContext;

    if (values == NULL || frame == NULL || channelCount == 0U) {
        return 0U;
    }

    /* 先比较容量，再计算帧长，避免通道数过大时乘加溢出。 */
    if (frameCapacity < JUSTFLOAT_WORD_SIZE ||
        channelCount > (frameCapacity - JUSTFLOAT_WORD_SIZE) / JUSTFLOAT_WORD_SIZE) {
        return 0U;
    }

    /* 整帧校验通过后才写入，避免中途发现保留值时留下部分帧。 */
    for (size_t index = 0U; index < channelCount; index++) {
        if (justfloat_read_word(&values[index]) == JUSTFLOAT_TAIL_WORD) {
            return 0U;
        }
    }

    for (size_t index = 0U; index < channelCount; index++) {
        justfloat_write_word(&frame[index * JUSTFLOAT_WORD_SIZE], justfloat_read_word(&values[index]));
    }

    const size_t payloadLength = channelCount * JUSTFLOAT_WORD_SIZE;

    justfloat_write_word(&frame[payloadLength], JUSTFLOAT_TAIL_WORD);
    return payloadLength + JUSTFLOAT_WORD_SIZE;
}
