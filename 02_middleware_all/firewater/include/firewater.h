/******************************************************************************
 * Copyright (c) 2026 FireWater component contributors
 * @file firewater.h
 * @brief 平台无关的 FireWater 文本帧编码接口。
 * @author FireWater component contributors
 * @date 2026-12-21
 * @version 0.1.0
 *
 * @par 依赖
 * 标准 C 头文件 stddef.h 和 stdint.h。
 ******************************************************************************/

#ifndef FIREWATER_H
#define FIREWATER_H

/* ============================ 头文件依赖 ============================ */

#include <stddef.h>
#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 将有限浮点数编码为三位小数、逗号分隔、LF 结尾的 FireWater 文本帧。
 * @param[in] userContext 回调上下文占位，可传 NULL。
 * @param[in] values 包含 channelCount 个数值的只读数组。
 * @param[in] channelCount 通道数，至少为 1。
 * @param[out] frame 调用方提供的输出缓冲区，与 values 不重叠。
 * @param[in] frameCapacity 输出缓冲区的容量，单位为字节。
 * @return 成功时返回含 LF 的有效字节数，失败时返回 0。输出无需字符串结束符。
 * @note 输入内容、数值区域设置和浮点舍入模式在调用期间须保持稳定。
 *       执行字符集须兼容 ASCII，数值区域的小数点须为英文句点。
 */
size_t firewater_encode(
    void *userContext,
    const float *values,
    size_t channelCount,
    uint8_t *frame,
    size_t frameCapacity);

#endif /* FIREWATER_H */
