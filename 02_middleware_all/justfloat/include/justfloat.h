/******************************************************************************
 * Copyright (c) 2026 JustFloat component contributors
 * @file justfloat.h
 * @brief 平台无关的 JustFloat 波形帧编码接口。
 * @author JustFloat component contributors
 * @date 2026-12-21
 * @version 0.1.0
 *
 * @par 依赖
 * 标准 C 头文件 stddef.h 和 stdint.h。
 ******************************************************************************/

#ifndef JUSTFLOAT_H
#define JUSTFLOAT_H

/* ============================ 头文件依赖 ============================ */

#include <stddef.h>
#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 将一组通道数值编码为小端 binary32 数组，并追加 JustFloat 帧尾。
 * @param[in] userContext 回调上下文占位，可传 NULL，编码器不读取该指针。
 * @param[in] values 包含 channelCount 个数值的只读数组。
 * @param[in] channelCount 通道数，至少为 1。
 * @param[out] frame 调用方提供的输出缓冲区，与输入数组不重叠。
 * @param[in] frameCapacity 输出缓冲区的容量，单位为字节。
 * @return 成功时返回 4 × channelCount + 4 字节。失败时返回 0 且不修改输出。
 * @note 输入数组在调用期间须保持有效且内容稳定。通道值 +Inf 与帧尾冲突，
 *       包含该值时拒绝整帧。支持 float 为 IEEE-754 binary32 且字节排列
 *       与 uint32_t 一致的 C99 平台。
 */
size_t justfloat_encode(
    void *userContext,
    const float *values,
    size_t channelCount,
    uint8_t *frame,
    size_t frameCapacity);

#endif /* JUSTFLOAT_H */
