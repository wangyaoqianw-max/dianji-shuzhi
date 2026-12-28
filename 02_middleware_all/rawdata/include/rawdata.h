/******************************************************************************
 * Copyright (c) 2026 RawData component contributors
 * @file rawdata.h
 * @brief 平台无关的原始字节异步发送接口。
 * @author RawData component contributors
 * @date 2026-12-21
 * @version 0.1.0
 *
 * @par 依赖
 * 标准 C 头文件 stdbool.h、stddef.h 和 stdint.h。
 ******************************************************************************/

#ifndef RAWDATA_H
#define RAWDATA_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ============================ 传输接入回调 ========================== */

/**
 * @brief 尝试启动原始字节的异步传输。
 * @param[in] userContext 调用方提供的传输上下文，可传 NULL。
 * @param[in] data 调用方提供的只读缓冲区。
 * @param[in] length 有效长度，单位为字节。
 * @return true 表示传输层已接受缓冲区，并会在停止读取后回报一次结果。
 *         false 表示本次提交被拒绝，传输层不得持有该缓冲区或回报本次结果。
 * @note 回报允许发生在启动回调返回之前。结果由传输适配层交给应用。
 */
typedef bool (*rawdata_start_fn_t)(void *userContext, const uint8_t *data, size_t length);

/* ============================ 对外接口 ============================== */

/**
 * @brief 将原始字节指针和长度直接交给异步发送回调。
 * @param[in] start 异步发送启动回调。
 * @param[in] userContext 原样交给 start 的上下文。
 * @param[in] data 至少包含 length 个有效字节的缓冲区。
 * @param[in] length 发送长度，单位为字节，必须大于 0。
 * @return 传输层接受时返回 true。回调或数据指针为空、长度为零、
 *         传输层忙或其他启动失败时返回 false。
 * @note 调用方须保持缓冲区有效且内容不变，直到传输层停止读取并回报结果。
 *       返回 true 仅表示本次提交被接受，发送成败以传输层回报为准。
 */
bool rawdata_send(rawdata_start_fn_t start, void *userContext, const uint8_t *data, size_t length);

#endif /* RAWDATA_H */
