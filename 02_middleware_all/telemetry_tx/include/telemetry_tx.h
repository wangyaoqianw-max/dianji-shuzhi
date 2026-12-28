/******************************************************************************
 * Copyright (c) 2026 telemetry_tx contributors
 * @file telemetry_tx.h
 * @brief 平台无关的异步调试遥测发送接口。
 * @author telemetry_tx contributors
 * @date 2026-12-21
 * @version 0.1.0
 *
 * @par 依赖
 * 标准 C 头文件 stdbool.h、stddef.h 和 stdint.h。
 *
 * @par 调用顺序
 * 初始化实例后，由采样入口发布快照，主循环处理发送，
 * 传输适配层在释放帧缓冲后回报发送结果。
 ******************************************************************************/

#ifndef TELEMETRY_TX_H
#define TELEMETRY_TX_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ============================ 平台接入回调 ========================== */

/**
 * @brief 将一组通道数值编码为待发送的字节帧。
 * @param[in] userContext 使用方在配置中提供的上下文。
 * @param[in] values 本次编码的快照，只在回调期间读取。
 * @param[in] channelCount 快照包含的通道数。
 * @param[out] frame 编码结果的目标缓冲区。
 * @param[in] frameCapacity 目标缓冲区的容量，单位为字节。
 * @return 实际写入的字节数，编码失败时返回 0。
 */
typedef size_t (*telemetry_tx_encode_fn_t)(
    void *userContext,
    const float *values,
    size_t channelCount,
    uint8_t *frame,
    size_t frameCapacity);

/**
 * @brief 尝试接收一帧并启动异步发送。
 * @param[in] userContext 使用方在配置中提供的上下文。
 * @param[in] frame 本次发送的只读帧缓冲区。
 * @param[in] frameLength 帧的有效长度，单位为字节。
 * @return true 表示接收成功。传输层停止读取 frame 后须回报一次结果，也可在本回调内回报。
 *         false 表示拒绝接收。传输层不得持有 frame，也不得回报发送结果。
 */
typedef bool (*telemetry_tx_start_fn_t)(void *userContext, const uint8_t *frame, size_t frameLength);

/** @brief 进入临界区，返回退出时用于恢复原状态的值。 */
typedef uintptr_t (*telemetry_tx_enter_critical_fn_t)(void *userContext);

/** @brief 使用同次进入临界区返回的值恢复原状态。 */
typedef void (*telemetry_tx_exit_critical_fn_t)(void *userContext, uintptr_t previousState);

/* ============================ 配置与运行状态 ======================== */

/** @brief 使用方提供的接入回调和固定容量缓冲区。 */
typedef struct {
    void *userContext;
    telemetry_tx_encode_fn_t encode;
    telemetry_tx_start_fn_t start;
    telemetry_tx_enter_critical_fn_t enterCritical;
    telemetry_tx_exit_critical_fn_t exitCritical;

    float *pendingValues;     /* 最新待发快照，由采样入口更新。 */
    float *workingValues;     /* 发送服务取走的快照，在临界区外用于编码。 */
    size_t channelCount;      /* 两份快照各自容纳的通道数。 */

    uint8_t *frame;           /* 唯一的发送帧缓冲区，发送期间由传输层读取。 */
    size_t frameCapacity;     /* 帧缓冲区容量，单位为字节。 */
} telemetry_tx_config_t;

/** @brief 各发送结果的累计次数。 */
typedef struct {
    uint32_t completedCount;        /* 传输层已回报发送成功。 */
    uint32_t skippedCount;          /* 旧快照因被更新的样本替代而丢弃。 */
    uint32_t startFailureCount;     /* 传输层拒绝启动发送。 */
    uint32_t transferFailureCount;  /* 传输层接受帧后回报失败。 */
    uint32_t encodeFailureCount;    /* 编码失败或结果超出帧容量。 */
} telemetry_tx_stats_t;

/** @brief 遥测实例，由调用方分配，字段由模块维护。 */
typedef struct {
    telemetry_tx_config_t config;
    telemetry_tx_stats_t stats;
    bool hasPending;          /* 待发槽中有一份尚未取走的快照。 */
    bool isSending;           /* 帧缓冲已预留给传输层，等待发送结果。 */
} telemetry_tx_t;

/* ============================ 对外接口 ============================== */

/**
 * @brief 初始化尚未运行的实例并复制配置。
 * @param[out] telemetry 实例，后续由模块独占其内部状态。
 * @param[in] config 两个独立的 float 缓冲各容纳 channelCount 个值，frame 容纳
 *                   frameCapacity 字节。缓冲彼此不重叠，且在实例使用期间有效。
 * @return 配置有效并完成初始化时返回 true。配置无效时实例不变。
 * @note 临界区由使用方实现，须同步采样发布、发送服务和发送结果回报。
 */
bool telemetry_tx_init(telemetry_tx_t *telemetry, const telemetry_tx_config_t *config);

/**
 * @brief 复制一组采样值并替换尚未取走的快照。
 * @param[in,out] telemetry 已初始化的遥测实例。
 * @param[in] values 在本次调用期间有效的 channelCount 个值。
 * @note 由单一采样入口调用。覆盖一份仍待发的样本时，跳样计数加一。
 */
void telemetry_tx_publish(telemetry_tx_t *telemetry, const float *values);

/**
 * @brief 空闲时取走一份快照，编码并尝试启动发送。
 * @param[in,out] telemetry 已初始化的遥测实例。
 * @note 仅由一个主循环或任务调用。回调内不得重入本函数。
 */
void telemetry_tx_process(telemetry_tx_t *telemetry);

/**
 * @brief 传输层停止读取帧缓冲后，回报该次发送结果。
 * @param[in,out] telemetry 启动该帧发送的遥测实例。
 * @param[in] isSuccessful true 表示发送完成，false 表示发送中途失败。
 */
void telemetry_tx_on_tx_result(telemetry_tx_t *telemetry, bool isSuccessful);

/**
 * @brief 在临界区内复制整组统计。
 * @param[in] telemetry 已初始化的遥测实例。
 * @return 当前统计快照，各计数超过 uint32_t 上限后回绕。
 */
telemetry_tx_stats_t telemetry_tx_get_stats(telemetry_tx_t *telemetry);

#endif /* TELEMETRY_TX_H */
