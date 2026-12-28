/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_fdcan.h
 * @brief 声明标准 ID、关闭 BRS 的 CAN FD 轮询接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_FDCAN_H
#define PLATFORM_FDCAN_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 数据类型 ============================== */

#define PLATFORM_FDCAN_MAX_DATA_BYTES 64U

typedef struct {
    uint16_t id; /**< 11 位标准 ID。 */
    uint8_t length; /**< 有效载荷字节数。 */
    uint8_t data[PLATFORM_FDCAN_MAX_DATA_BYTES];
} platform_fdcan_frame_t;

/* ============================ 对外接口 ============================== */

/**
 * @brief 在板级外设初始化后启动 CAN FD，接收指定标准 ID。
 * @param[in] rxId 接收标准 ID，范围为 0 至 0x7FF。
 * @return 接收过滤器配置和控制器启动成功时返回 true。
 */
bool platform_fdcan_start(uint16_t rxId);

/**
 * @brief 检查发送 FIFO 是否有可用元素。
 * @return 有可用元素时返回 true。
 */
bool platform_fdcan_can_send(void);

/**
 * @brief 轮询接收一个标准 CAN FD 数据帧。
 * @param[out] frame 接收缓冲区。为 true 时字段有效。
 * @return 取到 BRS 关闭的 CAN FD 帧时返回 true。
 */
bool platform_fdcan_receive(platform_fdcan_frame_t *frame);

/**
 * @brief 将标准 CAN FD 数据帧复制到发送 FIFO，BRS 保持关闭。
 * @param[in] frame 待发送帧。长度须为 0 至 8，或 12、16、20、24、32、48、64 字节。
 * @return true 表示已入队。调用返回后可复用 frame。
 */
bool platform_fdcan_send(const platform_fdcan_frame_t *frame);

#endif /* PLATFORM_FDCAN_H */
