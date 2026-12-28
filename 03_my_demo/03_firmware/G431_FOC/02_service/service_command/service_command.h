/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_command.h
 * @brief 定义定长命令格式与编解码接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef SERVICE_COMMAND_H
#define SERVICE_COMMAND_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 帧布局 ============================== */

#define SERVICE_COMMAND_BYTES 8U
#define SERVICE_COMMAND_SYNC 0xA5U

typedef struct {
    uint8_t opcode;   /**< 命令码，响应帧置位 bit 7。 */
    uint8_t sequence; /**< 上位机序号，响应原样回传。 */
    int32_t value;    /**< 小端有符号负载，单位随命令定义。 */
} service_command_t;

/* ============================ 对外接口 ============================ */

/**
 * @brief 检查帧头和 CRC，解码共同命令载荷。
 * @param[in] frame 恰好 8 字节的完整命令帧。
 * @param[out] command 解码目标，失败时保留原内容。
 * @return 帧合法时返回 true。
 */
bool service_command_decode(const uint8_t frame[SERVICE_COMMAND_BYTES], service_command_t *command);

/**
 * @brief 编码命令或应答，并填写最后一字节 CRC。
 * @param[out] frame 至少能存放 8 字节的缓冲区。
 * @param[in] command 待编码字段的副本。
 */
void service_command_encode(uint8_t frame[SERVICE_COMMAND_BYTES], service_command_t command);

#endif
