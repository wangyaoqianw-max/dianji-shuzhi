/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_command.c
 * @brief 编解码串口和 CAN FD 共用的定长命令。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "service_command.h"

/* ============================ 帧校验 ================================= */

static uint8_t command_crc(const uint8_t frame[SERVICE_COMMAND_BYTES])
{
    uint8_t crc = 0U;
    for (unsigned int i = 0U; i < SERVICE_COMMAND_BYTES - 1U; ++i) {
        crc ^= frame[i];
        for (unsigned int bit = 0U; bit < 8U; ++bit) {
            crc = (uint8_t)((crc << 1U) ^ ((crc & 0x80U) != 0U ? 0x07U : 0U));
        }
    }
    return crc;
}

/* ============================ 对外接口 ============================== */

bool service_command_decode(const uint8_t frame[SERVICE_COMMAND_BYTES], service_command_t *command)
{
    if (frame[0] != SERVICE_COMMAND_SYNC || frame[7] != command_crc(frame)) {
        return false;
    }
    const uint32_t value = (uint32_t)frame[3] | ((uint32_t)frame[4] << 8U) |
                           ((uint32_t)frame[5] << 16U) | ((uint32_t)frame[6] << 24U);
    command->opcode = frame[1];
    command->sequence = frame[2];
    command->value = value <= INT32_MAX ?
        (int32_t)value : -1 - (int32_t)(UINT32_MAX - value);
    return true;
}

void service_command_encode(uint8_t frame[SERVICE_COMMAND_BYTES], service_command_t command)
{
    const uint32_t value = (uint32_t)command.value;
    frame[0] = SERVICE_COMMAND_SYNC;
    frame[1] = command.opcode;
    frame[2] = command.sequence;
    for (unsigned int i = 0U; i < 4U; ++i) {
        frame[i + 3U] = (uint8_t)(value >> (8U * i));
    }
    frame[7] = command_crc(frame);
}
