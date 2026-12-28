/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_calibration_store.c
 * @brief 编解码并校验三相零偏持久化记录。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "service_calibration_store.h"

#include <string.h>

#include "control_config.h"
#include "platform_flash.h"

/* ============================ 内部状态 ============================== */

#define CALIBRATION_STORE_MAGIC   UINT32_C(0x314F5A43) /* 小端字节为 CZO1 */
#define CALIBRATION_STORE_VERSION 1U
#define CALIBRATION_STORE_WORDS   4U

static calibration_store_state_t g_storeState;

/* ============================ 记录校验 ============================== */

static uint32_t calibration_store_crc(const uint32_t record[CALIBRATION_STORE_WORDS])
{
    uint32_t crc = UINT32_MAX;
    const uint8_t *const bytes = (const uint8_t *)record;
    for (uint32_t i = 0U; i < 3U * sizeof(uint32_t); ++i) {
        crc ^= bytes[i];
        for (uint32_t bit = 0U; bit < 8U; ++bit) {
            const bool lowBitSet = (crc & 1U) != 0U;
            crc >>= 1U;
            if (lowBitSet) {
                crc ^= UINT32_C(0xEDB88320);
            }
        }
    }
    return crc ^ UINT32_MAX;
}

static bool calibration_store_offsets_are_valid(const uint16_t offset[3])
{
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (offset[i] < CONTROL_CURRENT_ZERO_MIN_RAW || offset[i] > CONTROL_CURRENT_ZERO_MAX_RAW) {
            return false;
        }
    }
    return true;
}

static bool calibration_store_is_empty(const uint32_t record[CALIBRATION_STORE_WORDS])
{
    return record[0] == UINT32_MAX && record[1] == UINT32_MAX &&
           record[2] == UINT32_MAX && record[3] == UINT32_MAX;
}

/* ============================ 对外接口 ============================== */

bool service_calibration_store_load(uint16_t offset[3])
{
    uint32_t record[CALIBRATION_STORE_WORDS];
    if (!platform_flash_read((uint8_t *)record, sizeof(record))) {
        g_storeState = CALIBRATION_STORE_ERROR;
        return false;
    }
    if (calibration_store_is_empty(record)) {
        g_storeState = CALIBRATION_STORE_EMPTY;
        return false;
    }
    const uint16_t decoded[3] = {
        (uint16_t)record[1], (uint16_t)(record[1] >> 16U), (uint16_t)record[2]
    };
    if (record[0] != CALIBRATION_STORE_MAGIC ||
        (record[2] >> 16U) != CALIBRATION_STORE_VERSION ||
        record[3] != calibration_store_crc(record) || !calibration_store_offsets_are_valid(decoded)) {
        g_storeState = CALIBRATION_STORE_INVALID;
        return false;
    }
    memcpy(offset, decoded, sizeof(decoded));
    g_storeState = CALIBRATION_STORE_LOADED;
    return true;
}

bool service_calibration_store_save(const uint16_t offset[3])
{
    uint32_t oldRecord[CALIBRATION_STORE_WORDS];
    if (!calibration_store_offsets_are_valid(offset) ||
        !platform_flash_read((uint8_t *)oldRecord, sizeof(oldRecord))) {
        g_storeState = CALIBRATION_STORE_ERROR;
        return false;
    }

    uint32_t record[CALIBRATION_STORE_WORDS] = {
        CALIBRATION_STORE_MAGIC,
        (uint32_t)offset[0] | ((uint32_t)offset[1] << 16U),
        (uint32_t)offset[2] | (CALIBRATION_STORE_VERSION << 16U),
        0U,
    };
    record[3] = calibration_store_crc(record);
    if (memcmp(oldRecord, record, sizeof(record)) == 0) {
        g_storeState = CALIBRATION_STORE_SAVED;
        return true;
    }

    /* 仅替换本模块的同版本记录，遇到未知用途的页不执行擦除。 */
    if (!calibration_store_is_empty(oldRecord) &&
        (oldRecord[0] != CALIBRATION_STORE_MAGIC ||
         (oldRecord[2] >> 16U) != CALIBRATION_STORE_VERSION || !platform_flash_erase())) {
        g_storeState = CALIBRATION_STORE_ERROR;
        return false;
    }
    if (!platform_flash_write((const uint8_t *)record, sizeof(record)) ||
        !platform_flash_read((uint8_t *)oldRecord, sizeof(oldRecord)) ||
        memcmp(oldRecord, record, sizeof(record)) != 0) {
        g_storeState = CALIBRATION_STORE_ERROR;
        return false;
    }
    g_storeState = CALIBRATION_STORE_SAVED;
    return true;
}

calibration_store_state_t service_calibration_store_get_state(void)
{
    return g_storeState;
}
