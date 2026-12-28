/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_calibration_store.h
 * @brief 声明本板三相零偏的保存、加载与状态接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef SERVICE_CALIBRATION_STORE_H
#define SERVICE_CALIBRATION_STORE_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 数据类型 ============================== */

typedef enum {
    CALIBRATION_STORE_EMPTY = 0,
    CALIBRATION_STORE_LOADED,
    CALIBRATION_STORE_SAVED,
    CALIBRATION_STORE_INVALID,
    CALIBRATION_STORE_ERROR
} calibration_store_state_t;

/* ============================ 对外接口 ============================== */

/**
 * @brief 加载有效的三相零偏记录。
 * @param[out] offset A、B、C 相 ADC 计数，失败时保持调用者原值。
 * @return 版本、CRC 和零偏范围均有效时返回 true。
 */
bool service_calibration_store_load(uint16_t offset[3]);

/**
 * @brief 保存三相零偏并重新读取核对。
 * @param[in] offset A、B、C 相 ADC 计数。
 * @return 已存在同值记录或保存并回读成功时返回 true。
 * @note 主循环调用，要求 PWM 停止、预驱禁能。
 */
bool service_calibration_store_save(const uint16_t offset[3]);

/** @brief 返回上一次加载或保存处理结果。 */
calibration_store_state_t service_calibration_store_get_state(void);

#endif /* SERVICE_CALIBRATION_STORE_H */
