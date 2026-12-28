/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_calibration.h
 * @brief 声明三相零偏和编码器参考坐标标定接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef SERVICE_CALIBRATION_H
#define SERVICE_CALIBRATION_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 数据类型 ============================== */

typedef enum {
    CALIBRATION_CURRENT_IDLE = 0,
    CALIBRATION_CURRENT_COLLECTING,
    CALIBRATION_CURRENT_DONE,
    CALIBRATION_CURRENT_REJECTED,
    CALIBRATION_CURRENT_ABORTED
} calibration_current_state_t;

typedef struct {
    calibration_current_state_t state;
    uint16_t sampleCount;
    uint16_t offset[3]; /**< 最近一次通过的 A/B/C 相 ADC 零偏。 */
    int8_t direction;
    float mechanicalZeroRad;   /**< 设置零位时的电机轴连续机械角。 */
    float electricalOffsetRad; /**< 从方向修正后的电角度中减去的偏移。 */
    bool mechanicalZeroValid;
    bool electricalReferenceValid;
} calibration_snapshot_t;

/* ============================ 对外接口 ============================== */

/** @brief 清空零电流采样统计，调用前由应用确认低母线和预驱禁能。 */
void service_calibration_start_current(void);

/**
 * @brief 在 ADC 中断中处理一组三相注入样本。
 * @param[in] raw A、B、C 相原始计数，回调结束后调用方可释放。
 */
void service_calibration_on_current_sample(const uint16_t raw[3]);

/** @brief 取消正在进行的采样，保留最近一次通过的零偏。 */
void service_calibration_abort_current(void);

/** @brief 返回标定快照。主循环读取时须屏蔽 ADC 中断。 */
calibration_snapshot_t service_calibration_get_snapshot(void);

/**
 * @brief 导入经确认的本板三相电流零偏。
 * @param[in] offset A、B、C 相 ADC 计数。
 * @note 由主循环在 PWM 停止时调用，导入值不改变本轮采样统计。
 */
bool service_calibration_set_current_offsets(const uint16_t offset[3]);

/** @brief 设置编码器方向。方向变化后清除已有坐标零位。 */
bool service_calibration_set_direction(int8_t direction);

/** @brief 将当前电机轴连续机械角设为关节零位，单位 rad。 */
void service_calibration_set_mechanical_zero(float mechanicalRad);

/**
 * @brief 用当前未修正电角度和外部提供的参考角度建立电气零偏。
 * @param[in] rawElectricalRad 编码器换算出的未修正电角度，单位 rad。
 * @param[in] knownElectricalRad 已给定的参考角度，单位 rad。
 * @note 此接口只计算坐标偏移，无法替代实物磁极对齐。
 */
void service_calibration_set_electrical_reference(float rawElectricalRad, float knownElectricalRad);
void service_calibration_invalidate_electrical_reference(void);

/** @brief 应用当前方向和电气零偏，返回 [0, 2π) 电角度。 */
float service_calibration_apply_electrical(float rawElectricalRad);

/** @brief 应用当前方向和机械零位，返回电机轴相对角。 */
float service_calibration_apply_mechanical(float mechanicalRad);

#endif /* SERVICE_CALIBRATION_H */
