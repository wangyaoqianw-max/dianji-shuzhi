/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file control_config.h
 * @brief 定义功率级禁能条件下的三环计算配置。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

/* ============================ 演练参数 ============================== */

#define CONTROL_DRY_RUN_BUS_V              24.0f
#define CONTROL_DRY_RUN_IQ_LIMIT_A         1.0f
#define CONTROL_DRY_RUN_SPEED_LIMIT_RAD_S  3.0f
/* 仅用于预驱禁能的串口协议验证，定点范围对应 0 至 1.0000。 */
#define CONTROL_DRY_RUN_GAIN_MAX_FIXED      10000
#define CONTROL_F06_KP_MAX_FIXED            725
#define CONTROL_F06_KI_MAX_FIXED            1382300
#define CONTROL_F06_IQ_LIMIT_MA             100
#define CONTROL_F06_PHASE_CURRENT_MAX_A    0.4f
#define CONTROL_F06_MAX_OUTPUT_SPEED_RAD_S 0.5f
#define CONTROL_F06_EXTENDED_PULSE_SPEED_RAD_S 1.5f
#define CONTROL_F06_PULSE_MS               250U
#define CONTROL_F06_SAMPLE_TIMEOUT_MS      3U
#define CONTROL_F06_ALIGN_STAGE_MS         2200U
#define CONTROL_F06_ALIGN_TIMEOUT_MS       (3U * CONTROL_F06_ALIGN_STAGE_MS)
#define CONTROL_F06_ALIGN_RAMP_MS          200U
#define CONTROL_F06_ALIGN_SWEEP_MS         500U
#define CONTROL_F06_ALIGN_TARGET_RAD       1.047197551f
#define CONTROL_F06_ALIGN_WINDOW_MS        250U
#define CONTROL_F06_ALIGN_WINDOWS          3U
#define CONTROL_F06_ALIGN_MIN_SAMPLES      100U
#define CONTROL_F06_ALIGN_SPAN_RAD         0.0008f
#define CONTROL_F06_ALIGN_DRIFT_RAD        0.0004f
#define CONTROL_F06_ALIGN_ERROR_RAD        0.12f
#define CONTROL_F06_SPIN_HOLD_MS           500U
#define CONTROL_F06_SPIN_ACCEL_MS          1000U
#define CONTROL_F06_SPIN_OUTPUT_RAD_S      0.20f
#define CONTROL_F06_SPIN_TRAVEL_RAD        12.566370614f
#define CONTROL_F06_SPIN_REVERSE_RAD       0.10f
#define CONTROL_F06_SPIN_TIMEOUT_MS        10000U

/* 24 V 台架保护初值，实测母线与动作边界确认后再用于带电调试。 */
#define CONTROL_VBUS_UNDERVOLTAGE_V        20.0f
#define CONTROL_VBUS_OVERVOLTAGE_V         30.0f
#define CONTROL_VBUS_POLL_PERIOD_MS        2U
#define CONTROL_VBUS_MAX_SAMPLE_AGE_MS     20U

/* D03 本板基线和断电采样的初始判据，均为 ADC 计数。 */
#define CONTROL_CURRENT_ZERO_A_RAW        2042U
#define CONTROL_CURRENT_ZERO_B_RAW        2043U
#define CONTROL_CURRENT_ZERO_C_RAW        2043U
#define CONTROL_CURRENT_ZERO_SAMPLES      1024U
#define CONTROL_CURRENT_ZERO_MAX_SPAN     80U
#define CONTROL_CURRENT_ZERO_MIN_RAW      1920U
#define CONTROL_CURRENT_ZERO_MAX_RAW      2176U
#define CONTROL_CALIBRATION_BUS_MAX_V     5.0f
#define CONTROL_CALIBRATION_TIMEOUT_MS    500U

/* 接入调参流程前，增益保持为零。 */
#define CONTROL_ID_KP                     0.0f
#define CONTROL_ID_KI                     0.0f
#define CONTROL_IQ_KP                     0.0f
#define CONTROL_IQ_KI                     0.0f
#define CONTROL_SPEED_KP                  0.0f
#define CONTROL_SPEED_KI                  0.0f
#define CONTROL_POSITION_KP               0.0f

#endif /* CONTROL_CONFIG_H */
