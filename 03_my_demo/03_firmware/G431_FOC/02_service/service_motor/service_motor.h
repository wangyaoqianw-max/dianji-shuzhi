/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_motor.h
 * @brief 声明无功率级控制演练接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef SERVICE_MOTOR_H
#define SERVICE_MOTOR_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 对外接口 ============================== */

#define SERVICE_MOTOR_STATUS_CHANNELS 6U
#define SERVICE_MOTOR_DIAGNOSTIC_CHANNELS 7U
#define SERVICE_MOTOR_GAIN_COUNT 7U

typedef enum {
    MOTOR_STEP_IDLE = 0,
    MOTOR_STEP_CURRENT_INVALID,
    MOTOR_STEP_ENCODER_INVALID,
    MOTOR_STEP_ENCODER_STALE,
    MOTOR_STEP_SPEED_UNAVAILABLE,
    MOTOR_STEP_CALCULATION_FAILED,
    MOTOR_STEP_DEADLINE_MISSED,
    MOTOR_STEP_OUTPUT_DISABLED,
    MOTOR_STEP_COMMITTED
} service_motor_step_state_t;

/**
 * @brief 提交计算模式和给定。
 * @param[in] mode 0 退出计算，1–3 分别为电流、速度和位置。
 * @param[in] targetMilli 给定乘 1000 后的整数，单位依次为 A、rad/s 和 rad。
 * @return 模式支持时返回 true。
 * @note 主循环调用时，调用方须屏蔽 ADC 中断，保证模式与给定同时更新。
 */
bool service_motor_set_command(uint8_t mode, int32_t targetMilli);

/* 顺序为 Id Kp/Ki、Iq Kp/Ki、速度 Kp/Ki、位置 Kp，单位为增益 × 10000。 */
int32_t service_motor_read_gain(uint8_t index);
/* 调用方须在临界区确认 PWM/采样已停且控制空闲。 */
bool service_motor_write_gain(uint8_t index, int32_t value);

/**
 * @brief 向 ADC 中断提供新一组编码器反馈。
 * @param[in] angleSine 本次电角度样本的正弦。
 * @param[in] angleCosine 与 angleSine 同一电角度样本的余弦。
 * @param[in] mechanicalRad 输出轴相对角，单位 rad。
 * @param[in] speedRadS 输出轴速度，单位 rad/s。
 * @param[in] valid 编码器读取有效标志。
 * @param[in] speedValid 测速窗口已经完整建立。
 * @param[in] sampleCycles SPI 采样的核心周期时间戳。
 * @note 调用方须在短临界区中提交完整反馈。
 */
void service_motor_set_angle(float angleSine, float angleCosine, float mechanicalRad, float speedRadS,
                             bool valid, bool speedValid, uint32_t sampleCycles);

/**
 * @brief 向计算演练提交母线反馈。
 * @param[in] voltageV 测得的电压，单位 V。
 * @param[in] usable 采样未过期且电压处于允许范围。
 * @note 调用方须在短临界区中更新。无母线时仅演练路径可使用模拟电压。
 */
void service_motor_set_bus(float voltageV, bool usable);

/**
 * @brief 应用一组经零电流标定通过的本板零偏。
 * @param[in] offset A、B、C 相 ADC 计数。
 * @note 调用方须已停止 MCU 侧 PWM。
 */
void service_motor_set_current_offsets(const uint16_t offset[3]);

/**
 * @brief 根据本拍注入 ADC 结果计算三环并尝试提交 PWM。
 * @param[in] raw A、B、C 相 ADC 计数，仅在当前回调内有效。传入空指针表示注入组不完整。
 * @return 本拍成功提交占空比时为 true。
 * @note 由 ADC 中断调用。
 */
bool service_motor_on_sample(const uint16_t raw[3]);
void service_motor_set_powered(bool powered);
void service_motor_set_fixed_pulse_limit(uint16_t currentMa, bool firstTurnRetest);
uint32_t service_motor_feedback_age_us(void);
float service_motor_last_step_feedback_age_us(void);
float service_motor_phase_peak(void);
void service_motor_vector_feedback(float *d, float *q);
typedef struct {
    float phaseA, phaseB, phaseC;
    float dutyA, dutyB, dutyC;
    float sine, cosine, busV, speedRadS, idTargetA, iqTargetA;
    uint32_t executionCycles, committedCount;
} service_motor_rotor_sample_t;

bool service_motor_read_rotor_sample(service_motor_rotor_sample_t *sample);
void service_motor_begin_rotor_pulse(void);
#ifdef F06_Q_STEP_BENCH
void service_motor_q_step_begin(void);
void service_motor_q_step_feedback(float *d, float *q, uint16_t *flags);
uint32_t service_motor_fault_reason(void);
#endif
#ifdef F06_FAST_TRACE_BENCH
void service_motor_fast_trace_begin(bool capture);
#endif
void service_motor_set_rotor_pulse_current(float idA, float iqA);
void service_motor_set_vector_current(float amps, float angleSine, float angleCosine,
                                      float diagnosticTarget);
void service_motor_set_vector_voltage(float volts, float angleSine, float angleCosine,
                                      float diagnosticTarget);
bool service_motor_f06_feedback_ready(void);

typedef enum {
    MOTOR_FAULT_NONE, MOTOR_FAULT_PHASE_CURRENT, MOTOR_FAULT_SPEED_LIMIT,
    MOTOR_FAULT_CURRENT_INVALID, MOTOR_FAULT_ENCODER_INVALID, MOTOR_FAULT_ENCODER_STALE,
    MOTOR_FAULT_SPEED_INVALID, MOTOR_FAULT_BUS_INVALID, MOTOR_FAULT_CALCULATION,
    MOTOR_FAULT_PWM_INVALID, MOTOR_FAULT_PWM_LATE, MOTOR_FAULT_PWM_DISABLED,
    MOTOR_FAULT_SAMPLE_TIMEOUT, MOTOR_FAULT_DRIVER, MOTOR_FAULT_BUS_UNDERVOLTAGE,
    MOTOR_FAULT_BUS_OVERVOLTAGE, MOTOR_FAULT_ALIGN_TIMEOUT, MOTOR_FAULT_ALIGN_REJECTED,
    MOTOR_FAULT_SPIN_TIMEOUT, MOTOR_FAULT_SPIN_REVERSED, MOTOR_FAULT_FIXED_PULSE_TIMEOUT
} service_motor_fault_t;

#define SERVICE_MOTOR_FAULT_CHANNELS 7U
/* Fault reason, Ia/Ib/Ic, output speed, control step, current sample source. */
void service_motor_latch_fault(service_motor_fault_t reason);
void service_motor_read_fault(float values[SERVICE_MOTOR_FAULT_CHANNELS]);

/**
 * @brief 读取模式、给定、三相占空比和提交标志。
 * @param[out] values 6 个浮点元素，按上述顺序写入。
 * @note 主循环调用时须屏蔽 ADC 中断，避免跨拍读取。
 */
void service_motor_read_status(float values[SERVICE_MOTOR_STATUS_CHANNELS]);

/**
 * @brief 读取本拍结果、最近/最大耗时、迟写数、反馈拒绝数、角度样本龄及完成数。
 * @param[out] values 7 个浮点元素。耗时为核心周期，样本龄为微秒，无有效样本时为 −1。
 * @note 主循环调用时须屏蔽 ADC 中断。
 */
void service_motor_read_diagnostics(float values[SERVICE_MOTOR_DIAGNOSTIC_CHANNELS]);

/**
 * @brief 用当前板卡零偏和标称增益换算电流。
 * @param[in] raw A、B、C 相 ADC 原始计数。
 * @param[out] amps A、B、C 相电流，单位 A。
 */
void service_motor_convert_current(const uint16_t raw[3], float amps[3]);

#endif
