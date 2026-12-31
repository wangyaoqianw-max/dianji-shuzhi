/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_motor.c
 * @brief 管理调参前的三环计算及电流反馈。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "service_motor.h"
#include "board_config.h"
#include "control_config.h"
#include "foc_control.h"
#include "platform_pwm.h"
#include "platform_time.h"

#include <stddef.h>
#include <math.h>

#define MOTOR_ENCODER_MAX_AGE_CYCLES ((BOARD_TIMER_CLOCK_HZ / 1000U) * 5U)
#define MOTOR_GAIN_SCALE 10000

/* ============================ 模块状态 ============================== */

static uint16_t g_zeroRaw[3] = {
    CONTROL_CURRENT_ZERO_A_RAW, CONTROL_CURRENT_ZERO_B_RAW, CONTROL_CURRENT_ZERO_C_RAW
};
static foc_control_t g_control;
static int32_t g_gainConfig[SERVICE_MOTOR_GAIN_COUNT] = {
    (int32_t)(CONTROL_ID_KP * MOTOR_GAIN_SCALE),
    (int32_t)(CONTROL_ID_KI * MOTOR_GAIN_SCALE),
    (int32_t)(CONTROL_IQ_KP * MOTOR_GAIN_SCALE),
    (int32_t)(CONTROL_IQ_KI * MOTOR_GAIN_SCALE),
    (int32_t)(CONTROL_SPEED_KP * MOTOR_GAIN_SCALE),
    (int32_t)(CONTROL_SPEED_KI * MOTOR_GAIN_SCALE),
    (int32_t)(CONTROL_POSITION_KP * MOTOR_GAIN_SCALE),
};
static foc_feedback_t g_feedback;
static uint8_t g_requestedMode;
static uint8_t g_activeMode;
static float g_target;
static foc_control_command_t g_command;
static bool g_angleValid;
static bool g_speedValid;
static bool g_powered;
static bool g_voltageOpenLoop;
static float g_vectorVoltageV;
static volatile float g_phasePeak;
static float g_phaseLimitA = CONTROL_F06_PHASE_CURRENT_MAX_A;
static float g_fixedCurrentLimitA = CONTROL_DRY_RUN_IQ_LIMIT_A;
static float g_outputSpeedLimitRadS = CONTROL_F06_MAX_OUTPUT_SPEED_RAD_S;
static bool g_busUsable;
static service_motor_fault_t g_stepFault;
static float g_fault[SERVICE_MOTOR_FAULT_CHANNELS];
#ifdef F06_Q_STEP_BENCH
static uint16_t g_qStepLimitFlags;
static bool g_qStepCapture;

void service_motor_q_step_begin(void)
{
    g_qStepCapture = true;
}

uint32_t service_motor_fault_reason(void)
{
    return (uint32_t)g_fault[0];
}

void service_motor_q_step_feedback(float *d, float *q, uint16_t *flags)
{
    *d = g_control.observedCurrent.d;
    *q = g_control.observedCurrent.q;
    *flags = g_qStepLimitFlags;
}
#endif
static bool g_currentSampleValid;
static bool g_previousCurrentValid;
static float g_currentSampleSpeed;

static uint32_t g_angleSampleCycles;
volatile uint32_t g_motorEncoderSampleSequence;
static foc_abc_t g_duty;
static bool g_resetOnRecovery;
static service_motor_step_state_t g_stepState;
static uint32_t g_lastCycles;
static uint32_t g_worstCycles;
static uint32_t g_lateCount;
static uint32_t g_feedbackRejectCount;
static uint32_t g_committedCount;
static float g_sampleAgeUs = -1.0f;

#ifdef F06_FAST_TRACE_BENCH
#define F06_FAST_TRACE_CAPACITY 1000U
typedef struct {
    int16_t idMa, iqMa;
    uint16_t raw[3];
    uint16_t flags, executionCycles, marginTicks;
} f06_fast_current_sample_t;
volatile f06_fast_current_sample_t g_f06FastTrace[F06_FAST_TRACE_CAPACITY];
volatile uint32_t g_f06FastCount, g_f06FastWorstCycles, g_f06FastMinMargin, g_f06FastCommitCount;
extern volatile uint32_t g_pwmWriteTimerCount;
static bool g_fastTraceActive, g_fastTraceCapture;

void service_motor_fast_trace_begin(bool capture)
{
    g_f06FastCount = 0U;
    g_f06FastWorstCycles = 0U;
    g_f06FastMinMargin = UINT32_MAX;
    g_f06FastCommitCount = 0U;
    g_fastTraceCapture = capture;
    g_fastTraceActive = true;
}
#endif

/* ============================ 控制拍处理 ============================ */

static void motor_finish_step(service_motor_step_state_t state, uint32_t startCycles)
{
    const uint32_t elapsed = platform_time_now_cycles() - startCycles;
    g_lastCycles = elapsed;
    if (elapsed > g_worstCycles) {
        g_worstCycles = elapsed;
    }
    g_stepState = state;
}

/* ============================ 对外接口 ============================== */

void service_motor_convert_current(const uint16_t raw[3], float amps[3])
{
    for (unsigned int i = 0U; i < 3U; ++i) {
        /* 实测低边采样三路相对“流入电机为正”均反号，统一取反。 */
        amps[i] = ((int32_t)g_zeroRaw[i] - (int32_t)raw[i]) * BOARD_CURRENT_NOMINAL_A_PER_COUNT;
    }
}

void service_motor_set_current_offsets(const uint16_t offset[3])
{
    for (unsigned int i = 0U; i < 3U; ++i) {
        g_zeroRaw[i] = offset[i];
    }
}

bool service_motor_set_command(uint8_t mode, int32_t targetMilli)
{
    if (mode > FOC_CONTROL_POSITION) {
        return false;
    }
    if (mode == 0U) {
        g_activeMode = 0U;
        g_control = (foc_control_t){0};
        g_resetOnRecovery = false;
        g_stepState = MOTOR_STEP_IDLE;
        g_duty = (foc_abc_t){0};
        g_sampleAgeUs = -1.0f;
    }
    g_voltageOpenLoop = false;
    g_target = (float)targetMilli * 0.001f;
    static const unsigned int loopMasks[] = {
        0U,
        FOC_LOOP_CURRENT,
        FOC_LOOP_CURRENT | FOC_LOOP_SPEED,
        FOC_LOOP_CURRENT | FOC_LOOP_SPEED | FOC_LOOP_POSITION,
    };
    g_command = (foc_control_command_t){
        .enabledLoops = loopMasks[mode],
        .iqA = mode == FOC_CONTROL_CURRENT ? g_target : 0.0f,
        .speedRadS = mode == FOC_CONTROL_SPEED ? g_target : 0.0f,
        .positionRad = mode == FOC_CONTROL_POSITION ? g_target : 0.0f,
    };
    g_requestedMode = mode;
    return true;
}

int32_t service_motor_read_gain(uint8_t index)
{
    return g_gainConfig[index];
}

bool service_motor_write_gain(uint8_t index, int32_t value)
{
    const int32_t max = index < 4U ?
        ((index & 1U) ? CONTROL_F06_KI_MAX_FIXED : CONTROL_F06_KP_MAX_FIXED) :
        CONTROL_DRY_RUN_GAIN_MAX_FIXED;
    if (value < 0 || value > max) {
        return false;
    }
    g_gainConfig[index] = value;
    return true;
}

void service_motor_set_angle(float angleSine, float angleCosine, float mechanicalRad, float speedRadS,
                             bool valid, bool speedValid, uint32_t sampleCycles)
{
    g_feedback.angleSine = angleSine;
    g_feedback.angleCosine = angleCosine;
    g_feedback.positionRad = mechanicalRad;
    g_feedback.speedRadS = speedRadS;
    g_angleValid = valid;
    g_speedValid = speedValid;
    g_angleSampleCycles = sampleCycles;
    ++g_motorEncoderSampleSequence;
}

void service_motor_set_bus(float voltageV, bool usable)
{
    g_busUsable = usable;
    g_feedback.busV = usable ? voltageV : CONTROL_DRY_RUN_BUS_V;
}

void service_motor_set_powered(bool powered)
{
#ifdef F06_Q_STEP_BENCH
    g_qStepCapture = false;
#endif
#ifdef F06_FAST_TRACE_BENCH
    if (!powered) g_fastTraceActive = false;
#endif
    if (powered) {
        g_phasePeak = 0.0f;
        for (unsigned int i = 0U; i < SERVICE_MOTOR_FAULT_CHANNELS; ++i) {
            g_fault[i] = 0.0f;
        }
        g_currentSampleValid = false;
        g_previousCurrentValid = false;
        g_stepFault = MOTOR_FAULT_NONE;
    }
    g_powered = powered;
    if (!powered) {
        g_phaseLimitA = CONTROL_F06_PHASE_CURRENT_MAX_A;
        g_fixedCurrentLimitA = CONTROL_DRY_RUN_IQ_LIMIT_A;
        g_outputSpeedLimitRadS = CONTROL_F06_MAX_OUTPUT_SPEED_RAD_S;
    }
}

void service_motor_set_fixed_pulse_limit(uint16_t currentMa, bool firstTurnRetest)
{
    (void)firstTurnRetest;
    if (currentMa >= 500U) {
        g_phaseLimitA = currentMa * 0.001f + 0.4f;
        g_fixedCurrentLimitA = fmaxf(CONTROL_DRY_RUN_IQ_LIMIT_A, currentMa * 0.001f);
        g_outputSpeedLimitRadS = CONTROL_F06_EXTENDED_PULSE_SPEED_RAD_S;
    }
}

uint32_t service_motor_feedback_age_us(void)
{
    return (platform_time_now_cycles() - g_angleSampleCycles) / (BOARD_TIMER_CLOCK_HZ / 1000000U);
}

float service_motor_last_step_feedback_age_us(void)
{
    return g_sampleAgeUs;
}

float service_motor_phase_peak(void)
{
    return g_phasePeak;
}

void service_motor_vector_feedback(float *d, float *q)
{
    const foc_dq_t measured = foc_park_sincos(foc_clarke(g_feedback.currentA),
                                              g_feedback.angleSine, g_feedback.angleCosine);
    *d = measured.d;
    *q = measured.q;
}

void service_motor_latch_fault(service_motor_fault_t reason)
{
    if (g_fault[0] != 0.0f) {
        return;
    }
    g_fault[0] = (float)(reason != MOTOR_FAULT_NONE ? reason : g_stepFault);
    g_fault[1] = g_previousCurrentValid ? g_feedback.currentA.a : 0.0f;
    g_fault[2] = g_previousCurrentValid ? g_feedback.currentA.b : 0.0f;
    g_fault[3] = g_previousCurrentValid ? g_feedback.currentA.c : 0.0f;
    g_fault[4] = g_previousCurrentValid ? g_currentSampleSpeed : g_feedback.speedRadS;
    g_fault[5] = (float)g_stepState;
    g_fault[6] = !g_previousCurrentValid ? 0.0f :
        (reason == MOTOR_FAULT_NONE && g_currentSampleValid ? 1.0f : 2.0f);
}

void service_motor_read_fault(float values[SERVICE_MOTOR_FAULT_CHANNELS])
{
    for (unsigned int i = 0U; i < SERVICE_MOTOR_FAULT_CHANNELS; ++i) {
        values[i] = g_fault[i];
    }
}

bool service_motor_read_rotor_sample(service_motor_rotor_sample_t *sample)
{
    if (g_stepState != MOTOR_STEP_COMMITTED) return false;
    *sample = (service_motor_rotor_sample_t){
        g_feedback.currentA.a, g_feedback.currentA.b, g_feedback.currentA.c,
        g_duty.a, g_duty.b, g_duty.c, g_feedback.angleSine, g_feedback.angleCosine,
        g_feedback.busV, g_feedback.speedRadS, g_command.idA, g_command.iqA, g_lastCycles, g_committedCount
    };
    return true;
}

void service_motor_begin_rotor_pulse(void)
{
    g_phaseLimitA = 0.9f;
}

void service_motor_set_rotor_pulse_current(float idA, float iqA)
{
    g_command.idA = idA;
    g_command.iqA = iqA;
}

void service_motor_set_vector_current(float amps, float angleSine, float angleCosine,
                                      float diagnosticTarget)
{
    g_target = diagnosticTarget;
    g_command.idA = amps;
    g_feedback.angleSine = angleSine;
    g_feedback.angleCosine = angleCosine;
}

void service_motor_set_vector_voltage(float volts, float angleSine, float angleCosine,
                                      float diagnosticTarget)
{
    g_target = diagnosticTarget;
    g_feedback.angleSine = angleSine;
    g_feedback.angleCosine = angleCosine;
    g_vectorVoltageV = volts;
    g_voltageOpenLoop = true;
}

bool service_motor_f06_feedback_ready(void)
{
    return g_angleValid && g_speedValid &&
           platform_time_now_cycles() - g_angleSampleCycles <= MOTOR_ENCODER_MAX_AGE_CYCLES &&
           fabsf(g_feedback.speedRadS) <= CONTROL_F06_MAX_OUTPUT_SPEED_RAD_S;
}

bool service_motor_on_sample(const uint16_t raw[3])
{
    const uint32_t startCycles = platform_time_now_cycles();
    g_stepFault = MOTOR_FAULT_NONE;
    g_currentSampleValid = raw != NULL;
    if (g_powered && g_currentSampleValid) {
        float amps[3];
        service_motor_convert_current(raw, amps);
        g_feedback.currentA = (foc_abc_t){amps[0], amps[1], amps[2]};
        for (unsigned int phase = 0; phase < 3; ++phase) {
            const float magnitude = fabsf(amps[phase]);
            if (magnitude > g_phasePeak) {
                g_phasePeak = magnitude;
            }
        }
        g_currentSampleSpeed = g_feedback.speedRadS;
        g_previousCurrentValid = true;
    }
    const uint32_t age = startCycles - g_angleSampleCycles;
    g_sampleAgeUs = g_angleValid ? (float)age * (1000000.0f / BOARD_TIMER_CLOCK_HZ) : -1.0f;
    if (g_requestedMode == 0U) {
        motor_finish_step(MOTOR_STEP_IDLE, startCycles);
        return false;
    }
    if (g_powered ? !g_busUsable : !platform_pwm_is_test_running()) {
        g_stepFault = g_powered ? MOTOR_FAULT_BUS_INVALID : MOTOR_FAULT_PWM_DISABLED;
        g_resetOnRecovery = true;
        motor_finish_step(MOTOR_STEP_OUTPUT_DISABLED, startCycles);
        return false;
    }

    service_motor_step_state_t feedbackState = MOTOR_STEP_COMMITTED;
    if (raw == NULL) {
        g_stepFault = MOTOR_FAULT_CURRENT_INVALID;
        feedbackState = MOTOR_STEP_CURRENT_INVALID;
    } else if (!g_angleValid) {
        g_stepFault = MOTOR_FAULT_ENCODER_INVALID;
        feedbackState = MOTOR_STEP_ENCODER_INVALID;
    } else if (age > MOTOR_ENCODER_MAX_AGE_CYCLES) {
        g_stepFault = MOTOR_FAULT_ENCODER_STALE;
        feedbackState = MOTOR_STEP_ENCODER_STALE;
    } else if (g_requestedMode != FOC_CONTROL_CURRENT && !g_speedValid) {
        g_stepFault = MOTOR_FAULT_SPEED_INVALID;
        feedbackState = MOTOR_STEP_SPEED_UNAVAILABLE;
    }
    if (feedbackState != MOTOR_STEP_COMMITTED) {
        ++g_feedbackRejectCount;
        g_resetOnRecovery = true;
        motor_finish_step(feedbackState, startCycles);
        return false;
    }

    if (g_requestedMode != g_activeMode || g_resetOnRecovery) {
        g_activeMode = g_requestedMode;
        /* 重新进入有效闭环时从零积分和零级联给定开始。 */
        const float scale = 1.0f / MOTOR_GAIN_SCALE;
        g_control = (foc_control_t){
            .id = {g_gainConfig[0] * scale, g_gainConfig[1] * scale, 0.0f},
            .iq = {g_gainConfig[2] * scale, g_gainConfig[3] * scale, 0.0f},
            .speed = {g_gainConfig[4] * scale, g_gainConfig[5] * scale, 0.0f},
            .positionKp = g_gainConfig[6] * scale,
            .iqLimitA = g_fixedCurrentLimitA,
            .speedLimitRadS = CONTROL_DRY_RUN_SPEED_LIMIT_RAD_S,
        };
        g_resetOnRecovery = false;
    }

    if (!g_powered) {
        float amps[3];
        service_motor_convert_current(raw, amps);
        g_feedback.currentA = (foc_abc_t){amps[0], amps[1], amps[2]};
    } else if (!g_speedValid) {
        g_stepFault = MOTOR_FAULT_SPEED_INVALID;
    } else if (fabsf(g_feedback.speedRadS) > g_outputSpeedLimitRadS) {
        g_stepFault = MOTOR_FAULT_SPEED_LIMIT;
    } else if (g_phasePeak >= g_phaseLimitA) {
        g_stepFault = MOTOR_FAULT_PHASE_CURRENT;
    }
    if (g_stepFault != MOTOR_FAULT_NONE) {
        motor_finish_step(MOTOR_STEP_OUTPUT_DISABLED, startCycles);
        return false;
    }
    foc_svpwm_result_t pwm;
#ifdef F06_Q_STEP_BENCH
    g_control.observeCurrent = g_qStepCapture;
#endif
#ifdef F06_FAST_TRACE_BENCH
    g_control.observeCurrent = g_fastTraceActive && g_fastTraceCapture && g_command.idA >= 0.5f &&
                               g_f06FastCount < F06_FAST_TRACE_CAPACITY;
#endif
    const bool calculated = g_voltageOpenLoop
        ? foc_svpwm((foc_alphabeta_t){g_vectorVoltageV * g_feedback.angleCosine,
                                     g_vectorVoltageV * g_feedback.angleSine},
                    g_feedback.busV, &pwm)
        : foc_control_step(&g_control, &g_command, &g_feedback, &pwm);
    if (!calculated) {
        g_stepFault = MOTOR_FAULT_CALCULATION;
        g_resetOnRecovery = true;
        motor_finish_step(MOTOR_STEP_CALCULATION_FAILED, startCycles);
        return false;
    }
    const platform_pwm_commit_result_t result =
        platform_pwm_stage_duty(pwm.duty.a, pwm.duty.b, pwm.duty.c);
    if (result == PLATFORM_PWM_COMMIT_OK) {
        g_duty = pwm.duty;
        ++g_committedCount;
#ifdef F06_Q_STEP_BENCH
        if (g_qStepCapture) {
            g_qStepLimitFlags = (uint16_t)(g_control.currentLimitFlags |
                                          (pwm.voltage_scale < 1.0f ? 32U : 0U));
        }
#endif
        motor_finish_step(MOTOR_STEP_COMMITTED, startCycles);
#ifdef F06_FAST_TRACE_BENCH
        if (g_fastTraceActive) {
            const uint32_t phase = g_pwmWriteTimerCount;
            const uint32_t limit = BOARD_PWM_PERIOD_TICKS - 100U;
            const uint32_t margin = phase >= BOARD_SAMPLE_TRIGGER_TICKS && phase < limit ? limit - phase : 0U;
            if (margin < g_f06FastMinMargin) g_f06FastMinMargin = margin;
            ++g_f06FastCommitCount;
            if (g_control.observeCurrent) {
                volatile f06_fast_current_sample_t *row = &g_f06FastTrace[g_f06FastCount];
                row->idMa = (int16_t)(g_control.observedCurrent.d * 1000.0f);
                row->iqMa = (int16_t)(g_control.observedCurrent.q * 1000.0f);
                row->raw[0] = raw[0];
                row->raw[1] = raw[1];
                row->raw[2] = raw[2];
                row->flags = (uint16_t)(g_control.currentLimitFlags | (pwm.voltage_scale < 1.0f ? 32U : 0U));
                row->marginTicks = (uint16_t)margin;
                row->executionCycles = (uint16_t)(platform_time_now_cycles() - startCycles);
                ++g_f06FastCount;
            }
            const uint32_t cycles = platform_time_now_cycles() - startCycles;
            if (cycles > g_f06FastWorstCycles) g_f06FastWorstCycles = cycles;
        }
#endif
    } else {
        g_resetOnRecovery = true;
        if (result == PLATFORM_PWM_COMMIT_LATE) {
            g_stepFault = MOTOR_FAULT_PWM_LATE;
            ++g_lateCount;
            motor_finish_step(MOTOR_STEP_DEADLINE_MISSED, startCycles);
        } else {
            g_stepFault = result == PLATFORM_PWM_COMMIT_DISABLED ?
                          MOTOR_FAULT_PWM_DISABLED : MOTOR_FAULT_PWM_INVALID;
            motor_finish_step(result == PLATFORM_PWM_COMMIT_DISABLED ?
                              MOTOR_STEP_OUTPUT_DISABLED : MOTOR_STEP_CALCULATION_FAILED,
                              startCycles);
        }
    }
    return result == PLATFORM_PWM_COMMIT_OK;
}

void service_motor_read_status(float values[SERVICE_MOTOR_STATUS_CHANNELS])
{
    values[0] = (float)g_activeMode;
    values[1] = g_target;
    values[2] = g_duty.a;
    values[3] = g_duty.b;
    values[4] = g_duty.c;
    values[5] = g_stepState == MOTOR_STEP_COMMITTED ? 1.0f : 0.0f;
}

void service_motor_read_diagnostics(float values[SERVICE_MOTOR_DIAGNOSTIC_CHANNELS])
{
    values[0] = (float)g_stepState;
    values[1] = (float)g_lastCycles;
    values[2] = (float)g_worstCycles;
    values[3] = (float)g_lateCount;
    values[4] = (float)g_feedbackRejectCount;
    values[5] = g_sampleAgeUs;
    values[6] = (float)g_committedCount;
}
