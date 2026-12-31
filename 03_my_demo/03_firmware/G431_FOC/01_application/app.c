/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file app.c
 * @brief 编排遥测、CAN FD 指令及预驱故障关断。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "app.h"

#include <math.h>
#include <string.h>

#include "main.h"
#include "board_config.h"
#include "control_config.h"
#include "d02_pwm_capture.h"
#include "f06_alignment.h"
#include "f06_spin.h"
#include "f06_start_still.h"
#if defined(F06_Q_STEP_BENCH) && defined(F06_FAST_TRACE_BENCH)
#error Q step and D step fast traces require separate targets
#endif
#include "motor_config.h"
#include "platform_fdcan.h"
#include "platform_adc.h"
#include "platform_encoder.h"
#include "platform_pwm.h"
#include "platform_time.h"
#include "platform_uart.h"
#include "service_bus_voltage.h"
#include "service_calibration.h"
#include "service_calibration_store.h"
#include "service_command.h"
#include "service_encoder.h"
#include "service_motor.h"
#include "f06_fixed_pulse.h"
#include "f06_cal.h"
#include "service_telemetry.h"
#include "cal00p_diag.h"

/* ============================ 内部状态 ============================== */

#define APP_CAN_REPLY_ID 0x322U
#define APP_CAN_TEST_LENGTH 12U
#define APP_UART_TEST_STOP 0x30U
#define APP_UART_F06_PULSE 0x17U
#define APP_UART_F06_ROTOR_PULSE 0x19U
#define APP_UART_F06_RAM_ZERO 0x27U
#define APP_F06_ROTOR_TRAVEL_COUNTS 195
#define APP_F06_ROTOR_TRACE_MS 250U
#define APP_UART_F06_ALIGN 0x18U
#define APP_UART_F06_SPIN 0x1AU
#define APP_UART_F06_VOLTAGE_SPIN 0x1BU
#define APP_UART_F06_FIXED_PULSE 0x1CU
#define APP_UART_F06_CAL 0x1DU
#define APP_UART_F06_DIAG 0x1EU
#define APP_UART_SLEEP_PROBE 0x1FU
#define APP_UART_CAL00P_DIAG 0x20U
#define APP_F06_VOLTAGE_SPIN_MAX_MV 500
#define APP_UART_GAIN_READ_FIRST 0x40U
#define APP_UART_GAIN_WRITE_FIRST 0x50U
static const char APP_PWM_START_COMMAND[] = "C04START";
static const char APP_PWM_STOP_COMMAND[] = "C04_STOP";
static bool g_pwmStopLatched;
static volatile bool g_driverFaultLatched;
static volatile bool g_controlTest;
static float g_commandSequence = -1.0f;
static float g_commandResult;
static int32_t g_commandReadback;
static uint8_t g_busFault;
static volatile bool g_calibrationRunning;
static uint32_t g_calibrationStartMs;
static bool g_importedCurrentOffsets;
static volatile bool g_f06Running;
static volatile bool g_f06RotorPulse;
#define APP_F06_D_STEP_SELECTOR 1
static bool app_f06_is_d_step(int32_t selector)
{
#ifdef F06_FAST_TRACE_BENCH
    if (selector == 5 || selector == 6) return true;
#endif
    return selector == APP_F06_D_STEP_SELECTOR;
}
static int32_t g_f06RotorIqMa;
static bool g_f06RotorTrace;
static uint16_t g_f06RotorLastRaw;
typedef struct {
    uint16_t ms, raw;
    int16_t speedMradS, iqTargetMa, idMa, iqMa, udMv, uqMv;
    uint16_t busMv, cycles;
    uint32_t committedCount;
} f06_rotor_trace_sample_t;
typedef struct {
    uint16_t ms, raw[3];
    int16_t currentMa[3], idMa, iqMa;
    uint16_t duty[3], flags;
} f06_noise_sample_t;
#define APP_F06_ENCODER_TRACE_SAMPLES 500U
#define APP_F06_ENCODER_TRACE_REQUEST 9200
#define APP_F06_START_STILL_QUERY 9201
typedef struct {
    uint32_t cycles;
    float speedRadS;
    uint16_t raw;
    uint8_t flags;
    uint8_t status;
} f06_encoder_trace_sample_t;
volatile union {
    f06_rotor_trace_sample_t rotor[APP_F06_ROTOR_TRACE_MS];
    f06_noise_sample_t noise[200];
    f06_encoder_trace_sample_t encoder[APP_F06_ENCODER_TRACE_SAMPLES];
} g_f06RotorTraceSamples;
static bool g_f06EncoderTraceActive;
volatile uint32_t g_f06EncoderTraceCount;
static uint32_t g_f06EncoderTraceStartMs;
static f06_start_still_t g_f06StartStill;
static uint8_t g_f06NoiseMode;
static uint32_t g_f06NoiseAdcCount;
volatile uint32_t g_f06RotorTraceCount;
static volatile uint32_t g_f06StartMs;
static volatile uint32_t g_f06TimeoutMs;
static volatile uint32_t g_f06SampleMs;
#ifndef F06_START_HOST_TEST
extern volatile uint32_t g_pwmWriteTimerCount;
volatile uint32_t g_t05Samples, g_t05MinPwmMarginTicks, g_t05DurationMs;
volatile float g_t05MaxFeedbackAgeUs;
static bool g_t05Active;
static uint32_t g_t05StartCycles;
#endif
static volatile uint32_t g_f06BusPollMs;
static volatile uint8_t g_f06StopReason;
static volatile bool g_f06Align;
static volatile bool g_f06Spin;
static volatile bool g_f06Fixed;
static volatile bool g_calActive;
static volatile bool g_calVerified;
static uint32_t g_rejectTick;
static int32_t g_rejectSpeed;
static f06_cal_t g_cal;
static uint32_t g_rejectMask, g_rejectAgeUs, g_rejectCooldown, g_rejectSequence;
static volatile bool g_f06FixedHasStopped;
static volatile uint32_t g_f06FixedStoppedMs;
static uint16_t g_f06FixedOrigin;
static f06_scan_guard_t g_scanGuard;
static uint16_t g_f06TurnLastRaw;
static uint8_t g_f06TurnStarted;
static int32_t g_f06TurnPosition;
static bool g_f06TurnBlocked;
static platform_encoder_read_diag_t g_encoderFirstFault;
static f06_fixed_pulse_t g_fixedPulse;
static float g_fixedAngle;
static uint32_t g_sweepSamples[600];
static uint32_t g_sweepCount;
static uint32_t g_sweepNextMs;
static float g_fixedSine;
static float g_fixedCosine;
static float g_vectorCurrentA;
static float g_spinVoltageV;
static bool g_f06VoltageSpin;
static f06_alignment_t g_alignment;
static f06_spin_t g_spin;

#ifdef F06_Q_STEP_BENCH
#define APP_UART_F06_Q_STEP 0x28U
#define Q_STEP_ZERO_BEFORE (BOARD_TIMER_CLOCK_HZ / 200U)
#define Q_STEP_HOLD (6U * (BOARD_TIMER_CLOCK_HZ / 1000U))
#define Q_STEP_ZERO_AFTER (BOARD_TIMER_CLOCK_HZ / 500U)
#define Q_STEP_GAP_LIMIT (BOARD_SAMPLE_PERIOD_TICKS * 3U / 2U)
#define Q_STEP_ARM_LIMIT (Q_STEP_ZERO_BEFORE + Q_STEP_GAP_LIMIT)
#define Q_STEP_TRACE_CAPACITY 160U
#define Q_STEP_POST_CAPACITY 128U
#define Q_STEP_POST_MS 120U
#define Q_STEP_POST_CYCLES (Q_STEP_POST_MS * (BOARD_TIMER_CLOCK_HZ / 1000U))

enum {
    Q_STEP_STOP_COMPLETE = 20U,
    Q_STEP_STOP_DEADLINE,
    Q_STEP_STOP_BAD_REQUEST,
    Q_STEP_STOP_ABORT,
    Q_STEP_STOP_FAULT
};

typedef struct {
    uint32_t cycles, feedbackAgeCycles, executionCycles;
    float electricalRad, speedRadS, idA, iqA;
    int16_t idRefMa, iqRefMa;
    uint16_t raw[3], encoder, pwmMarginTicks, flags;
} f06_q_step_row_t;

typedef struct {
    uint32_t cycles;
    float speedRadS;
    uint16_t encoder, flags;
} f06_q_step_encoder_t;

/* SWD readback after stop. Count is published only after the corresponding row. */
volatile f06_q_step_row_t g_f06QTrace[Q_STEP_TRACE_CAPACITY];
volatile f06_q_step_encoder_t g_f06QPost[Q_STEP_POST_CAPACITY];
volatile uint32_t g_f06QTraceCount, g_f06QPostCount;
volatile uint32_t g_f06QArmCycles, g_f06QRiseCycles, g_f06QFallCycles;
volatile uint32_t g_f06QStopRequestCycles, g_f06QStoppedCycles, g_f06QOrigin;
volatile uint32_t g_f06QStopReason, g_f06QFault, g_f06QStopFlags, g_f06QEdgeFlags;
static volatile bool g_qStepActive, g_qStepPostActive;
static volatile uint32_t g_qStepPostStartMs;
static int16_t g_qStepIqMa;
static volatile uint32_t g_qStepLastCycles;
static uint32_t g_qStepEncoderCycles;
static uint16_t g_qStepEncoder;
static float g_qStepAngle, g_qStepSpeed;

static bool app_q_step_deadline_missed(uint32_t now)
{
    return (g_f06QEdgeFlags & 1U)
        ? now - g_f06QRiseCycles > Q_STEP_HOLD + Q_STEP_ZERO_AFTER + 2U * Q_STEP_GAP_LIMIT
        : now - g_f06QArmCycles > Q_STEP_ARM_LIMIT;
}
#endif

/* 0..3 最近一次正常单脉冲停机，4 首次驱动事件。发布后只读。 */
static volatile pwm_stop_sample_t g_stopTrace[5];
static volatile uint32_t g_stopGeneration;
static volatile uint32_t g_sleepFaultEvents;

static void app_stop_pwm(bool latch)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool driverWasEnabled = platform_pwm_is_driver_enabled();
    const bool trace = !latch && g_f06Fixed && g_f06StopReason == 14U && !g_driverFaultLatched;
#ifdef F06_Q_STEP_BENCH
    const bool qStopping = g_qStepActive;
    if (qStopping) g_f06QStopRequestCycles = platform_time_now_cycles();
#endif
    if (trace) {
        platform_pwm_stop_traced(g_stopTrace);
    } else {
        platform_pwm_stop();
    }
#ifdef F06_Q_STEP_BENCH
    if (qStopping) {
        const pwm_stop_sample_t stopped = platform_pwm_sample();
        g_f06QStoppedCycles = stopped.cycles;
        g_qStepPostStartMs = stopped.ms;
        g_qStepPostActive = true;
        g_f06QStopFlags = stopped.flags;
        g_f06QStopReason = g_f06StopReason ? g_f06StopReason : Q_STEP_STOP_ABORT;
        if (g_f06QStopReason == Q_STEP_STOP_ABORT) g_f06StopReason = Q_STEP_STOP_ABORT;
        g_qStepActive = false;
    }
#endif
    if (driverWasEnabled && !platform_pwm_is_driver_enabled()) {
        cal00p_diag_record_event(CAL00P_EVENT_NSLEEP_AUTO_LOW, 0U, HAL_GetTick(),
                                 DWT->CYCCNT, GPIOB->IDR, TIM1->BDTR,
                                 g_driverFaultLatched, g_pwmStopLatched, g_busFault);
    }
    if (g_f06Fixed || g_calActive || g_f06RotorPulse) {
        if (g_f06Fixed && g_fixedPulse.sweepSequence &&
            g_fixedPulse.holdMs == F06_FIXED_TURN_SELECTOR && g_f06StopReason != 14U) {
            g_f06TurnBlocked = true;
        }
        g_calActive = false;
        g_f06FixedStoppedMs = HAL_GetTick();
        g_f06FixedHasStopped = true;
        g_f06Fixed = false;
    }
#ifndef F06_START_HOST_TEST
    if (g_t05Active) {
        g_t05DurationMs = HAL_GetTick() - g_f06StartMs;
        g_t05Active = false;
    }
#endif
    g_f06Running = false;
    g_f06RotorPulse = false;
    g_f06RotorTrace = false;
    g_f06NoiseMode = 0U;
    g_f06Align = false;
    g_f06Spin = false;
    g_f06VoltageSpin = false;
    service_motor_set_powered(false);
    service_calibration_abort_current();
    g_calibrationRunning = false;
    service_motor_set_command(0U, 0);
    g_controlTest = false;
    if (latch) {
        g_pwmStopLatched = true;
    }
    if (trace) {
        g_stopTrace[3] = platform_pwm_sample();
        ++g_stopGeneration;
    }
    __set_PRIMASK(primask);
}

static void app_stop_f06_fault(service_motor_fault_t reason)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_f06Running) {
        service_motor_latch_fault(reason);
#ifdef F06_Q_STEP_BENCH
        if (g_qStepActive) {
            if (!g_f06StopReason) g_f06StopReason = Q_STEP_STOP_FAULT;
            g_f06QFault = service_motor_fault_reason();
        }
#endif
    }
    app_stop_pwm(true);
    __set_PRIMASK(primask);
}

static void app_start_test_pwm(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!g_pwmStopLatched && !g_driverFaultLatched && !g_calibrationRunning && !g_f06Running) {
        platform_pwm_start_test();
    }
    __set_PRIMASK(primask);
}

static bool app_calibration_bus_is_low(service_bus_voltage_sample_t bus)
{
    return bus.state == SERVICE_BUS_VOLTAGE_UNDERVOLTAGE &&
           bus.voltageV <= CONTROL_CALIBRATION_BUS_MAX_V &&
           !platform_pwm_is_driver_enabled();
}

static int32_t app_execute_calibration(service_command_t command)
{
    if (platform_pwm_is_test_running() || platform_pwm_is_driver_enabled() || g_calibrationRunning) {
        return -2;
    }
    if (command.opcode == 0x21U) {
        const uint32_t now = HAL_GetTick();
        const service_bus_voltage_sample_t bus = service_bus_voltage_get_sample(now);
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        bool started = false;
        if (!g_pwmStopLatched && !g_driverFaultLatched && app_calibration_bus_is_low(bus)) {
            started = platform_pwm_start_test();
            if (started) {
                g_calibrationStartMs = now;
                service_calibration_start_current();
                g_calibrationRunning = true;
            }
        }
        __set_PRIMASK(primask);
        return started ? 0 : -2;
    }

    if (command.opcode == 0x25U || command.opcode == 0x26U) {
        if (!app_calibration_bus_is_low(service_bus_voltage_get_sample(HAL_GetTick()))) {
            return -2;
        }
        if (command.opcode == 0x25U) {
            const calibration_snapshot_t calibration = service_calibration_get_snapshot();
            if (command.value != 0) {
                return -3;
            }
            if (!g_importedCurrentOffsets && calibration.state != CALIBRATION_CURRENT_DONE &&
                service_calibration_store_get_state() != CALIBRATION_STORE_LOADED) {
                return -2;
            }
            return service_calibration_store_save(calibration.offset) ? 0 : -4;
        }

        /* 把三个相对于 ADC 中点的有符号字节解成原始计数，不在导入时写 Flash。 */
        if (command.value < 0 || (uint32_t)command.value > UINT32_C(0xFFFFFF)) {
            return -3;
        }
        uint16_t offsets[3];
        for (uint32_t i = 0U; i < 3U; ++i) {
            const uint32_t byte = ((uint32_t)command.value >> (8U * i)) & 0xFFU;
            const int32_t centered = (int32_t)byte - (byte >= 128U ? 256 : 0);
            offsets[i] = (uint16_t)(2048 + centered);
        }
        if (!service_calibration_set_current_offsets(offsets)) {
            return -3;
        }
        service_motor_set_current_offsets(offsets);
        g_importedCurrentOffsets = true;
        return 0;
    }

    const service_encoder_sample_t encoder = service_encoder_get_sample();
    if (!encoder.valid) {
        return -2;
    }
    if (command.opcode == 0x22U) {
        service_calibration_set_mechanical_zero(encoder.relativeRad);
        return 0;
    }
    if (command.opcode == 0x23U) {
        if (command.value != -1 && command.value != 1) {
            return -3;
        }
        return service_calibration_set_direction((int8_t)command.value) ? 0 : -3;
    }
    if (command.value < -6284 || command.value > 6284) {
        return -3;
    }
    if (!app_calibration_bus_is_low(service_bus_voltage_get_sample(HAL_GetTick()))) {
        return -2;
    }
    service_calibration_set_electrical_reference(encoder.electricalRad,
                                                 (float)command.value * 0.001f);
    return 0;
}

#ifdef SPI_DMA_TIMING_BENCH
static uint32_t g_spiBenchDryStartMs;
static bool g_spiBenchDryRunning;
volatile uint32_t g_spiBenchPhaseMask;
#endif

static int32_t app_execute_command(service_command_t command)
{
#ifdef SPI_DMA_BENCH
#ifdef SPI_DMA_TIMING_BENCH
    if (command.opcode == 0x11U) {
        if (command.value != 0 || platform_pwm_is_driver_enabled()) return -3;
    } else
#endif
    if (command.opcode != 0x01U && command.opcode != 0x02U) return -3;
#endif
    if (command.opcode == 0x01U) {
        if (g_busFault != 0U) {
            return g_busFault;
        }
        if (g_f06StopReason != 0U) {
            return g_f06StopReason;
        }
        return g_driverFaultLatched ? 2 : (g_pwmStopLatched ? 1 : 0);
    }
    if (command.opcode == 0x02U) {
        app_stop_pwm(true);
        return 0;
    }
    if (command.opcode >= 0x21U && command.opcode <= 0x26U) {
        return app_execute_calibration(command);
    }
    if (command.opcode < 0x11U || command.opcode > 0x13U) {
        return -1;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int32_t result = -2;
    if (!g_pwmStopLatched && !g_driverFaultLatched && !g_calibrationRunning && !g_f06Running &&
        platform_pwm_start_test()) {
        g_controlTest = true;
#ifdef SPI_DMA_TIMING_BENCH
        g_spiBenchDryStartMs = HAL_GetTick();
        g_spiBenchDryRunning = true;
        g_spiBenchPhaseMask = 0U;
#endif
        service_motor_set_command(command.opcode - 0x10U, command.value);
        result = 0;
    }
    __set_PRIMASK(primask);
    return result;
}

static int32_t app_execute_uart_command(service_command_t command)
{
    g_commandReadback = 0;
#ifdef SPI_DMA_BENCH
    extern volatile uint32_t g_spiBenchRequest;
    extern volatile uint32_t g_spiBenchActive;
    if (command.opcode == 0x1eU && command.value >= 9101 && command.value <= 9104 &&
        platform_pwm_is_stopped() && g_spiBenchRequest == 0U && g_spiBenchActive == 0U) {
        g_spiBenchRequest = (uint32_t)(command.value - 9100);
        return 0;
    }
#ifdef SPI_DMA_TIMING_BENCH
    if (command.opcode != 0x01U && command.opcode != 0x02U && command.opcode != 0x11U &&
        command.opcode != APP_UART_TEST_STOP &&
        !(command.opcode >= 0x40U && command.opcode <= 0x43U) &&
        !(command.opcode >= 0x50U && command.opcode <= 0x53U)) return -3;
#else
    if (command.opcode != 0x01U && command.opcode != 0x02U) return -3;
#endif
#endif
    if (command.opcode == APP_UART_SLEEP_PROBE) {
        if (command.value != 0x530001) return -3;
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        const service_bus_voltage_sample_t bus = service_bus_voltage_get_sample(HAL_GetTick());
        int result = -2;
        if (!g_pwmStopLatched && !g_driverFaultLatched && !g_busFault &&
            !g_controlTest && !g_calibrationRunning && !g_f06Running &&
            !g_f06FixedHasStopped && !g_f06StopReason && platform_pwm_is_stopped() &&
            bus.state == SERVICE_BUS_VOLTAGE_NORMAL && bus.voltageV > 22.0f && bus.voltageV < 26.0f) {
            /* 移交前锁住全部启动路径，即使钳位自检失败也不再使用 TIM2。 */
            g_pwmStopLatched = true;
            if (platform_sleep_probe_start()) result = 0;
        }
        __set_PRIMASK(mask);
        return result;
    }
    if (command.opcode == APP_UART_CAL00P_DIAG) {
        if (command.value >= 9011 && command.value <= 9063) {
            const uint8_t trialCode = (uint8_t)(command.value - 9000);
            const uint8_t phase = trialCode / 10U;
            const uint8_t repeat = trialCode % 10U;
            if (phase < 1U || phase > 6U || repeat < 1U || repeat > 3U ||
                cal00p_diag_is_active() || g_controlTest || g_calibrationRunning || g_f06Running ||
                !platform_pwm_cal00p_lock_inputs()) {
                return -2;
            }
            g_pwmStopLatched = true;
            if (!cal00p_diag_arm(trialCode, HAL_GetTick())) return -2;
            cal00p_diag_record_event(CAL00P_EVENT_ARM, trialCode, HAL_GetTick(),
                                     DWT->CYCCNT, GPIOB->IDR, TIM1->BDTR,
                                     g_driverFaultLatched, g_pwmStopLatched, g_busFault);
            return 0;
        }
        if (command.value == 9100 || command.value == 9101) {
            const bool awake = command.value == 9101;
            if (!cal00p_diag_is_active() || cal00p_diag_is_sealed() ||
                !platform_pwm_cal00p_set_driver_awake(awake)) {
                return -2;
            }
            cal00p_diag_record_event(awake ? CAL00P_EVENT_NSLEEP_HIGH : CAL00P_EVENT_NSLEEP_LOW,
                                     awake ? 1U : 0U, HAL_GetTick(), DWT->CYCCNT,
                                     GPIOB->IDR, TIM1->BDTR, g_driverFaultLatched,
                                     g_pwmStopLatched, g_busFault);
            return 0;
        }
        if (command.value == 9102) {
            if (!cal00p_diag_is_active() || cal00p_diag_is_sealed()) return -2;
            cal00p_diag_mark(HAL_GetTick(), g_driverFaultLatched, g_pwmStopLatched, g_busFault);
            return 0;
        }
        if (command.value == 9103) {
            if (!cal00p_diag_is_active() || cal00p_diag_is_sealed()) return -2;
            cal00p_diag_record_event(CAL00P_EVENT_SEAL, 0U, HAL_GetTick(), DWT->CYCCNT,
                                     GPIOB->IDR, TIM1->BDTR, g_driverFaultLatched,
                                     g_pwmStopLatched, g_busFault);
            return cal00p_diag_seal() ? 0 : -2;
        }
        if (command.value == 9104) {
            return cal00p_diag_release() ? 0 : -2;
        }
        if (command.value >= 0 && command.value <
            (int32_t)(CAL00P_DIAG_QUERY_EVENT_BASE +
                      CAL00P_DIAG_EVENT_CAPACITY * CAL00P_DIAG_QUERY_EVENT_STRIDE)) {
            return cal00p_diag_read((uint32_t)command.value, &g_commandReadback) ? 0 : -3;
        }
        return -3;
    }
    if (command.opcode == APP_UART_F06_DIAG) {
        if (command.value == APP_F06_START_STILL_QUERY) {
            if (g_f06Running || g_controlTest || g_calibrationRunning ||
                !platform_pwm_is_stopped() || platform_pwm_is_driver_enabled()) return -2;
            g_commandReadback = f06_start_still_ready(&g_f06StartStill, platform_time_now_cycles());
            return 0;
        }
        if (command.value == APP_F06_ENCODER_TRACE_REQUEST) {
            if (g_f06EncoderTraceActive || g_controlTest || g_calibrationRunning || g_f06Running ||
                !platform_pwm_is_stopped() || platform_pwm_is_driver_enabled()) return -2;
            g_f06EncoderTraceCount = 0U;
            g_f06EncoderTraceStartMs = HAL_GetTick();
            g_f06EncoderTraceActive = true;
            g_commandReadback = command.value;
            return 0;
        }
        if (command.value == 45) {
            g_commandReadback = (int32_t)g_sweepCount;
            return 0;
        }
        if (command.value == 46) {
            g_commandReadback = (int32_t)g_f06FixedOrigin;
            return 0;
        }
        if (command.value == 47) {
            g_commandReadback = (int32_t)F06_TOTAL_LIMIT_COUNTS;
            return 0;
        }
        if (command.value >= 48 && command.value <= 50) {
            g_commandReadback = command.value == 48 ? g_f06TurnStarted :
                command.value == 49 ? g_f06TurnPosition : g_f06TurnBlocked;
            return 0;
        }
        if (command.value >= 51 && command.value <= 59) {
            const platform_encoder_read_stats_t stats = platform_encoder_read_stats();
            const platform_encoder_read_diag_t *d = &g_encoderFirstFault;
            switch (command.value) {
                case 51: g_commandReadback = d->reason; break;
                case 52: g_commandReadback = d->high | ((uint32_t)d->low << 8U) |
                                             ((uint32_t)d->highAgain << 16U); break;
                case 53: g_commandReadback = d->stage | ((uint32_t)d->spiResult << 4U) |
                                             ((uint32_t)d->retries << 8U) | ((uint32_t)d->status << 16U); break;
                case 54: g_commandReadback = (int32_t)d->elapsedCycles; break;
                case 55: g_commandReadback = (int32_t)(d->startCycles & 0xffffU); break;
                case 56: g_commandReadback = (int32_t)(d->startCycles >> 16U); break;
                case 57: g_commandReadback = (int32_t)stats.coherenceMismatches; break;
                case 58: g_commandReadback = (int32_t)stats.recoveredSamples; break;
                case 59: g_commandReadback = (int32_t)stats.maxElapsedCycles; break;
            }
            return 0;
        }
        if (command.value >= 100 && command.value < 700) {
            const uint32_t index = (uint32_t)command.value - 100U;
            if (g_f06Running || index >= g_sweepCount) return -3;
            g_commandReadback = (int32_t)(g_sweepSamples[index] & 0x3fffU);
            return 0;
        }
        if (command.value >= 1000 && command.value < 1600) {
            const uint32_t index = (uint32_t)command.value - 1000U;
            if (g_f06Running || index >= g_sweepCount) return -3;
            g_commandReadback = (int32_t)(g_sweepSamples[index] >> 14U);
            return 0;
        }
        if (command.value >= 40 && command.value <= 43) {
            g_commandReadback = (int32_t)platform_sleep_probe_read((unsigned)command.value - 40U);
            return 0;
        }
        if (command.value >= 14 && command.value < 39) {
            const unsigned index = (unsigned)command.value - 14U;
            const volatile pwm_stop_sample_t *s = &g_stopTrace[index / 5U];
            const unsigned field = index % 5U;
            const uint32_t word = field < 2U ? s->ms : s->cycles;
            g_commandReadback = (int32_t)(field == 4U ? s->flags :
                ((word >> (16U * (field & 1U))) & 0xffffU));
            return 0;
        }
        switch (command.value) {
        case 12: g_commandReadback = (int32_t)(g_stopGeneration & 0xffffU); break;
        case 13: g_commandReadback = g_driverFaultLatched ? 1 : 0; break;
        case 44: g_commandReadback = (int32_t)g_sleepFaultEvents; break;
        case 0: g_commandReadback = (int32_t)g_rejectMask; break;
        case 1: g_commandReadback = (int32_t)g_rejectAgeUs; break;
        case 2: g_commandReadback = (int32_t)g_rejectCooldown; break;
        case 3: g_commandReadback = (int32_t)g_rejectSequence; break;
        case 4: g_commandReadback = (int32_t)(service_motor_phase_peak() * 1000000.0f); break;
        case 5: g_commandReadback = g_cal.step; break;
        case 6: g_commandReadback = g_cal.result; break;
        case 7: g_commandReadback = g_calVerified ?
                    (int32_t)(g_cal.candidate * 1000000.0f) : -1; break;
        case 8: g_commandReadback = (int32_t)(g_cal.maxError * 1000000.0f); break;
        case 9: g_commandReadback = (int32_t)(g_rejectTick & 0xFFFFU); break;
        case 10: g_commandReadback = (int32_t)(g_rejectTick >> 16U); break;
        case 11: g_commandReadback = g_rejectSpeed; break;
        default: return -3;
        }
        return 0;
    }
    if (command.opcode == APP_UART_F06_RAM_ZERO) {
        if (command.value < 0 || command.value > 6283185) return -3;
        if (g_controlTest || g_calibrationRunning || g_pwmStopLatched || g_driverFaultLatched ||
            !platform_pwm_is_stopped() || platform_pwm_is_driver_enabled()) return -2;
        const service_encoder_sample_t encoder = service_encoder_get_sample();
        if (!encoder.valid || !service_calibration_set_direction(1)) return -2;
        service_calibration_set_electrical_reference(encoder.electricalRad,
            encoder.electricalRad - (float)command.value * 0.000001f);
        g_commandReadback = command.value;
        return 0;
    }
#ifdef F06_Q_STEP_BENCH
    const bool qStep = command.opcode == APP_UART_F06_Q_STEP;
    if (qStep && command.value != -6025 && command.value != 6025) {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (g_qStepActive) g_f06StopReason = Q_STEP_STOP_BAD_REQUEST;
        app_stop_pwm(true);
        __set_PRIMASK(mask);
        return -3;
    }
#endif
    if (
#ifdef F06_Q_STEP_BENCH
        qStep ||
#endif
        command.opcode == APP_UART_F06_PULSE || command.opcode == APP_UART_F06_ROTOR_PULSE ||
        command.opcode == APP_UART_F06_ALIGN ||
        command.opcode == APP_UART_F06_SPIN || command.opcode == APP_UART_F06_VOLTAGE_SPIN ||
        command.opcode == APP_UART_F06_FIXED_PULSE || command.opcode == APP_UART_F06_CAL) {
        const bool scan = command.opcode == APP_UART_F06_CAL;
        const bool fixed = command.opcode == APP_UART_F06_FIXED_PULSE;
        f06_fixed_pulse_t pulse = {0};
        const bool align = command.opcode == APP_UART_F06_ALIGN;
        const bool voltageSpin = command.opcode == APP_UART_F06_VOLTAGE_SPIN;
        const bool spin = command.opcode == APP_UART_F06_SPIN || voltageSpin;
        const bool vector = align || spin || fixed || scan;
        const int32_t limit = voltageSpin ? APP_F06_VOLTAGE_SPIN_MAX_MV : CONTROL_F06_IQ_LIMIT_MA;
#ifdef F06_Q_STEP_BENCH
        const bool rotor = command.opcode == APP_UART_F06_ROTOR_PULSE || qStep;
#else
        const bool rotor = command.opcode == APP_UART_F06_ROTOR_PULSE;
#endif
        const bool noise = rotor && command.value >= 2 && command.value <= 4;
        const bool adcOnly = noise && command.value == 2;
        if (rotor && !noise
#ifdef F06_Q_STEP_BENCH
            && !qStep
#endif
        ) {
            if (command.value != 0 && command.value != -500 && command.value != 500 &&
                command.value != -250 && command.value != 250 && !app_f06_is_d_step(command.value)) return -3;
        } else if (scan) {
            if (command.value != 100 && command.value != 200 && command.value != 300) return -3;
        } else if (!noise
#ifdef F06_Q_STEP_BENCH
                   && !qStep
#endif
                   && (fixed ? !f06_fixed_decode((uint32_t)command.value, &pulse) :
                    (command.value < (vector ? 1 : 0) || command.value > limit))) {
            return -3;
        }
        const float fixedAngle = (float)pulse.angleDeg * 0.01745329252f;
        const float fixedSine = fixed ? sinf(fixedAngle) : 0.0f;
        const float fixedCosine = fixed ? cosf(fixedAngle) : 1.0f;
        const uint32_t now = HAL_GetTick();
        const service_bus_voltage_sample_t bus = service_bus_voltage_get_sample(now);
        const service_encoder_sample_t encoder = service_encoder_get_sample();
        const calibration_snapshot_t cal = service_calibration_get_snapshot();
        const bool extendedFixed = fixed && pulse.currentMa >= 500U;
        const bool startSpeedBlocked = rotor
            ? !f06_start_still_ready(&g_f06StartStill, platform_time_now_cycles())
            : (fixed || scan) && fabsf(encoder.speedRadS) >
                (extendedFixed ? F06_FIXED_EXTENDED_START_SPEED_RAD_S : 0.05f);
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        uint32_t blocked = 0U;
        if (g_controlTest || g_calibrationRunning || g_f06Running) blocked |= 1U;
        if (g_pwmStopLatched) blocked |= 2U;
        if (g_driverFaultLatched) blocked |= 4U;
        if (g_busFault || bus.state != SERVICE_BUS_VOLTAGE_NORMAL) blocked |= 8U;
        if (!vector && !cal.electricalReferenceValid) blocked |= 16U;
        if (!encoder.valid) blocked |= 32U;
        if (!encoder.speedValid) blocked |= 64U;
        const uint32_t age = service_motor_feedback_age_us();
        if (!service_motor_f06_feedback_ready()) blocked |= 128U;
        if (cal.state != CALIBRATION_CURRENT_DONE &&
            service_calibration_store_get_state() != CALIBRATION_STORE_LOADED) blocked |= 256U;
        for (uint8_t gain = 0U; gain < 4U; ++gain) {
            if (!voltageSpin && service_motor_read_gain(gain) <= 0) blocked |= 512U << gain;
        }
        if (startSpeedBlocked) blocked |= 8192U;
        const uint32_t sinceStop = HAL_GetTick() - g_f06FixedStoppedMs;
        const uint32_t remaining = g_f06FixedHasStopped && sinceStop < F06_FIXED_COOLDOWN_MS ?
                                   F06_FIXED_COOLDOWN_MS - sinceStop : 0U;
        if (remaining) blocked |= 16384U;
        const bool turn = fixed && pulse.sweepSequence && pulse.holdMs == F06_FIXED_TURN_SELECTOR;
        if ((turn && (g_f06TurnBlocked || g_f06TurnStarted >= F06_FIXED_TURN_SEGMENTS)) ||
            (!turn && g_f06TurnStarted > 0U && g_f06TurnStarted < F06_FIXED_TURN_SEGMENTS)) blocked |= 32768U;
#ifdef F06_Q_STEP_BENCH
        if (qStep) {
            if (g_qStepActive) {
                g_f06StopReason = Q_STEP_STOP_BAD_REQUEST;
                app_stop_pwm(true);
                __set_PRIMASK(primask);
                return -2;
            }
            if (!platform_pwm_is_stopped() || platform_pwm_is_driver_enabled() ||
                !isfinite(encoder.speedRadS) || !isfinite(g_qStepAngle) || !isfinite(g_qStepSpeed) ||
                cal.direction != 1 || !isfinite(cal.electricalOffsetRad) ||
                fabsf(cal.electricalOffsetRad - 3.598335f) > 0.000002f ||
                service_motor_read_gain(0U) != 725 ||
                service_motor_read_gain(1U) != 1105840 ||
                service_motor_read_gain(2U) != 725 ||
                service_motor_read_gain(3U) != 1382300) blocked |= 65536U;
        }
#endif
        if (!blocked && (adcOnly ? platform_pwm_start_adc_only() : platform_pwm_start_f06())) {
            g_f06StartStill.count = 0U;
            service_motor_set_bus(bus.voltageV, true);
            service_motor_set_powered(true);
            service_motor_set_command(1U, vector || rotor ? 0 : command.value);
            g_f06RotorPulse = rotor;
            if (rotor) {
                g_f06RotorIqMa = command.value;
                g_f06NoiseMode = noise ? (uint8_t)command.value : 0U;
                if (noise) {
                    uint16_t raw[3];
                    g_f06NoiseAdcCount = platform_adc_injected_snapshot(raw);
                    g_f06RotorTraceCount = 0U;
                }
                g_f06RotorTrace = command.value == -250 || command.value == 250 ||
                                  app_f06_is_d_step(command.value);
                if (g_f06RotorTrace) g_f06RotorTraceCount = 0U;
                g_f06RotorLastRaw = encoder.raw;
                g_f06FixedOrigin = encoder.raw;
                service_motor_begin_rotor_pulse();
#ifdef F06_FAST_TRACE_BENCH
                if (app_f06_is_d_step(command.value)) {
                    service_motor_fast_trace_begin(command.value != APP_F06_D_STEP_SELECTOR);
                }
#endif
                g_commandReadback = command.value;
            }
            if (align) {
                f06_alignment_start(&g_alignment, now, cal.direction);
            }
            if (spin) {
                f06_spin_start(&g_spin, cal.direction);
            }
            if (scan) {
                g_calVerified = false;
                f06_cal_begin(&g_cal, now, encoder.raw, command.value * 0.001f, cal.direction);
                service_motor_set_vector_current(0.0f, 0.0f, 1.0f, 0.0f);
                g_commandReadback = command.value;
            } else if (fixed) {
                g_fixedPulse = pulse;
                if (pulse.sweepSequence) {
                    g_sweepCount = 0U;
                    g_sweepNextMs = 0U;
                }
                service_motor_set_fixed_pulse_limit(pulse.currentMa, turn && g_f06TurnStarted == 0U);
                g_f06FixedOrigin = encoder.raw;
                g_scanGuard = (f06_scan_guard_t){0};
                if (turn) {
                    if (g_f06TurnStarted == 0U) g_f06TurnLastRaw = encoder.raw;
                    ++g_f06TurnStarted;
                }
                g_fixedAngle = fixedAngle;
                g_fixedSine = fixedSine;
                g_fixedCosine = fixedCosine;
                service_motor_set_vector_current(0.0f, fixedSine, fixedCosine, fixedAngle);
                g_commandReadback = command.value;
            } else if (voltageSpin) {
                g_spinVoltageV = (float)command.value * 0.001f;
                service_motor_set_vector_voltage(0.0f, 0.0f, 1.0f, 0.0f);
            } else if (vector) {
                g_vectorCurrentA = (float)command.value * 0.001f;
                service_motor_set_vector_current(0.0f, 0.0f, 1.0f, 0.0f);
            }
            g_f06Align = align;
            g_f06Spin = spin;
            g_f06Fixed = fixed;
            g_calActive = scan;
            g_f06VoltageSpin = voltageSpin;
            g_f06StartMs = now;
#ifndef F06_START_HOST_TEST
            if (turn) {
                g_t05Samples = 0U;
                g_t05DurationMs = 0U;
                g_t05MinPwmMarginTicks = UINT32_MAX;
                g_t05MaxFeedbackAgeUs = 0.0f;
                g_t05StartCycles = DWT->CYCCNT;
                g_t05Active = true;
            }
#endif
            g_f06TimeoutMs = noise ? 200U : rotor ? (app_f06_is_d_step(command.value) ? 200U : g_f06RotorTrace || command.value == 0 ?
                                         APP_F06_ROTOR_TRACE_MS : 175U) :
                             turn ? F06_FIXED_TURN_SEGMENT_MS :
                             pulse.sweepSequence && pulse.holdMs == F06_FIXED_ZERO_SELECTOR ? F06_FIXED_ZERO_TOTAL_MS :
                             pulse.sweepSequence && (pulse.holdMs == F06_FIXED_MAP_240_SELECTOR ||
                             pulse.holdMs == F06_FIXED_MAP_360_SELECTOR) ? F06_FIXED_MAP_240_TOTAL_MS :
                             pulse.sweepSequence && (pulse.holdMs == 301U || pulse.holdMs == 302U || pulse.holdMs == 303U) ? 3000U :
                             pulse.sweepSequence && pulse.holdMs != 400U ? pulse.holdMs * 10U :
                             (pulse.stepSequence || pulse.sweepSequence) ? F06_FIXED_STEP_TOTAL_MS :
                             scan ? CAL_TOTAL_MS : fixed ? F06_FIXED_HARD_TIMEOUT_MS :
                             spin ? CONTROL_F06_SPIN_TIMEOUT_MS :
                             align ? CONTROL_F06_ALIGN_TIMEOUT_MS : CONTROL_F06_PULSE_MS;
#ifdef F06_Q_STEP_BENCH
            if (qStep) {
                g_f06QArmCycles = platform_time_now_cycles();
                g_qStepLastCycles = g_f06QArmCycles;
                g_f06QTraceCount = g_f06QPostCount = 0U;
                g_qStepPostActive = false;
                g_f06QRiseCycles = g_f06QFallCycles = g_f06QEdgeFlags = 0U;
                g_f06QStopRequestCycles = g_f06QStoppedCycles = 0U;
                g_f06QStopReason = g_f06QFault = g_f06QStopFlags = 0U;
                g_f06QOrigin = encoder.raw;
                g_qStepIqMa = command.value < 0 ? -25 : 25;
                service_motor_q_step_begin();
                g_qStepActive = true;
                g_f06TimeoutMs = 16U;
            }
#endif
            g_f06SampleMs = now;
            g_f06BusPollMs = now;
            g_f06StopReason = 0U;
            g_controlTest = !adcOnly;
            g_f06Running = true;
            __set_PRIMASK(primask);
            return 0;
        }
        g_rejectMask = blocked ? blocked : platform_pwm_start_failure() << 15U;
        g_rejectTick = now;
        g_rejectSpeed = (int32_t)(encoder.speedRadS * 1000000.0f);
        g_rejectAgeUs = age;
        g_rejectCooldown = remaining;
        g_rejectSequence = command.sequence;
        g_commandReadback = (int32_t)g_rejectMask;
        __set_PRIMASK(primask);
        return -2;
    }
    if (command.opcode == APP_UART_TEST_STOP) {
        if (command.value != 0) {
            return -3;
        }
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (g_f06Fixed || g_calActive) {
            g_f06StopReason = 17U;
        }
        app_stop_pwm(false);
        __set_PRIMASK(primask);
        return 0;
    }
    if (command.opcode >= APP_UART_GAIN_READ_FIRST &&
        command.opcode < APP_UART_GAIN_READ_FIRST + SERVICE_MOTOR_GAIN_COUNT) {
        if (command.value != 0) {
            return -3;
        }
        g_commandReadback = service_motor_read_gain(command.opcode - APP_UART_GAIN_READ_FIRST);
        return 0;
    }
    if (command.opcode >= APP_UART_GAIN_WRITE_FIRST &&
        command.opcode < APP_UART_GAIN_WRITE_FIRST + SERVICE_MOTOR_GAIN_COUNT) {
        const uint8_t index = command.opcode - APP_UART_GAIN_WRITE_FIRST;
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        int32_t result = -2;
        if (!g_controlTest && !g_calibrationRunning && platform_pwm_is_stopped()) {
            result = -3;
            if (service_motor_write_gain(index, command.value)) {
                g_commandReadback = service_motor_read_gain(index);
                result = 0;
            }
        }
        __set_PRIMASK(primask);
        return result;
    }
    return app_execute_command(command);
}

static void app_poll_uart(void)
{
    static uint8_t frame[SERVICE_COMMAND_BYTES];
    static uint8_t length;
    static uint32_t lastByteMs;
    const uint32_t now = HAL_GetTick();
    if (now - lastByteMs > 20U) {
        length = 0U;
    }
    uint8_t byte;
    for (unsigned int i = 0U; i < SERVICE_COMMAND_BYTES && platform_uart_receive_byte(&byte); ++i) {
        if (length == 0U && byte != SERVICE_COMMAND_SYNC) {
            continue;
        }
        frame[length++] = byte;
        lastByteMs = now;
        if (length == SERVICE_COMMAND_BYTES) {
            service_command_t command;
            if (service_command_decode(frame, &command)) {
                g_commandSequence = (float)command.sequence;
                g_commandResult = (float)app_execute_uart_command(command);
            }
            length = 0U;
        }
    }
}

/* ============================ 对外接口 ============================== */

void app_on_driver_exti(uint32_t cycles, uint32_t pins, uint32_t bdtr, bool pendingBeforeSleep)
{
    if (!pendingBeforeSleep && !(pins & DRV_NSLEEP_OC_EN_Pin) && !(bdtr & TIM_BDTR_MOE)) {
        if (g_sleepFaultEvents < 0xffffffU) ++g_sleepFaultEvents;
        cal00p_diag_record_event(CAL00P_EVENT_NFAULT_EXTI, 0U, HAL_GetTick(),
                                 cycles, pins, bdtr, g_driverFaultLatched,
                                 g_pwmStopLatched, g_busFault);
        return;
    }
    app_on_driver_fault(true, cycles, pins, bdtr);
}

void app_on_driver_fault(bool fromExti, uint32_t cycles, uint32_t pins, uint32_t bdtr)
{
    const bool running = g_f06Running;
    const uint8_t reason = g_f06StopReason;
    const uint32_t ms = HAL_GetTick();
    cal00p_diag_record_event(fromExti ? CAL00P_EVENT_NFAULT_EXTI :
                             CAL00P_EVENT_NFAULT_START_LOW,
                             reason, ms, cycles, pins, bdtr, g_driverFaultLatched,
                             g_pwmStopLatched, g_busFault);
    app_stop_f06_fault(MOTOR_FAULT_DRIVER);
    if (!g_driverFaultLatched) {
        g_stopTrace[4] = (pwm_stop_sample_t){ms, cycles,
            ((pins >> 10U) & 3U) | (fromExti ? 4U : 0U) |
            ((bdtr & TIM_BDTR_MOE) ? 8U : 0U) | (running ? 16U : 0U) |
            ((uint32_t)reason << 8U)};
        g_driverFaultLatched = true;
    }
}

bool app_driver_fault_is_latched(void)
{
    return g_driverFaultLatched;
}

void app_on_tick(void)
{
    const uint32_t now = HAL_GetTick();
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_pwmStopLatched) platform_sleep_probe_poll();
    if (g_f06Running) {
#ifdef F06_Q_STEP_BENCH
        const uint32_t cycles = platform_time_now_cycles();
        if (g_qStepActive && (app_q_step_deadline_missed(cycles) ||
                             cycles - g_qStepLastCycles > Q_STEP_GAP_LIMIT ||
                             now - g_f06StartMs >= g_f06TimeoutMs)) {
            g_f06StopReason = Q_STEP_STOP_DEADLINE;
            app_stop_f06_fault(MOTOR_FAULT_SAMPLE_TIMEOUT);
        } else
#endif
        if (now - g_f06BusPollMs >= CONTROL_VBUS_MAX_SAMPLE_AGE_MS) {
            g_f06StopReason = 5U;
            app_stop_f06_fault(MOTOR_FAULT_BUS_INVALID);
        } else if (now - g_f06SampleMs >= CONTROL_F06_SAMPLE_TIMEOUT_MS) {
            g_f06StopReason = 7U;
            app_stop_f06_fault(MOTOR_FAULT_SAMPLE_TIMEOUT);
        } else if (now - g_f06StartMs >= g_f06TimeoutMs) {
            if (g_calActive) {
                g_f06StopReason = 9U;
                app_stop_f06_fault(MOTOR_FAULT_ALIGN_TIMEOUT);
            } else if (g_f06Fixed && (g_fixedPulse.stepSequence || g_fixedPulse.sweepSequence)) {
                g_f06StopReason = 14U;
                app_stop_pwm(false);
            } else if (g_f06Fixed) {
                g_f06StopReason = 16U;
                app_stop_f06_fault(MOTOR_FAULT_FIXED_PULSE_TIMEOUT);
            } else if (g_f06Spin) {
                g_f06StopReason = 12U;
                app_stop_f06_fault(MOTOR_FAULT_SPIN_TIMEOUT);
            } else if (g_f06Align) {
                g_f06StopReason = 9U;
                app_stop_f06_fault(MOTOR_FAULT_ALIGN_TIMEOUT);
            } else {
                g_f06StopReason = 6U;
                app_stop_pwm(false);
            }
        }
    }
    __set_PRIMASK(primask);
    service_telemetry_on_tick();
}

#ifdef F06_Q_STEP_BENCH
static void app_q_step_on_sample(const uint16_t raw[3])
{
    const uint32_t now = platform_time_now_cycles();
    if (app_q_step_deadline_missed(now) || now - g_qStepLastCycles > Q_STEP_GAP_LIMIT ||
        g_f06QTraceCount >= Q_STEP_TRACE_CAPACITY) {
        g_f06StopReason = Q_STEP_STOP_DEADLINE;
        app_stop_f06_fault(MOTOR_FAULT_SAMPLE_TIMEOUT);
        return;
    }
    g_qStepLastCycles = now;
    const bool rise = !(g_f06QEdgeFlags & 1U) && now - g_f06QArmCycles >= Q_STEP_ZERO_BEFORE;
    const uint32_t elapsed = now - g_f06QRiseCycles;
    const bool fall = (g_f06QEdgeFlags & 1U) && !(g_f06QEdgeFlags & 2U) && elapsed >= Q_STEP_HOLD;
    if (raw && (g_f06QEdgeFlags & 2U) && now - g_f06QFallCycles >= Q_STEP_ZERO_AFTER) {
        g_f06StopReason = Q_STEP_STOP_COMPLETE;
        app_stop_pwm(false);
        return;
    }
    const int16_t iqMa = rise || ((g_f06QEdgeFlags & 1U) && elapsed < Q_STEP_HOLD) ? g_qStepIqMa : 0;
    service_motor_set_rotor_pulse_current(0.0f, iqMa * 0.001f);
    const bool committed = service_motor_on_sample(raw);
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!g_qStepActive) {
        __set_PRIMASK(mask);
        return;
    }
    if (!committed) {
        g_f06StopReason = 7U;
        app_stop_f06_fault(MOTOR_FAULT_NONE);
        __set_PRIMASK(mask);
        return;
    }
    if (rise) {
        g_f06QRiseCycles = now;
        g_f06QEdgeFlags |= 1U;
    }
    if (fall) {
        g_f06QFallCycles = now;
        g_f06QEdgeFlags |= 2U;
    }
    g_f06SampleMs = HAL_GetTick();
    __set_PRIMASK(mask);

    extern volatile uint32_t g_pwmWriteTimerCount;
    const uint32_t phase = g_pwmWriteTimerCount;
    const uint32_t limit = BOARD_PWM_PERIOD_TICKS - 100U;
    const uint16_t margin = phase >= BOARD_SAMPLE_TRIGGER_TICKS && phase < limit ? limit - phase : 0U;
    float id, iq;
    uint16_t flags;
    service_motor_q_step_feedback(&id, &iq, &flags);
    volatile f06_q_step_row_t *row = &g_f06QTrace[g_f06QTraceCount];
    *row = (f06_q_step_row_t){
        .cycles = now, .feedbackAgeCycles = now - g_qStepEncoderCycles,
        .electricalRad = g_qStepAngle, .speedRadS = g_qStepSpeed, .idA = id, .iqA = iq,
        .iqRefMa = iqMa, .raw = {raw[0], raw[1], raw[2]}, .encoder = g_qStepEncoder,
        .pwmMarginTicks = margin, .flags = flags
    };
    row->executionCycles = platform_time_now_cycles() - now;
    ++g_f06QTraceCount;
}
#endif

void app_on_current_sample(const uint16_t raw[3])
{
#ifdef F06_Q_STEP_BENCH
    if (g_qStepActive) {
        app_q_step_on_sample(raw);
        return;
    }
#endif
    if (g_calibrationRunning && raw != NULL) {
        service_calibration_on_current_sample(raw);
    } else if (g_controlTest) {
        const bool committed = service_motor_on_sample(raw);
#ifndef F06_START_HOST_TEST
        if (g_t05Active) {
            const float age = service_motor_last_step_feedback_age_us();
            if (age > g_t05MaxFeedbackAgeUs) g_t05MaxFeedbackAgeUs = age;
            if (committed) {
                const uint32_t phase = g_pwmWriteTimerCount;
                const uint32_t limit = BOARD_PWM_PERIOD_TICKS - 100U;
                const uint32_t margin = phase >= BOARD_SAMPLE_TRIGGER_TICKS && phase < limit ?
                                        limit - phase : 0U;
                if (margin < g_t05MinPwmMarginTicks) g_t05MinPwmMarginTicks = margin;
            }
        }
#endif
        if (g_f06Running) {
            if (committed) {
                g_f06SampleMs = HAL_GetTick();
            } else {
                g_f06StopReason = 7U;
                app_stop_f06_fault(MOTOR_FAULT_NONE);
            }
        }
    } else if (!g_calibrationRunning && raw != NULL) {
        d02_pwm_on_sample();
    }
}

#ifndef F06_START_HOST_TEST
static bool app_encoder_launch_window(void)
{
    if ((TIM1->CR1 & TIM_CR1_CEN) == 0U || (TIM2->CR1 & TIM_CR1_CEN) == 0U) return true;
    const uint32_t phase = TIM2->CNT;
    const uint32_t ticksPerUs = BOARD_TIMER_CLOCK_HZ / 1000000U;
    /* Leave 60 us for the sample plus 2 us from the launch check to the next ADC trigger. */
    return phase >= BOARD_SAMPLE_TRIGGER_TICKS + 28U * ticksPerUs &&
           phase <= BOARD_SAMPLE_TRIGGER_TICKS + BOARD_SAMPLE_PERIOD_TICKS -
                    (PLATFORM_ENCODER_READ_BUDGET_US + 2U) * ticksPerUs;
}
#endif

void app_poll(void)
{
    static uint32_t lastEncoderMs;
    if (g_pwmStopLatched) {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        platform_sleep_probe_poll();
        __set_PRIMASK(mask);
    }
    const uint32_t now = HAL_GetTick();
    service_bus_voltage_poll(now);
    const service_bus_voltage_sample_t bus = service_bus_voltage_get_sample(now);
    if (g_busFault == 0U &&
        service_bus_voltage_requires_shutdown(bus.state, platform_pwm_is_driver_enabled())) {
        service_motor_fault_t reason = MOTOR_FAULT_BUS_INVALID;
        if (bus.state == SERVICE_BUS_VOLTAGE_OVERVOLTAGE) {
            g_busFault = 4U;
            reason = MOTOR_FAULT_BUS_OVERVOLTAGE;
        } else if (bus.state == SERVICE_BUS_VOLTAGE_UNDERVOLTAGE) {
            g_busFault = 3U;
            reason = MOTOR_FAULT_BUS_UNDERVOLTAGE;
        } else {
            g_busFault = 5U;
        }
        cal00p_diag_record_event(CAL00P_EVENT_BUS_FAULT, g_busFault, now,
                                 DWT->CYCCNT, GPIOB->IDR, TIM1->BDTR,
                                 g_driverFaultLatched, g_pwmStopLatched, g_busFault);
        app_stop_f06_fault(reason);
    }
    cal00p_diag_poll(now, g_driverFaultLatched, g_pwmStopLatched, g_busFault);
    if (g_f06Running && bus.state == SERVICE_BUS_VOLTAGE_NORMAL) {
        g_f06BusPollMs = now;
    }
    if (g_calibrationRunning) {
        const bool abort = !app_calibration_bus_is_low(bus) ||
                           now - g_calibrationStartMs >= CONTROL_CALIBRATION_TIMEOUT_MS;
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        const calibration_snapshot_t calibration = service_calibration_get_snapshot();
        if (abort || calibration.state != CALIBRATION_CURRENT_COLLECTING) {
            service_calibration_abort_current();
            platform_pwm_stop();
            g_calibrationRunning = false;
            if (!abort && calibration.state == CALIBRATION_CURRENT_DONE) {
                service_motor_set_current_offsets(calibration.offset);
            }
        }
        __set_PRIMASK(primask);
    }
    app_poll_uart();
    const uint32_t encoderNow = HAL_GetTick();
    if (g_f06EncoderTraceActive &&
        (encoderNow - g_f06EncoderTraceStartMs >= 600U ||
         !platform_pwm_is_stopped() || platform_pwm_is_driver_enabled())) {
        g_f06EncoderTraceActive = false;
    }
#ifdef F06_START_HOST_TEST
    const bool launchAllowed = true;
#else
    bool launchAllowed = app_encoder_launch_window();
#endif
#ifdef SPI_DMA_TIMING_BENCH
    uint32_t phaseBin = 0U;
    if (g_spiBenchDryRunning) {
        const uint32_t elapsed = encoderNow - g_spiBenchDryStartMs;
        if (elapsed >= 2000U || platform_pwm_is_driver_enabled() || !g_controlTest) {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            app_stop_pwm(false);
            __set_PRIMASK(mask);
            g_spiBenchDryRunning = false;
            launchAllowed = true;
        } else {
            const uint32_t phase = TIM2->CNT;

            /* Exercise both halves of the production window in alternating 100 ms blocks. */
            const uint32_t split = BOARD_SAMPLE_TRIGGER_TICKS + 33U * (BOARD_TIMER_CLOCK_HZ / 1000000U);
            phaseBin = phase < split ? 0U : 1U;
            launchAllowed = launchAllowed && phaseBin == (elapsed / 100U) % 2U;
        }
    }
#endif
    if (launchAllowed && encoderNow != lastEncoderMs && platform_encoder_start()) {
        lastEncoderMs = encoderNow;
#ifdef SPI_DMA_TIMING_BENCH
        if (g_spiBenchDryRunning) g_spiBenchPhaseMask |= 1U << phaseBin;
#endif
    }
    if (service_encoder_poll()) {
        const service_encoder_sample_t sample = service_encoder_get_sample();
        if (!g_f06Running && !g_controlTest && !g_calibrationRunning) {
            f06_start_still_push(&g_f06StartStill, sample.sampleCycles, sample.raw, sample.valid);
        }
        if (g_f06EncoderTraceActive) {
            const f06_encoder_trace_sample_t row = {
                sample.sampleCycles, sample.speedRadS, sample.raw,
                (sample.valid ? 1U : 0U) | (sample.speedValid ? 2U : 0U),
                sample.status
            };
            g_f06RotorTraceSamples.encoder[g_f06EncoderTraceCount] = row;
            if (++g_f06EncoderTraceCount == APP_F06_ENCODER_TRACE_SAMPLES) {
                g_f06EncoderTraceActive = false;
            }
        }
        const calibration_snapshot_t calibration = service_calibration_get_snapshot();
        const float angle = g_f06Align ? sample.electricalRad :
                            service_calibration_apply_electrical(sample.electricalRad);
        const float angleSine = sinf(angle);
        const float angleCosine = cosf(angle);
        const float outputAngle = service_calibration_apply_mechanical(sample.relativeRad) /
                                  MOTOR_GEAR_RATIO;
        const float outputSpeed = (float)calibration.direction * sample.speedRadS / MOTOR_GEAR_RATIO;
        float targetSine = 0.0f;
        float targetCosine = 1.0f;
        f06_spin_result_t spinResult = F06_SPIN_RUNNING;
        if (g_calActive && sample.valid && sample.speedValid) {
            float d, q;
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            service_motor_vector_feedback(&d, &q);
            __set_PRIMASK(mask);
            f06_cal_update(&g_cal, encoderNow, sample.raw, sample.speedRadS, d, q);
            targetSine = sinf(g_cal.target);
            targetCosine = cosf(g_cal.target);
        } else if (g_f06Align && sample.valid && sample.speedValid) {
            f06_alignment_update(&g_alignment, encoderNow, sample.relativeRad, angleSine, angleCosine);
            targetSine = sinf(g_alignment.targetElectrical);
            targetCosine = cosf(g_alignment.targetElectrical);
        } else if (g_f06Spin && sample.valid && sample.speedValid) {
            spinResult = f06_spin_update(&g_spin, encoderNow - g_f06StartMs, sample.relativeRad);
            const float electrical = g_spin.commandTravelRad * MOTOR_POLE_PAIRS;
            targetSine = sinf(electrical);
            targetCosine = cosf(electrical);
        } else if (g_f06Fixed && g_fixedPulse.sweepSequence) {
            const uint32_t elapsed = encoderNow - g_f06StartMs;
            if ((g_fixedPulse.holdMs == F06_FIXED_MAP_360_SELECTOR ||
                 g_fixedPulse.holdMs == F06_FIXED_TURN_SELECTOR ||
                 g_fixedPulse.holdMs == F06_FIXED_ZERO_SELECTOR) && sample.valid && sample.speedValid &&
                !f06_scan_guard_update(&g_scanGuard, g_f06FixedOrigin, sample.raw, elapsed)) {
                g_f06StopReason = 15U;
                app_stop_pwm(false);
                return;
            }
            const float degrees = (g_fixedPulse.holdMs == F06_FIXED_MAP_360_SELECTOR ||
                                  g_fixedPulse.holdMs == F06_FIXED_TURN_SELECTOR) ? f06_map_360_angle(elapsed) :
                                  g_fixedPulse.holdMs == F06_FIXED_MAP_240_SELECTOR ? f06_map_240_angle(elapsed) :
                                  g_fixedPulse.holdMs == F06_FIXED_ZERO_SELECTOR ? f06_fixed_zero_angle(elapsed) :
                                  g_fixedPulse.holdMs == 303U ? f06_closed_bidirectional_angle(elapsed) :
                                  g_fixedPulse.holdMs == 302U ? f06_bidirectional_angle(elapsed) :
                                  g_fixedPulse.holdMs == 301U ? (elapsed < 600U ? 90.0f : 150.0f) :
                                  g_fixedPulse.holdMs == 300U ? f06_long_sweep_angle(elapsed) :
                                  g_fixedPulse.holdMs == 400U ? f06_fixed_sweep_angle(elapsed) : 90.0f;
            const float sweepAngle = degrees * 0.01745329252f;
            targetSine = sinf(sweepAngle);
            targetCosine = cosf(sweepAngle);
        }
        service_motor_rotor_sample_t trace;
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        const uint32_t traceMs = encoderNow - g_f06StartMs;
        const bool captureTrace = g_f06RotorTrace && traceMs < APP_F06_ROTOR_TRACE_MS &&
                                  g_f06RotorTraceCount < APP_F06_ROTOR_TRACE_MS &&
                                  service_motor_read_rotor_sample(&trace);
        const uint16_t traceRaw = g_f06RotorLastRaw;
        const uint8_t noiseMode = g_f06NoiseMode;
        f06_noise_sample_t noiseRow = {0};
        const bool noiseWindow = noiseMode && traceMs < 200U && g_f06RotorTraceCount < 200U;
        bool captureNoise = false;
        float noiseSine = angleSine, noiseCosine = angleCosine;
        if (noiseWindow) {
            const uint32_t count = platform_adc_injected_snapshot(noiseRow.raw);
            captureNoise = count != g_f06NoiseAdcCount &&
                (noiseMode == 2U || service_motor_read_rotor_sample(&trace));
            g_f06NoiseAdcCount = count;
            if (captureNoise && noiseMode == 2U) g_f06SampleMs = encoderNow;
            if (captureNoise && noiseMode != 2U) {
                noiseSine = trace.sine;
                noiseCosine = trace.cosine;
            }
            noiseRow.flags = (platform_pwm_is_driver_enabled() ? 1U : 0U);
#ifndef F06_START_HOST_TEST
            noiseRow.flags |= (TIM1->BDTR & TIM_BDTR_MOE) ? 2U : 0U;
            noiseRow.flags |= (TIM1->CR1 & TIM_CR1_CEN) ? 4U : 0U;
            noiseRow.flags |= (TIM2->CR1 & TIM_CR1_CEN) ? 8U : 0U;
#endif
        }
#ifdef F06_Q_STEP_BENCH
        g_qStepEncoder = sample.raw;
        g_qStepEncoderCycles = sample.sampleCycles;
        g_qStepAngle = angle;
        g_qStepSpeed = outputSpeed;
        if (g_qStepPostActive && HAL_GetTick() - g_qStepPostStartMs > Q_STEP_POST_MS) {
            g_qStepPostActive = false;
        }
        if (g_qStepPostActive && g_f06QPostCount < Q_STEP_POST_CAPACITY &&
            sample.sampleCycles - g_f06QStoppedCycles < Q_STEP_POST_CYCLES) {
            g_f06QPost[g_f06QPostCount] = (f06_q_step_encoder_t){
                sample.sampleCycles, outputSpeed, sample.raw,
                (sample.valid ? 1U : 0U) | (sample.speedValid ? 2U : 0U)
            };
            ++g_f06QPostCount;
        }
#endif
        const bool traceDStep = app_f06_is_d_step(g_f06RotorIqMa);
        if (g_f06RotorTrace) g_f06RotorLastRaw = sample.raw;
        service_motor_set_angle(angleSine, angleCosine, outputAngle, outputSpeed, sample.valid,
                                sample.speedValid, sample.sampleCycles);
#ifndef F06_START_HOST_TEST
        if (g_t05Active && sample.valid && (int32_t)(sample.sampleCycles - g_t05StartCycles) >= 0) {
            ++g_t05Samples;
        }
#endif
        service_motor_set_bus(bus.voltageV, bus.state == SERVICE_BUS_VOLTAGE_NORMAL);
        if (g_f06TurnStarted && !g_f06TurnBlocked) {
            if (sample.valid) {
                g_f06TurnPosition += f06_turn_delta(g_f06TurnLastRaw, sample.raw);
                g_f06TurnLastRaw = sample.raw;
            }
            if (!sample.valid || f06_turn_outside(g_f06TurnPosition)) {
                g_f06TurnBlocked = true;
                if (sample.valid && g_f06Fixed && g_fixedPulse.sweepSequence &&
                    g_fixedPulse.holdMs == F06_FIXED_TURN_SELECTOR) {
                    g_f06StopReason = 15U;
                    app_stop_pwm(false);
                }
            }
        }
        if ((g_f06Align || g_f06Spin || g_f06Fixed || g_calActive || g_f06RotorPulse) && (!sample.valid || !sample.speedValid)) {
            if (!sample.valid && g_encoderFirstFault.reason == PLATFORM_ENCODER_OK) {
                g_encoderFirstFault = platform_encoder_last_read_diag();
            }
            g_f06StopReason = 7U;
            app_stop_f06_fault(sample.valid ? MOTOR_FAULT_SPEED_INVALID : MOTOR_FAULT_ENCODER_INVALID);
        } else if (g_f06RotorPulse) {
            const int32_t travel = f06_turn_delta(g_f06FixedOrigin, sample.raw);
            const int32_t travelLimit = traceDStep ? 2048 : APP_F06_ROTOR_TRAVEL_COUNTS;
            if (travel <= -travelLimit || travel >= travelLimit) {
                g_f06StopReason = 15U;
#ifdef F06_Q_STEP_BENCH
                app_stop_pwm(g_qStepActive);
#else
                app_stop_pwm(false);
#endif
#ifdef F06_Q_STEP_BENCH
            } else if (g_qStepActive) {
                if (!isfinite(angle) || !isfinite(outputSpeed)) {
                    g_f06StopReason = 7U;
                    app_stop_f06_fault(MOTOR_FAULT_ENCODER_INVALID);
                }
#endif
            } else if (noiseMode) {
                const float id = noiseMode == 4U ? f06_fixed_current(250U, traceMs) : 0.0f;
                service_motor_set_rotor_pulse_current(id, 0.0f);
            } else if (traceDStep) {
                const uint32_t elapsed = encoderNow - g_f06StartMs;
                float target = 0.5f;
#ifdef F06_FAST_TRACE_BENCH
                if (g_f06RotorIqMa == 6) target = 0.75f;
#endif
                const float id = elapsed < 50U ? 0.002f * elapsed : elapsed < 100U ? 0.1f : target;
                service_motor_set_rotor_pulse_current(id, 0.0f);
            } else {
                const uint16_t currentMa = g_f06RotorIqMa == 0 ? 500U :
                    (uint16_t)(g_f06RotorIqMa < 0 ? -g_f06RotorIqMa : g_f06RotorIqMa);
                const float amps = f06_fixed_current(currentMa, encoderNow - g_f06StartMs);
                service_motor_set_rotor_pulse_current(g_f06RotorIqMa == 0 ? amps : 0.0f,
                    g_f06RotorIqMa < 0 ? -amps : g_f06RotorIqMa > 0 ? amps : 0.0f);
            }
        } else if (g_calActive) {
            if (g_cal.result == CAL_COMPLETE) {
                g_calVerified = true;
                g_f06StopReason = 18U;
                app_stop_pwm(false);
            } else if (g_cal.result != CAL_RUNNING) {
                g_f06StopReason = 19U;
                app_stop_f06_fault(MOTOR_FAULT_ALIGN_REJECTED);
            } else {
                const float fraction = fminf(1.0f, (float)(encoderNow - g_cal.startMs) /
                                                     F06_FIXED_RAMP_MS);
                service_motor_set_vector_current(g_cal.amps * fraction, targetSine,
                                                 targetCosine, g_cal.target);
            }
        } else if (g_f06Fixed) {
            const uint32_t elapsed = encoderNow - g_f06StartMs;
            if (g_fixedPulse.sweepSequence && elapsed >= g_sweepNextMs && g_sweepCount < 600U) {
                g_sweepSamples[g_sweepCount++] = (elapsed << 14U) | sample.raw;
                g_sweepNextMs += 5U;
                if (g_sweepNextMs <= elapsed) g_sweepNextMs = elapsed + 5U;
            }
            if (!(g_fixedPulse.sweepSequence && (g_fixedPulse.holdMs == F06_FIXED_MAP_360_SELECTOR ||
                  g_fixedPulse.holdMs == F06_FIXED_TURN_SELECTOR ||
                  g_fixedPulse.holdMs == F06_FIXED_ZERO_SELECTOR)) &&
                f06_fixed_displaced(g_f06FixedOrigin, sample.raw,
                                    ENCODER_COUNTS_PER_TURN, g_fixedPulse.currentMa)) {
                g_f06StopReason = 15U;
                app_stop_pwm(false);
            } else if (!g_fixedPulse.sweepSequence && f06_fixed_hold_done(g_fixedPulse.holdMs, elapsed)) {
                g_f06StopReason = 14U;
                app_stop_pwm(false);
            } else {
                if (g_fixedPulse.sweepSequence) {
                    const float degrees = (g_fixedPulse.holdMs == F06_FIXED_MAP_360_SELECTOR ||
                                          g_fixedPulse.holdMs == F06_FIXED_TURN_SELECTOR) ? f06_map_360_angle(elapsed) :
                                          g_fixedPulse.holdMs == F06_FIXED_MAP_240_SELECTOR ? f06_map_240_angle(elapsed) :
                                          g_fixedPulse.holdMs == F06_FIXED_ZERO_SELECTOR ? f06_fixed_zero_angle(elapsed) :
                                          g_fixedPulse.holdMs == 303U ? f06_closed_bidirectional_angle(elapsed) :
                                          g_fixedPulse.holdMs == 302U ? f06_bidirectional_angle(elapsed) :
                                          g_fixedPulse.holdMs == 301U ? (elapsed < 600U ? 90.0f : 150.0f) :
                                          g_fixedPulse.holdMs == 300U ? f06_long_sweep_angle(elapsed) :
                                          g_fixedPulse.holdMs == 400U ? f06_fixed_sweep_angle(elapsed) : 90.0f;
                    g_fixedAngle = degrees * 0.01745329252f;
                    g_fixedSine = targetSine;
                    g_fixedCosine = targetCosine;
                }
                if (g_fixedPulse.stepSequence) {
                    const float angle = f06_fixed_step_angle(elapsed) * 0.01745329252f;
                    if (angle != g_fixedAngle) {
                        g_fixedAngle = angle;
                        g_fixedSine = sinf(angle);
                        g_fixedCosine = cosf(angle);
                    }
                }
                service_motor_set_vector_current(f06_fixed_current(g_fixedPulse.currentMa, elapsed),
                                                 g_fixedSine, g_fixedCosine, g_fixedAngle);
            }
        } else if (g_f06Align) {
            if (g_alignment.stage == F06_ALIGN_DONE) {
                app_stop_pwm(false);
                service_calibration_set_electrical_reference(g_alignment.referenceRawElectrical, 0.0f);
                g_f06StopReason = 8U;
            } else if (g_alignment.stage == F06_ALIGN_TIMED_OUT) {
                g_f06StopReason = 9U;
                app_stop_f06_fault(MOTOR_FAULT_ALIGN_TIMEOUT);
            } else if (g_alignment.stage == F06_ALIGN_REJECTED) {
                g_f06StopReason = 10U;
                app_stop_f06_fault(MOTOR_FAULT_ALIGN_REJECTED);
            } else {
                service_motor_set_vector_current(g_vectorCurrentA * g_alignment.currentFraction,
                                                 targetSine, targetCosine, 0.0f);
            }
        } else if (g_f06Spin) {
            if (spinResult == F06_SPIN_DONE) {
                g_f06StopReason = 11U;
                app_stop_pwm(false);
            } else if (spinResult == F06_SPIN_TIMEOUT) {
                g_f06StopReason = 12U;
                app_stop_f06_fault(MOTOR_FAULT_SPIN_TIMEOUT);
            } else if (spinResult == F06_SPIN_REVERSED) {
                g_f06StopReason = 13U;
                app_stop_f06_fault(MOTOR_FAULT_SPIN_REVERSED);
            } else if (g_f06VoltageSpin) {
                service_motor_set_vector_voltage(g_spinVoltageV * g_spin.currentFraction,
                                                 targetSine, targetCosine, g_spin.commandTravelRad);
            } else {
                service_motor_set_vector_current(g_vectorCurrentA * g_spin.currentFraction,
                                                 targetSine, targetCosine, g_spin.commandTravelRad);
            }
        }
        __set_PRIMASK(primask);
        if (captureTrace) {
            const float currentAlpha = (2.0f * trace.phaseA - trace.phaseB - trace.phaseC) / 3.0f;
            const float currentBeta = (trace.phaseB - trace.phaseC) * 0.57735026919f;
            const float voltageAlpha = (2.0f * trace.dutyA - trace.dutyB - trace.dutyC) * trace.busV / 3.0f;
            const float voltageBeta = (trace.dutyB - trace.dutyC) * trace.busV * 0.57735026919f;
            const f06_rotor_trace_sample_t record = {
                (uint16_t)traceMs, traceRaw, (int16_t)(trace.speedRadS * MOTOR_GEAR_RATIO * 1000.0f),
                (int16_t)lroundf((traceDStep ? trace.idTargetA : trace.iqTargetA) * 1000.0f),
                (int16_t)((currentAlpha * trace.cosine + currentBeta * trace.sine) * 1000.0f),
                (int16_t)((currentBeta * trace.cosine - currentAlpha * trace.sine) * 1000.0f),
                (int16_t)((voltageAlpha * trace.cosine + voltageBeta * trace.sine) * 1000.0f),
                (int16_t)((voltageBeta * trace.cosine - voltageAlpha * trace.sine) * 1000.0f),
                (uint16_t)(trace.busV * 1000.0f), (uint16_t)trace.executionCycles, trace.committedCount
            };
            g_f06RotorTraceSamples.rotor[g_f06RotorTraceCount] = record;
            ++g_f06RotorTraceCount;
        }
        if (captureNoise) {
            float amps[3];
            service_motor_convert_current(noiseRow.raw, amps);
            const float alpha = (2.0f * amps[0] - amps[1] - amps[2]) / 3.0f;
            const float beta = (amps[1] - amps[2]) * 0.57735026919f;
            noiseRow.ms = (uint16_t)traceMs;
            for (unsigned i = 0; i < 3; ++i) noiseRow.currentMa[i] = (int16_t)lroundf(amps[i] * 1000.0f);
            noiseRow.idMa = (int16_t)lroundf((alpha * noiseCosine + beta * noiseSine) * 1000.0f);
            noiseRow.iqMa = (int16_t)lroundf((beta * noiseCosine - alpha * noiseSine) * 1000.0f);
            if (noiseMode != 2U) {
                noiseRow.duty[0] = (uint16_t)lroundf(trace.dutyA * 10000.0f);
                noiseRow.duty[1] = (uint16_t)lroundf(trace.dutyB * 10000.0f);
                noiseRow.duty[2] = (uint16_t)lroundf(trace.dutyC * 10000.0f);
            }
            g_f06RotorTraceSamples.noise[g_f06RotorTraceCount++] = noiseRow;
        }
    }
    service_telemetry_poll(g_commandSequence, g_commandResult,
                           g_busFault != 0U ? g_busFault : g_f06StopReason,
                           g_commandReadback);

    platform_fdcan_frame_t frame;
    if (!platform_fdcan_receive(&frame)) {
        return;
    }

    service_command_t command;
    if (frame.length == SERVICE_COMMAND_BYTES && service_command_decode(frame.data, &command) &&
        command.opcode < 0x80U) {
        command.value = app_execute_command(command);
        command.opcode |= 0x80U;
        frame.id = APP_CAN_REPLY_ID;
        service_command_encode(frame.data, command);
        if (platform_fdcan_can_send()) {
            platform_fdcan_send(&frame);
        }
    } else if (frame.length == sizeof(APP_PWM_STOP_COMMAND) - 1U &&
        memcmp(frame.data, APP_PWM_STOP_COMMAND, sizeof(APP_PWM_STOP_COMMAND) - 1U) == 0) {
        app_stop_pwm(true);
    } else if (frame.length == sizeof(APP_PWM_START_COMMAND) - 1U &&
               memcmp(frame.data, APP_PWM_START_COMMAND, sizeof(APP_PWM_START_COMMAND) - 1U) == 0) {
        app_start_test_pwm();
    } else if (frame.length == APP_CAN_TEST_LENGTH && platform_fdcan_can_send()) {
        frame.id = APP_CAN_REPLY_ID;
        platform_fdcan_send(&frame);
    }
}
