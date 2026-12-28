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
#include "control_config.h"
#include "d02_pwm_capture.h"
#include "motor_config.h"
#include "platform_fdcan.h"
#include "platform_pwm.h"
#include "platform_uart.h"
#include "service_bus_voltage.h"
#include "service_calibration.h"
#include "service_calibration_store.h"
#include "service_command.h"
#include "service_encoder.h"
#include "service_motor.h"
#include "service_telemetry.h"

/* ============================ 内部状态 ============================== */

#define APP_CAN_REPLY_ID 0x322U
#define APP_CAN_TEST_LENGTH 12U
#define APP_UART_TEST_STOP 0x30U
#define APP_UART_F06_PULSE 0x17U
#define APP_UART_F06_ALIGN 0x18U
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
static volatile uint32_t g_f06StartMs;
static volatile uint32_t g_f06SampleMs;
static volatile uint32_t g_f06BusPollMs;
static volatile uint8_t g_f06StopReason;
static volatile bool g_f06Align;
static float g_alignCurrentA;
static float g_alignInitialRad;
static bool g_alignMoved;
static float g_alignMinRad;
static float g_alignMaxRad;
static float g_alignSinSum;
static float g_alignCosSum;
static uint32_t g_alignStableStartMs;
static uint32_t g_alignSamples;

static void app_stop_pwm(bool latch)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    platform_pwm_stop();
    g_f06Running = false;
    g_f06Align = false;
    service_motor_set_powered(false);
    service_calibration_abort_current();
    g_calibrationRunning = false;
    service_motor_set_command(0U, 0);
    g_controlTest = false;
    if (latch) {
        g_pwmStopLatched = true;
    }
    __set_PRIMASK(primask);
}

static void app_stop_f06_fault(service_motor_fault_t reason)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_f06Running) {
        service_motor_latch_fault(reason);
    }
    app_stop_pwm(true);
    __set_PRIMASK(primask);
}

static void app_start_test_pwm(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!g_pwmStopLatched && !g_driverFaultLatched && !g_calibrationRunning) {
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

static int32_t app_execute_command(service_command_t command)
{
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
    if (!g_pwmStopLatched && !g_driverFaultLatched && !g_calibrationRunning &&
        platform_pwm_start_test()) {
        g_controlTest = true;
        service_motor_set_command(command.opcode - 0x10U, command.value);
        result = 0;
    }
    __set_PRIMASK(primask);
    return result;
}

static int32_t app_execute_uart_command(service_command_t command)
{
    g_commandReadback = 0;
    if (command.opcode == APP_UART_F06_PULSE || command.opcode == APP_UART_F06_ALIGN) {
        const bool align = command.opcode == APP_UART_F06_ALIGN;
        if (command.value < (align ? 1 : 0) || command.value > CONTROL_F06_IQ_LIMIT_MA) {
            return -3;
        }
        const uint32_t now = HAL_GetTick();
        const service_bus_voltage_sample_t bus = service_bus_voltage_get_sample(now);
        const service_encoder_sample_t encoder = service_encoder_get_sample();
        const calibration_snapshot_t cal = service_calibration_get_snapshot();
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        bool ready = !g_controlTest && !g_calibrationRunning && !g_pwmStopLatched &&
                     !g_driverFaultLatched && g_busFault == 0U &&
                     bus.state == SERVICE_BUS_VOLTAGE_NORMAL &&
                     (align || cal.electricalReferenceValid) && encoder.valid && encoder.speedValid &&
                     service_motor_f06_feedback_ready() &&
                     (cal.state == CALIBRATION_CURRENT_DONE ||
                      service_calibration_store_get_state() == CALIBRATION_STORE_LOADED);
        for (uint8_t gain = 0U; gain < 4U; ++gain) {
            ready = ready && service_motor_read_gain(gain) > 0;
        }
        if (ready && platform_pwm_start_f06()) {
            service_motor_set_bus(bus.voltageV, true);
            service_motor_set_powered(true);
            service_motor_set_command(1U, align ? 0 : command.value);
            if (align) {
                service_calibration_invalidate_electrical_reference();
                g_alignCurrentA = (float)command.value * 0.001f;
                g_alignInitialRad = encoder.relativeRad;
                g_alignMoved = false;
                g_alignSamples = 0U;
                service_motor_set_alignment_current(0.0f);
            }
            g_f06Align = align;
            g_f06StartMs = now;
            g_f06SampleMs = now;
            g_f06BusPollMs = now;
            g_f06StopReason = 0U;
            g_controlTest = true;
            g_f06Running = true;
            __set_PRIMASK(primask);
            return 0;
        }
        __set_PRIMASK(primask);
        return -2;
    }
    if (command.opcode == APP_UART_TEST_STOP) {
        if (command.value != 0) {
            return -3;
        }
        app_stop_pwm(false);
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

void app_on_driver_fault(void)
{
    app_stop_f06_fault(MOTOR_FAULT_DRIVER);
    g_driverFaultLatched = true;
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
    if (g_f06Running) {
        if (now - g_f06BusPollMs >= CONTROL_VBUS_MAX_SAMPLE_AGE_MS) {
            g_f06StopReason = 5U;
            app_stop_f06_fault(MOTOR_FAULT_BUS_INVALID);
        } else if (now - g_f06SampleMs >= CONTROL_F06_SAMPLE_TIMEOUT_MS) {
            g_f06StopReason = 7U;
            app_stop_f06_fault(MOTOR_FAULT_SAMPLE_TIMEOUT);
        } else if (now - g_f06StartMs >=
                   (g_f06Align ? CONTROL_F06_ALIGN_TIMEOUT_MS : CONTROL_F06_PULSE_MS)) {
            const bool align = g_f06Align;
            g_f06StopReason = align ? 9U : 6U;
            if (align) {
                app_stop_f06_fault(MOTOR_FAULT_ALIGN_TIMEOUT);
            } else {
                app_stop_pwm(false);
            }
        }
    }
    __set_PRIMASK(primask);
    service_telemetry_on_tick();
}

void app_on_current_sample(const uint16_t raw[3])
{
    if (g_calibrationRunning && raw != NULL) {
        service_calibration_on_current_sample(raw);
    } else if (g_controlTest) {
        const bool committed = service_motor_on_sample(raw);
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

/* Called with interrupts masked after publishing a fresh encoder sample. */
static void app_update_alignment(service_encoder_sample_t sample, uint32_t now,
                                 float rawSine, float rawCosine)
{
    if (!sample.valid || !sample.speedValid) {
        g_f06StopReason = 7U;
        app_stop_f06_fault(sample.valid ? MOTOR_FAULT_SPEED_INVALID : MOTOR_FAULT_ENCODER_INVALID);
        return;
    }
    const uint32_t elapsed = now - g_f06StartMs;
    float fraction = (float)elapsed / CONTROL_F06_ALIGN_RAMP_MS;
    if (fraction > 1.0f) {
        fraction = 1.0f;
    }
    service_motor_set_alignment_current(g_alignCurrentA * fraction);
    g_alignMoved = g_alignMoved ||
                  fabsf(sample.relativeRad - g_alignInitialRad) >= CONTROL_F06_ALIGN_MIN_MOTION_RAD;
    if (fraction < 1.0f || !g_alignMoved) {
        return;
    }
    const float low = fminf(g_alignMinRad, sample.relativeRad);
    const float high = fmaxf(g_alignMaxRad, sample.relativeRad);
    if (g_alignSamples == 0U || high - low > CONTROL_F06_ALIGN_SPAN_RAD) {
        g_alignMinRad = sample.relativeRad;
        g_alignMaxRad = sample.relativeRad;
        g_alignStableStartMs = now;
        g_alignSamples = 0U;
        g_alignSinSum = 0.0f;
        g_alignCosSum = 0.0f;
    } else {
        g_alignMinRad = low;
        g_alignMaxRad = high;
    }
    g_alignSinSum += rawSine;
    g_alignCosSum += rawCosine;
    ++g_alignSamples;
    if (g_alignSamples >= 40U && now - g_alignStableStartMs >= CONTROL_F06_ALIGN_STABLE_MS) {
        app_stop_pwm(false);
        service_calibration_set_electrical_reference(atan2f(g_alignSinSum, g_alignCosSum), 0.0f);
        g_f06StopReason = 8U;
    }
}

void app_poll(void)
{
    static uint32_t lastEncoderMs;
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
        app_stop_f06_fault(reason);
    }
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
    if (now != lastEncoderMs) {
        lastEncoderMs = now;
        service_encoder_poll();
        const service_encoder_sample_t sample = service_encoder_get_sample();
        const calibration_snapshot_t calibration = service_calibration_get_snapshot();
        const float angle = g_f06Align ? sample.electricalRad :
                            service_calibration_apply_electrical(sample.electricalRad);
        const float angleSine = sinf(angle);
        const float angleCosine = cosf(angle);
        const float outputAngle = service_calibration_apply_mechanical(sample.relativeRad) /
                                  MOTOR_GEAR_RATIO;
        const float outputSpeed = (float)calibration.direction * sample.speedRadS / MOTOR_GEAR_RATIO;
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        service_motor_set_angle(angleSine, angleCosine, outputAngle, outputSpeed, sample.valid,
                                sample.speedValid, sample.sampleCycles);
        service_motor_set_bus(bus.voltageV, bus.state == SERVICE_BUS_VOLTAGE_NORMAL);
        if (g_f06Align) {
            app_update_alignment(sample, now, angleSine, angleCosine);
        }
        __set_PRIMASK(primask);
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
