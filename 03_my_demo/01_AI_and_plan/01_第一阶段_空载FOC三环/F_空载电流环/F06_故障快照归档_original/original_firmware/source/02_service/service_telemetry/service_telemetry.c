/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_telemetry.c
 * @brief 发布 ADC 原始计数、D02 比较时序和 D04 三相电流。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "service_telemetry.h"

#include "d02_pwm_capture.h"
#include "justfloat.h"
#include "service_encoder.h"
#include "platform_adc.h"
#include "service_bus_voltage.h"
#include "service_calibration.h"
#include "service_calibration_store.h"
#include "service_motor.h"
#include "telemetry_tx.h"
#include "telemetry_tx_g431.h"

/* ============================ 内部状态 ============================== */

#define SERVICE_TELEMETRY_SAMPLE_DIVIDER 25U
#define SERVICE_PHASE_CURRENT_COUNT 3U
#define SERVICE_PHASE_CURRENT_FIRST_CHANNEL (PLATFORM_ADC_RAW_CHANNEL_COUNT + \
                                            D02_TIMING_CHANNEL_COUNT)
#define SERVICE_ENCODER_FIRST_CHANNEL (SERVICE_PHASE_CURRENT_FIRST_CHANNEL + \
                                       SERVICE_PHASE_CURRENT_COUNT)
#define SERVICE_ENCODER_CHANNEL_COUNT 6U
#define SERVICE_MOTOR_FIRST_CHANNEL (SERVICE_ENCODER_FIRST_CHANNEL + \
                                     SERVICE_ENCODER_CHANNEL_COUNT)
#define SERVICE_COMMAND_FIRST_CHANNEL (SERVICE_MOTOR_FIRST_CHANNEL + \
                                       SERVICE_MOTOR_STATUS_CHANNELS)
#define SERVICE_BUS_FIRST_CHANNEL (SERVICE_COMMAND_FIRST_CHANNEL + 2U)
#define SERVICE_CALIBRATION_FIRST_CHANNEL (SERVICE_BUS_FIRST_CHANNEL + 4U)
#define SERVICE_DIAGNOSTIC_FIRST_CHANNEL (SERVICE_CALIBRATION_FIRST_CHANNEL + 12U)
#define SERVICE_READBACK_CHANNEL (SERVICE_DIAGNOSTIC_FIRST_CHANNEL + \
                                  SERVICE_MOTOR_DIAGNOSTIC_CHANNELS + 2U)
#define SERVICE_FAULT_FIRST_CHANNEL (SERVICE_READBACK_CHANNEL + 1U)
#define SERVICE_JUSTFLOAT_CHANNEL_COUNT (SERVICE_FAULT_FIRST_CHANNEL + SERVICE_MOTOR_FAULT_CHANNELS)
#define SERVICE_JUSTFLOAT_FRAME_BYTES (4U * (SERVICE_JUSTFLOAT_CHANNEL_COUNT + 1U))

static uint8_t g_justfloatFrame[SERVICE_JUSTFLOAT_FRAME_BYTES];
static float g_pendingValues[SERVICE_JUSTFLOAT_CHANNEL_COUNT];
static float g_workingValues[SERVICE_JUSTFLOAT_CHANNEL_COUNT];
static telemetry_tx_t g_telemetry;
static volatile uint32_t g_tickCount;
static volatile uint32_t g_publishCount;
static bool g_isTelemetryReady;

/* ============================ 对外接口 ============================== */

bool service_telemetry_init(void)
{
    const telemetry_tx_config_t config = {
        .userContext = &g_telemetry,
        .encode = justfloat_encode,
        .start = telemetry_tx_g431_start,
        .enterCritical = telemetry_tx_g431_enter_critical,
        .exitCritical = telemetry_tx_g431_exit_critical,
        .pendingValues = g_pendingValues,
        .workingValues = g_workingValues,
        .channelCount = SERVICE_JUSTFLOAT_CHANNEL_COUNT,
        .frame = g_justfloatFrame,
        .frameCapacity = sizeof(g_justfloatFrame),
    };

    g_isTelemetryReady = telemetry_tx_init(&g_telemetry, &config);
    return g_isTelemetryReady;
}

void service_telemetry_on_tick(void)
{
    ++g_tickCount;
}

void service_telemetry_poll(float commandSequence, float commandResult, uint8_t busFault,
                            int32_t commandReadback)
{
    static uint32_t lastSampleTick;
    const uint32_t tick = g_tickCount;
    if (g_isTelemetryReady && tick - lastSampleTick >= SERVICE_TELEMETRY_SAMPLE_DIVIDER) {
        uint16_t raw[PLATFORM_ADC_RAW_CHANNEL_COUNT];
        if (platform_adc_read_raw(raw)) {
            lastSampleTick = tick;
            float values[SERVICE_JUSTFLOAT_CHANNEL_COUNT];
            uint32_t timing[D02_TIMING_CHANNEL_COUNT];
            d02_pwm_read_timing(timing);
            for (uint32_t i = 0U; i < PLATFORM_ADC_RAW_CHANNEL_COUNT; ++i) {
                values[i] = (float)raw[i];
            }
            for (uint32_t i = 0U; i < D02_TIMING_CHANNEL_COUNT; ++i) {
                values[PLATFORM_ADC_RAW_CHANNEL_COUNT + i] = (float)timing[i];
            }
            service_motor_convert_current(raw, &values[SERVICE_PHASE_CURRENT_FIRST_CHANNEL]);
            const service_encoder_sample_t encoder = service_encoder_get_sample();
            values[SERVICE_ENCODER_FIRST_CHANNEL] = (float)encoder.raw;
            values[SERVICE_ENCODER_FIRST_CHANNEL + 1U] = encoder.valid ? 1.0f : 0.0f;
            values[SERVICE_ENCODER_FIRST_CHANNEL + 2U] = (float)encoder.status;
            values[SERVICE_ENCODER_FIRST_CHANNEL + 3U] = encoder.mechanicalRad;
            values[SERVICE_ENCODER_FIRST_CHANNEL + 4U] = encoder.relativeRad;
            values[SERVICE_ENCODER_FIRST_CHANNEL + 5U] = encoder.electricalRad;
            const uintptr_t irqState = telemetry_tx_g431_enter_critical(NULL);
            service_motor_read_status(&values[SERVICE_MOTOR_FIRST_CHANNEL]);
            service_motor_read_diagnostics(&values[SERVICE_DIAGNOSTIC_FIRST_CHANNEL]);
            service_motor_read_fault(&values[SERVICE_FAULT_FIRST_CHANNEL]);
            const calibration_snapshot_t calibration = service_calibration_get_snapshot();
            telemetry_tx_g431_exit_critical(NULL, irqState);
            values[SERVICE_COMMAND_FIRST_CHANNEL] = commandSequence;
            values[SERVICE_COMMAND_FIRST_CHANNEL + 1U] = commandResult;
            const service_bus_voltage_sample_t bus = service_bus_voltage_get_sample(tick);
            values[SERVICE_BUS_FIRST_CHANNEL] = (float)bus.raw;
            values[SERVICE_BUS_FIRST_CHANNEL + 1U] = bus.voltageV;
            values[SERVICE_BUS_FIRST_CHANNEL + 2U] = (float)bus.state;
            values[SERVICE_BUS_FIRST_CHANNEL + 3U] = (float)busFault;
            float *const cal = &values[SERVICE_CALIBRATION_FIRST_CHANNEL];
            cal[0] = (float)calibration.state;
            cal[1] = (float)calibration.sampleCount;
            cal[2] = (float)calibration.offset[0];
            cal[3] = (float)calibration.offset[1];
            cal[4] = (float)calibration.offset[2];
            cal[5] = (float)calibration.direction;
            cal[6] = calibration.mechanicalZeroRad;
            cal[7] = calibration.electricalOffsetRad;
            cal[8] = (calibration.mechanicalZeroValid ? 1.0f : 0.0f) +
                     (calibration.electricalReferenceValid ? 2.0f : 0.0f);
            cal[9] = service_calibration_apply_mechanical(encoder.relativeRad);
            cal[10] = service_calibration_apply_electrical(encoder.electricalRad);
            cal[11] = (float)service_calibration_store_get_state();
            values[SERVICE_DIAGNOSTIC_FIRST_CHANNEL + SERVICE_MOTOR_DIAGNOSTIC_CHANNELS] =
                encoder.speedRadS;
            values[SERVICE_DIAGNOSTIC_FIRST_CHANNEL + SERVICE_MOTOR_DIAGNOSTIC_CHANNELS + 1U] =
                encoder.speedValid ? 1.0f : 0.0f;
            values[SERVICE_READBACK_CHANNEL] = (float)commandReadback;
            telemetry_tx_publish(&g_telemetry, values);
            ++g_publishCount;
        }
    }
    telemetry_tx_process(&g_telemetry);
}
