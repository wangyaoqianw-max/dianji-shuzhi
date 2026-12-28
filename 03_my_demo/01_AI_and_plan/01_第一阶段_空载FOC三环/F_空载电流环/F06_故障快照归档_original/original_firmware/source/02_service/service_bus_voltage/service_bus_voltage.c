/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_bus_voltage.c
 * @brief 管理母线电压换算、数据时效和软件保护规则。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "service_bus_voltage.h"

#include "board_config.h"
#include "control_config.h"
#include "platform_adc.h"

/* ============================ 内部状态 ============================== */

static bool g_hasSample;
static uint32_t g_sampleMs;
static service_bus_voltage_sample_t g_sample;

/* ============================ 对外接口 ============================== */

void service_bus_voltage_poll(uint32_t nowMs)
{
    uint16_t raw;
    if ((g_hasSample && nowMs - g_sampleMs < CONTROL_VBUS_POLL_PERIOD_MS) ||
        !platform_adc_read_bus_raw(&raw)) {
        return;
    }

    g_sample.raw = raw;
    g_sample.voltageV = (float)raw * BOARD_VBUS_NOMINAL_V_PER_COUNT;
    g_sample.state = SERVICE_BUS_VOLTAGE_NORMAL;
    if (g_sample.voltageV >= CONTROL_VBUS_OVERVOLTAGE_V) {
        g_sample.state = SERVICE_BUS_VOLTAGE_OVERVOLTAGE;
    } else if (g_sample.voltageV <= CONTROL_VBUS_UNDERVOLTAGE_V) {
        g_sample.state = SERVICE_BUS_VOLTAGE_UNDERVOLTAGE;
    }
    g_sampleMs = nowMs;
    g_hasSample = true;
}

service_bus_voltage_sample_t service_bus_voltage_get_sample(uint32_t nowMs)
{
    service_bus_voltage_sample_t sample = g_sample;
    if (!g_hasSample || nowMs - g_sampleMs >= CONTROL_VBUS_MAX_SAMPLE_AGE_MS) {
        sample.state = SERVICE_BUS_VOLTAGE_UNAVAILABLE;
    }
    return sample;
}

bool service_bus_voltage_requires_shutdown(service_bus_voltage_state_t state, bool driverEnabled)
{
    return state == SERVICE_BUS_VOLTAGE_OVERVOLTAGE ||
           (driverEnabled && state != SERVICE_BUS_VOLTAGE_NORMAL);
}
