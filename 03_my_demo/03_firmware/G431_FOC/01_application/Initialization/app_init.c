/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file app_init.c
 * @brief 按依赖顺序启动应用通信和遥测模块。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "app_init.h"

#include "app.h"
#include "d02_pwm_capture.h"
#include "platform_adc.h"
#include "platform_fdcan.h"
#include "platform_encoder.h"
#include "platform_time.h"
#include "service_calibration.h"
#include "service_calibration_store.h"
#include "service_motor.h"
#include "service_telemetry.h"

/* ============================ 内部常量 ============================== */

#define APP_CAN_REQUEST_ID 0x321U

/* ============================ 对外接口 ============================== */

bool app_init(void)
{
    platform_time_init_cycles();
    uint16_t currentOffsets[3];
    if (service_calibration_store_load(currentOffsets) &&
        service_calibration_set_current_offsets(currentOffsets)) {
        service_motor_set_current_offsets(currentOffsets);
    }
    platform_spi_encoder_init();
    platform_encoder_init(platform_spi_encoder_start16);
    d02_pwm_capture_init();
    platform_adc_set_sample_callback(app_on_current_sample);
    return platform_adc_init() && platform_fdcan_start(APP_CAN_REQUEST_ID) &&
           service_telemetry_init();
}
