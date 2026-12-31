/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_adc.h
 * @brief 声明 ADC 采样初始化和温度读取接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_ADC_H
#define PLATFORM_ADC_H

#include <stdbool.h>
#include <stdint.h>

#define PLATFORM_ADC_RAW_CHANNEL_COUNT 6U
/**
 * @brief 注入组完整采样后在 ADC 中断中通知调用者。
 * @param[in] raw A、B、C 相原始计数，缓冲区仅在回调期间有效。注入组不完整时为空。
 */
typedef void (*platform_adc_sample_callback_t)(const uint16_t raw[3]);

/** @brief 校准并配置规则组及注入组，成功返回 true。 */
bool platform_adc_init(void);

/** @brief 启动采样前注册回调，传入空指针时只保留采样。 */
void platform_adc_set_sample_callback(platform_adc_sample_callback_t callback);

/**
 * @brief 主循环读取六路 ADC 原始计数。
 * @param[out] values A、B、C 相电流，板载温度、电机温度、母线电压。
 * @return 完整读到六路时返回 true，返回 false 时调用者应丢弃本帧。
 */
bool platform_adc_read_raw(uint16_t values[PLATFORM_ADC_RAW_CHANNEL_COUNT]);

/**
 * @brief 主循环读取 ADC2_IN13 母线通道。
 * @param[out] raw 原始计数。触发窗口外或转换失败时保持旧值。
 * @return 本次转换成功时返回 true。
 */
uint32_t platform_adc_injected_snapshot(uint16_t raw[3]);
bool platform_adc_read_bus_raw(uint16_t *raw);

#endif /* PLATFORM_ADC_H */
