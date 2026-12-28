/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_bus_voltage.h
 * @brief 声明母线电压采样、换算和保护判定接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef SERVICE_BUS_VOLTAGE_H
#define SERVICE_BUS_VOLTAGE_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 数据类型 ============================== */

typedef enum {
    SERVICE_BUS_VOLTAGE_UNAVAILABLE = 0,
    SERVICE_BUS_VOLTAGE_UNDERVOLTAGE,
    SERVICE_BUS_VOLTAGE_NORMAL,
    SERVICE_BUS_VOLTAGE_OVERVOLTAGE
} service_bus_voltage_state_t;

typedef struct {
    uint16_t raw;                      /**< 最近一次成功转换的原始计数。 */
    float voltageV;                    /**< 按板级标称值换算的母线电压，单位 V。 */
    service_bus_voltage_state_t state; /**< 包含采样是否过期的实时状态。 */
} service_bus_voltage_sample_t;

/* ============================ 对外接口 ============================== */

/**
 * @brief 主循环尝试更新母线采样，等待 ADC 规则转换窗口。
 * @param[in] nowMs 当前系统节拍，单位 ms。
 * @note 失败时保留上次成功读数和时间，读取快照时重新判断时效。
 */
void service_bus_voltage_poll(uint32_t nowMs);

/**
 * @brief 从主循环获取母线快照。
 * @param[in] nowMs 当前系统节拍，单位 ms。
 * @return 原始计数、换算结果及当前有效状态。
 */
service_bus_voltage_sample_t service_bus_voltage_get_sample(uint32_t nowMs);

/**
 * @brief 判断是否需要执行并锁存停机。
 * @param[in] state 当前母线状态。
 * @param[in] driverEnabled 预驱使能脚的回读状态。
 * @return 过压总是要求停机，欠压或采样失效在预驱使能时要求停机。
 */
bool service_bus_voltage_requires_shutdown(service_bus_voltage_state_t state, bool driverEnabled);

#endif /* SERVICE_BUS_VOLTAGE_H */
