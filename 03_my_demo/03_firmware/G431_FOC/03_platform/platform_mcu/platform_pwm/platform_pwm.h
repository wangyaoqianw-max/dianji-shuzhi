/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_pwm.h
 * @brief 声明 FOC 三相 PWM 接口和占空比提交入口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_PWM_H
#define PLATFORM_PWM_H

/* ============================ 头文件依赖 ============================ */

#include <stdint.h>

#include <stdbool.h>

/** @brief 配置 TIM1/TIM2 同步时基和 MCU 侧 PWM 引脚，保持输出关闭。 */
void platform_pwm_init(void);

/* S 组独占 TIM2 和六根桥臂输入，完成后仅复位恢复正常用途。 */
bool platform_sleep_probe_start(void);
void platform_sleep_probe_poll(void);
uint32_t platform_sleep_probe_read(unsigned field);

/** @brief CAL00-P 专用永久 PWM 锁定并把六路桥臂输入钳为 GPIO 低。 */
bool platform_pwm_cal00p_lock_inputs(void);
/** @brief 仅在 CAL00-P 已锁定且六路输入持续为低时改变 nSLEEP。 */
bool platform_pwm_cal00p_set_driver_awake(bool awake);

/** @brief 预驱禁能且无故障时开启 MCU 侧 PWM。调用方须在临界区内执行。 */
bool platform_pwm_start_test(void);
bool platform_pwm_start_f06(void);
bool platform_pwm_start_adc_only(void);
uint32_t platform_pwm_start_failure(void);

/** @brief 关闭 PWM 主输出、预驱和两路定时器。调用方须在临界区内执行。 */
void platform_pwm_stop(void);

typedef struct {
    uint32_t ms, cycles, flags;
} pwm_stop_sample_t;

pwm_stop_sample_t platform_pwm_sample(void);
bool platform_pwm_take_fault_pending_before_sleep(void);
void platform_pwm_stop_traced(volatile pwm_stop_sample_t *samples);

/** @brief 判断 MCU 侧 PWM 正在运行且预驱使能脚仍低。 */
bool platform_pwm_is_test_running(void);

/** @brief 检查 PWM 主输出、预驱及两个定时器是否均已停止。 */
bool platform_pwm_is_stopped(void);

/** @brief 回读预驱使能脚，高电平时返回 true。 */
bool platform_pwm_is_driver_enabled(void);

/**
 * @brief 在同步采样后的写入窗口内提交三相预装载比较值。
 * @param[in] dutyA A 相占空比，0 至 1。
 * @param[in] dutyB B 相占空比，0 至 1。
 * @param[in] dutyC C 相占空比，0 至 1。
 * @return 三相均已写入时返回 true，参数或时序不符合时保持旧值。
 */
typedef enum {
    PLATFORM_PWM_COMMIT_OK = 0,
    PLATFORM_PWM_COMMIT_INVALID,
    PLATFORM_PWM_COMMIT_LATE,
    PLATFORM_PWM_COMMIT_DISABLED
} platform_pwm_commit_result_t;

/**
 * @brief 提交三相归一化占空比，成功时在下一个谷底生效。
 * @param[in] dutyA A 相占空比，范围 0 至 1。
 * @param[in] dutyB B 相占空比，范围 0 至 1。
 * @param[in] dutyC C 相占空比，范围 0 至 1。
 * @return 提交结果，失败时不覆盖原比较值。
 */
platform_pwm_commit_result_t platform_pwm_stage_duty(float dutyA, float dutyB, float dutyC);

#endif /* PLATFORM_PWM_H */
