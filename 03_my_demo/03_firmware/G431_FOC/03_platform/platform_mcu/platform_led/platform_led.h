/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_led.h
 * @brief 声明状态 LED 接口表和默认 LED 操作入口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_LED_H
#define PLATFORM_LED_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 公共类型 ============================== */

typedef enum {
    PLATFORM_LED_1 = 0,
    PLATFORM_LED_COUNT,
} platform_led_id_t;

typedef enum {
    PLATFORM_LED_OFF = 0,
    PLATFORM_LED_ON,
} platform_led_state_t;

typedef struct {
    /** @brief 初始化 LED。 */
    void (*init)(void);

    /**
     * @brief 设置指定 LED 的逻辑状态。
     * @param[in] led LED 编号。
     * @param[in] state 目标逻辑状态。
     */
    void (*set_state)(platform_led_id_t led, platform_led_state_t state);

    /**
     * @brief 翻转指定 LED 的逻辑状态。
     * @param[in] led LED 编号。
     */
    void (*toggle)(platform_led_id_t led);
} platform_led_interface_t;

/* ============================ 对外接口 ============================== */

/**
 * @brief 获取 LED 接口实例。
 * @return LED 接口指针。
 */
const platform_led_interface_t *platform_led_get_interface(void);

/** @brief 点亮默认 LED。 */
void platform_led_on(void);

/** @brief 熄灭默认 LED。 */
void platform_led_off(void);

/** @brief 翻转默认 LED 的逻辑状态。 */
void platform_led_toggle(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_LED_H */
