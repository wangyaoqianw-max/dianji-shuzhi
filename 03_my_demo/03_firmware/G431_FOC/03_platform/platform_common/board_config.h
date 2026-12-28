/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file board_config.h
 * @brief 定义树智 V3.0 板级时序和采样参数。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* 树智 V3.0 单轴板。TIM1 和 TIM2 使用同源 170 MHz 定时器时钟。 */
#define BOARD_TIMER_CLOCK_HZ             170000000U
#define BOARD_PWM_FREQUENCY_HZ           20000U
#define BOARD_CURRENT_SAMPLE_HZ          10000U
#define BOARD_PWM_DEADTIME_TICKS         33U  /* CKD=DIV1，DTG 线性区，约 194 ns */

#define BOARD_PWM_PERIOD_TICKS           (BOARD_TIMER_CLOCK_HZ / BOARD_PWM_FREQUENCY_HZ)
#define BOARD_PWM_HALF_PERIOD_TICKS      (BOARD_PWM_PERIOD_TICKS / 2U)
#define BOARD_SAMPLE_PERIOD_TICKS        (BOARD_TIMER_CLOCK_HZ / BOARD_CURRENT_SAMPLE_HZ)
#define BOARD_SAMPLE_TRIGGER_ADVANCE_TICKS 221U /* 峰顶前约 1.30 us */
#define BOARD_SAMPLE_TRIGGER_TICKS        (BOARD_PWM_HALF_PERIOD_TICKS - \
                                          BOARD_SAMPLE_TRIGGER_ADVANCE_TICKS)
#define BOARD_ADC_SAMPLE_TIME_CODE       4U   /* STM32G431 SMPR 编码，47.5 ADC 周期 */

/* V3.0 原理图，相电流采样。VREF+ 接 3V3，INA240A1 的 REF1/REF2 分别接地和 3V3。 */
#define BOARD_ADC_NOMINAL_VREF_V         3.3f
#define BOARD_ADC_RESOLUTION_BITS        12U
#define BOARD_CURRENT_SHUNT_OHM          0.005f  /* R46 / R47 / R48 */
#define BOARD_CURRENT_AMPLIFIER_GAIN     20.0f   /* U8 / U12 / U16，INA240A1DR */
#define BOARD_CURRENT_NOMINAL_A_PER_COUNT \
    (BOARD_ADC_NOMINAL_VREF_V / ((1UL << BOARD_ADC_RESOLUTION_BITS) * \
     BOARD_CURRENT_SHUNT_OHM * BOARD_CURRENT_AMPLIFIER_GAIN))

/* V3.0 原理图，VBUS_ADC 由 R36/R43 分压。 */
#define BOARD_VBUS_DIVIDER_HIGH_OHM       150000.0f
#define BOARD_VBUS_DIVIDER_LOW_OHM          8000.0f
#define BOARD_VBUS_NOMINAL_V_PER_COUNT \
    (BOARD_ADC_NOMINAL_VREF_V * (BOARD_VBUS_DIVIDER_HIGH_OHM + BOARD_VBUS_DIVIDER_LOW_OHM) / \
     (BOARD_VBUS_DIVIDER_LOW_OHM * (1UL << BOARD_ADC_RESOLUTION_BITS)))

/* D02 MCU 侧 PWM 测试。 */
#define BOARD_PWM_TEST_A_PERCENT         25U
#define BOARD_PWM_TEST_A_ALTERNATE_PERCENT 30U
#define BOARD_PWM_TEST_B_PERCENT         40U
#define BOARD_PWM_TEST_C_PERCENT         65U

#endif /* BOARD_CONFIG_H */
