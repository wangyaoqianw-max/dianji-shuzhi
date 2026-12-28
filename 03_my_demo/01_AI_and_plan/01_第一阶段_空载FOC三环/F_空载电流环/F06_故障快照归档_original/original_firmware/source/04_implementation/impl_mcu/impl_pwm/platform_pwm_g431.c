/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_pwm_g431.c
 * @brief 实现 TIM1 PWM、TIM2 采样同步与占空比预装载。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#include "platform_pwm.h"

#include "board_config.h"
#include "main.h"

#define PWM_OUTPUT_ENABLE_MASK (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
                                    TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                                    TIM_CCER_CC3E | TIM_CCER_CC3NE)

void platform_pwm_init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    /* 中心对齐模式 2，输出比较标志只在向上计数时置位。 */
    TIM1->CR1 = TIM_CR1_CMS_1 | TIM_CR1_ARPE;
    TIM1->PSC = 0U;
    TIM1->ARR = BOARD_PWM_HALF_PERIOD_TICKS;
    TIM1->RCR = 1U;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3PE;
    TIM1->CCR1 = BOARD_PWM_HALF_PERIOD_TICKS * BOARD_PWM_TEST_A_PERCENT / 100U;
    TIM1->CCR2 = BOARD_PWM_HALF_PERIOD_TICKS * BOARD_PWM_TEST_B_PERCENT / 100U;
    TIM1->CCR3 = BOARD_PWM_HALF_PERIOD_TICKS * BOARD_PWM_TEST_C_PERCENT / 100U;
    TIM1->BDTR = BOARD_PWM_DEADTIME_TICKS << TIM_BDTR_DTG_Pos;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0U;
    /* 谷底更新传输 PWM 预装载，并通过 TRGO 启动 TIM2。 */
    TIM1->CR2 = TIM_CR2_MMS_1;

    TIM2->PSC = 0U;
    TIM2->ARR = BOARD_SAMPLE_PERIOD_TICKS - 1U;
    TIM2->CCR1 = BOARD_SAMPLE_TRIGGER_TICKS;
    /* PWM2 的 OC1REF 在首个同步谷底后约 23.7 us 上升。 */
    TIM2->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CR2 = TIM_CR2_MMS_2;
    /* TS=ITR0，Trigger mode 只启动计数，后续谷底不复位 TIM2。 */
    TIM2->SMCR = TIM_SMCR_SMS_2 | TIM_SMCR_SMS_1;

    GPIO_InitTypeDef pwmPin = {0};
    pwmPin.Pin = GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    pwmPin.Mode = GPIO_MODE_AF_PP;
    pwmPin.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA, &pwmPin);
    pwmPin.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &pwmPin);
}

bool platform_pwm_start_test(void)
{
    if ((GPIOB->IDR & DRV_NSLEEP_OC_EN_Pin) != 0U ||
        (GPIOB->IDR & DRV_NFAULT_Pin) == 0U ||
        __HAL_GPIO_EXTI_GET_IT(DRV_NFAULT_Pin) != 0U) {
        return false;
    }

    if ((TIM1->CR1 & TIM_CR1_CEN) == 0U) {
        /* 停过的计数器从谷底重新同步，软件 UG 期间先断开 TIM2 触发。 */
        TIM2->SMCR = 0U;
        TIM2->CNT = 0U;
        TIM1->CR1 = 0U;
        TIM1->CNT = 0U;
        TIM1->CR1 = TIM_CR1_CMS_1 | TIM_CR1_ARPE;
        TIM1->EGR = TIM_EGR_UG;
        TIM1->SR = 0U;
        TIM2->SMCR = TIM_SMCR_SMS_2 | TIM_SMCR_SMS_1;
    }

    SET_BIT(TIM1->CCER, PWM_OUTPUT_ENABLE_MASK);
    SET_BIT(TIM1->CR1, TIM_CR1_CEN);
    if ((GPIOB->IDR & DRV_NFAULT_Pin) == 0U ||
        __HAL_GPIO_EXTI_GET_IT(DRV_NFAULT_Pin) != 0U) {
        platform_pwm_stop();
        return false;
    }
    SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    return true;
}

bool platform_pwm_start_f06(void)
{
    if (!platform_pwm_is_stopped()) {
        return false;
    }
    TIM1->CCR1 = BOARD_PWM_HALF_PERIOD_TICKS / 2U;
    TIM1->CCR2 = BOARD_PWM_HALF_PERIOD_TICKS / 2U;
    TIM1->CCR3 = BOARD_PWM_HALF_PERIOD_TICKS / 2U;
    if (!platform_pwm_start_test()) {
        return false;
    }
    HAL_GPIO_WritePin(DRV_NSLEEP_OC_EN_GPIO_Port, DRV_NSLEEP_OC_EN_Pin, GPIO_PIN_SET);
    return true;
}

void platform_pwm_stop(void)
{
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    HAL_GPIO_WritePin(DRV_NSLEEP_OC_EN_GPIO_Port, DRV_NSLEEP_OC_EN_Pin, GPIO_PIN_RESET);
    CLEAR_BIT(TIM1->CCER, PWM_OUTPUT_ENABLE_MASK);
    CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
    TIM2->SMCR = 0U;
    CLEAR_BIT(TIM2->CR1, TIM_CR1_CEN);
}

bool platform_pwm_is_test_running(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0U &&
           !platform_pwm_is_driver_enabled();
}

bool platform_pwm_is_stopped(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) == 0U &&
           (TIM1->CR1 & TIM_CR1_CEN) == 0U &&
           (TIM2->CR1 & TIM_CR1_CEN) == 0U &&
           !platform_pwm_is_driver_enabled();
}

bool platform_pwm_is_driver_enabled(void)
{
    return HAL_GPIO_ReadPin(DRV_NSLEEP_OC_EN_GPIO_Port, DRV_NSLEEP_OC_EN_Pin) == GPIO_PIN_SET;
}

platform_pwm_commit_result_t platform_pwm_stage_duty(float dutyA, float dutyB, float dutyC)
{
    if (!(dutyA >= 0.0f && dutyA <= 1.0f &&
          dutyB >= 0.0f && dutyB <= 1.0f &&
          dutyC >= 0.0f && dutyC <= 1.0f)) {
        return PLATFORM_PWM_COMMIT_INVALID;
    }

    const uint32_t compareA = (uint32_t)(dutyA * BOARD_PWM_HALF_PERIOD_TICKS);
    const uint32_t compareB = (uint32_t)(dutyB * BOARD_PWM_HALF_PERIOD_TICKS);
    const uint32_t compareC = (uint32_t)(dutyC * BOARD_PWM_HALF_PERIOD_TICKS);
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U ||
        (GPIOB->IDR & DRV_NFAULT_Pin) == 0U ||
        __HAL_GPIO_EXTI_GET_IT(DRV_NFAULT_Pin) != 0U) {
        __set_PRIMASK(primask);
        return PLATFORM_PWM_COMMIT_DISABLED;
    }
    const uint32_t phase = TIM2->CNT;
    /* 三相 CCR 必须赶在采样后的第一个 TIM1 谷底前写完。 */
    if (phase < BOARD_SAMPLE_TRIGGER_TICKS || phase >= BOARD_PWM_PERIOD_TICKS - 100U) {
        __set_PRIMASK(primask);
        return PLATFORM_PWM_COMMIT_LATE;
    }

    TIM1->CCR1 = compareA;
    TIM1->CCR2 = compareB;
    TIM1->CCR3 = compareC;
    __set_PRIMASK(primask);
    return PLATFORM_PWM_COMMIT_OK;
}
