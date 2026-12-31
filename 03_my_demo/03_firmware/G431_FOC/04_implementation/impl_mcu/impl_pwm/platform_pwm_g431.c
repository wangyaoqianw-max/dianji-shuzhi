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

static bool g_cal00pLock;
static volatile bool g_faultPendingBeforeSleep;

bool platform_pwm_take_fault_pending_before_sleep(void)
{
    const bool pending = g_faultPendingBeforeSleep;
    g_faultPendingBeforeSleep = false;
    return pending;
}

static void pwm_enter_driver_sleep(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* Keep the hardware pending bit for the EXTI handler. */
    if ((GPIOB->IDR & DRV_NSLEEP_OC_EN_Pin) &&
        __HAL_GPIO_EXTI_GET_IT(DRV_NFAULT_Pin)) {
        g_faultPendingBeforeSleep = true;
    }
    HAL_GPIO_WritePin(DRV_NSLEEP_OC_EN_GPIO_Port, DRV_NSLEEP_OC_EN_Pin, GPIO_PIN_RESET);
    __set_PRIMASK(primask);
}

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

static uint32_t g_startFailure;

uint32_t platform_pwm_start_failure(void)
{
    return g_startFailure;
}

static uint32_t pwm_driver_blockers(void)
{
    const uint32_t pins = GPIOB->IDR;
    return ((pins & DRV_NSLEEP_OC_EN_Pin) ? 1U : 0U) |
           ((pins & DRV_NFAULT_Pin) ? 0U : 2U) |
           (__HAL_GPIO_EXTI_GET_IT(DRV_NFAULT_Pin) ? 4U : 0U);
}

/* S 组：TIM2_CH3 单脉冲驱动 PB10，TIM1 始终关闭。 */
#define PROBE_A (GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10)
#define PROBE_B (GPIO_PIN_0 | GPIO_PIN_1)
static volatile uint32_t probeState; /* 0 未用，1 已启动，2 定时结束，3 拒绝，4 中止 */
static uint32_t probeCycles;
static volatile uint32_t probeEvidence;

static bool probe_clamped(void)
{
    return ((GPIOA->MODER >> 14) & 0xffU) == 0x55U &&
           (GPIOB->MODER & 15U) == 5U &&
           !((GPIOA->IDR | GPIOA->ODR | GPIOA->OTYPER) & PROBE_A) &&
           !((GPIOB->IDR | GPIOB->ODR | GPIOB->OTYPER) & PROBE_B) &&
           !(TIM1->BDTR & TIM_BDTR_MOE) && !(TIM1->CR1 & TIM_CR1_CEN) &&
           !(TIM1->CCER & PWM_OUTPUT_ENABLE_MASK);
}

static void probe_disconnect(void)
{
    /* 先切回预装低电平的 GPIO，直接停计数可能让 PWM2 保持高。 */
    GPIOB->BSRR = (uint32_t)DRV_NSLEEP_OC_EN_Pin << 16U;
    MODIFY_REG(GPIOB->MODER, GPIO_MODER_MODE10, GPIO_MODER_MODE10_0);
    TIM2->CCER = 0U;
    TIM2->CR1 = 0U;
}

bool platform_sleep_probe_start(void)
{
    if (probeState || !platform_pwm_is_stopped() || pwm_driver_blockers() ||
        (TIM1->CCER & PWM_OUTPUT_ENABLE_MASK) ||
        (GPIOB->MODER & GPIO_MODER_MODE10) != GPIO_MODER_MODE10_0 ||
        ((GPIOB->ODR | GPIOB->OTYPER) & DRV_NSLEEP_OC_EN_Pin) ||
        (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_TIM2_STOP)) return false;

    probeState = 3U;
    GPIOA->BSRR = (uint32_t)PROBE_A << 16U;
    GPIOB->BSRR = (uint32_t)PROBE_B << 16U;
    MODIFY_REG(GPIOA->MODER, 0xffU << 14, 0x55U << 14);
    MODIFY_REG(GPIOB->MODER, 15U, 5U);
    if (!probe_clamped() || pwm_driver_blockers()) return false;

    /* 禁止从模式，TRGO 取强制无效的 OC1REF，避免触发注入 ADC。 */
    TIM2->SMCR = 0U;
    TIM2->DIER = 0U;
    TIM2->CCER = 0U;
    TIM2->CR1 = TIM_CR1_OPM;
    TIM2->CCMR1 = TIM_CCMR1_OC1M_2;
    TIM2->CR2 = TIM_CR2_MMS_2;
    TIM2->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_0;
    TIM2->PSC = BOARD_TIMER_CLOCK_HZ / 1000000U - 1U;
    TIM2->ARR = 599U;
    TIM2->CCR3 = 100U;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CCER = TIM_CCER_CC3E;
    MODIFY_REG(GPIOB->AFR[1], 15U << 8, 1U << 8);
    MODIFY_REG(GPIOB->MODER, GPIO_MODER_MODE10, GPIO_MODER_MODE10_1);
    if (!probe_clamped() || pwm_driver_blockers() || TIM2->CNT != 0U ||
        TIM2->CR1 != TIM_CR1_OPM || TIM2->CCER != TIM_CCER_CC3E ||
        (GPIOB->MODER & GPIO_MODER_MODE10) != GPIO_MODER_MODE10_1 ||
        ((GPIOB->AFR[1] >> 8) & 15U) != 1U) {
        probe_disconnect();
        return false;
    }
    probeState = 1U;
    probeCycles = DWT->CYCCNT;
    SET_BIT(TIM2->CR1, TIM_CR1_CEN);
    return true;
}

void platform_sleep_probe_poll(void)
{
    if (probeState != 1U) return;
    const uint32_t elapsed = DWT->CYCCNT - probeCycles;
    if (platform_pwm_is_driver_enabled()) probeEvidence |= 1U;
    const bool ended = !(TIM2->CR1 & TIM_CR1_CEN);
    const bool valid = probe_clamped() && (GPIOB->IDR & DRV_NFAULT_Pin) &&
                       !__HAL_GPIO_EXTI_GET_IT(DRV_NFAULT_Pin);
    if (!ended && valid && elapsed < BOARD_TIMER_CLOCK_HZ / 1000U) return;
    const uint32_t sr = TIM2->SR;
    if (sr & TIM_SR_CC3IF) probeEvidence |= 2U;
    if (sr & TIM_SR_UIF) probeEvidence |= 4U;
    const bool ok = valid && ended && !platform_pwm_is_driver_enabled() &&
                    (probeEvidence & 6U) == 6U;
    probe_disconnect();
    probeState = ok ? 2U : 4U;
}

uint32_t platform_sleep_probe_read(unsigned field)
{
    if (field == 0U) return probeState;
    if (field == 1U) return probeEvidence;
    return (probeCycles >> (field == 2U ? 0U : 16U)) & 0xffffU;
}

bool platform_pwm_cal00p_lock_inputs(void)
{
    if (probeState ||
        (TIM1->BDTR & TIM_BDTR_MOE) || (TIM1->CR1 & TIM_CR1_CEN) ||
        (TIM2->CR1 & TIM_CR1_CEN) || (TIM1->CCER & PWM_OUTPUT_ENABLE_MASK)) {
        return false;
    }

    if (!g_cal00pLock) {
        g_cal00pLock = true;
        GPIOA->BSRR = (uint32_t)PROBE_A << 16U;
        GPIOB->BSRR = (uint32_t)PROBE_B << 16U;
        MODIFY_REG(GPIOA->MODER, 0xffU << 14U, 0x55U << 14U);
        MODIFY_REG(GPIOB->MODER, 15U, 5U);
    }
    return probe_clamped();
}

bool platform_pwm_cal00p_set_driver_awake(bool awake)
{
    if (!g_cal00pLock || !probe_clamped() || (TIM2->CR1 & TIM_CR1_CEN)) {
        return false;
    }

    if (awake) {
        HAL_GPIO_WritePin(DRV_NSLEEP_OC_EN_GPIO_Port, DRV_NSLEEP_OC_EN_Pin, GPIO_PIN_SET);
    } else {
        pwm_enter_driver_sleep();
    }
    return platform_pwm_is_driver_enabled() == awake;
}

static bool pwm_start(bool wakeDriver, bool enableOutput)
{
    if (probeState || g_cal00pLock) return false;
    g_startFailure = pwm_driver_blockers();
    if (g_startFailure != 0U) {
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

    if (enableOutput) SET_BIT(TIM1->CCER, PWM_OUTPUT_ENABLE_MASK);
    SET_BIT(TIM1->CR1, TIM_CR1_CEN);
    g_startFailure = pwm_driver_blockers();
    if (g_startFailure != 0U) {
        g_startFailure |= 8U;
        platform_pwm_stop();
        return false;
    }
    if (wakeDriver) {
        HAL_GPIO_WritePin(DRV_NSLEEP_OC_EN_GPIO_Port, DRV_NSLEEP_OC_EN_Pin, GPIO_PIN_SET);
        const uint32_t pins = GPIOB->IDR;
        g_startFailure = ((pins & DRV_NSLEEP_OC_EN_Pin) ? 0U : 8U) |
                         ((pins & DRV_NFAULT_Pin) ? 0U : 2U) |
                         (__HAL_GPIO_EXTI_GET_IT(DRV_NFAULT_Pin) ? 4U : 0U);
        if (g_startFailure != 0U) {
            g_startFailure |= 8U;
            platform_pwm_stop();
            return false;
        }
    }
    if (enableOutput) SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    return true;
}

bool platform_pwm_start_adc_only(void)
{
    if (!platform_pwm_is_stopped() || platform_pwm_is_driver_enabled()) return false;
    return pwm_start(false, false);
}

bool platform_pwm_start_test(void)
{
    return pwm_start(false, true);
}

bool platform_pwm_start_f06(void)
{
    if (probeState) return false;
    g_startFailure = pwm_driver_blockers() |
                     ((TIM1->BDTR & TIM_BDTR_MOE) ? 16U : 0U) |
                     ((TIM1->CR1 & TIM_CR1_CEN) ? 32U : 0U) |
                     ((TIM2->CR1 & TIM_CR1_CEN) ? 64U : 0U);
    if (g_startFailure != 0U) {
        return false;
    }
    TIM1->CCR1 = BOARD_PWM_HALF_PERIOD_TICKS / 2U;
    TIM1->CCR2 = BOARD_PWM_HALF_PERIOD_TICKS / 2U;
    TIM1->CCR3 = BOARD_PWM_HALF_PERIOD_TICKS / 2U;
    return pwm_start(true, true);
}

pwm_stop_sample_t platform_pwm_sample(void)
{
    const uint32_t cycles = DWT->CYCCNT;
    const uint32_t pins = GPIOB->IDR;
    const uint32_t pending = EXTI->PR1;
    const uint32_t moe = TIM1->BDTR;
    return (pwm_stop_sample_t){HAL_GetTick(), cycles,
        ((pins >> 10U) & 3U) | ((pending & DRV_NFAULT_Pin) ? 4U : 0U) |
        ((moe & TIM_BDTR_MOE) ? 8U : 0U)};
}

static void pwm_stop_timers(void)
{
    CLEAR_BIT(TIM1->CCER, PWM_OUTPUT_ENABLE_MASK);
    CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
    TIM2->SMCR = 0U;
    CLEAR_BIT(TIM2->CR1, TIM_CR1_CEN);
}

void platform_pwm_stop(void)
{
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    if (probeState == 1U) {
        probe_disconnect();
        probeState = 4U;
    }
    pwm_enter_driver_sleep();
    pwm_stop_timers();
}

/* 仅正常固定脉冲到时采样，故障关断不插入测量。 */
void platform_pwm_stop_traced(volatile pwm_stop_sample_t *samples)
{
    samples[0] = platform_pwm_sample();
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    samples[1] = platform_pwm_sample();
    pwm_enter_driver_sleep();
    samples[2] = platform_pwm_sample();
    pwm_stop_timers();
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

volatile uint32_t g_pwmWriteCycles;
volatile uint32_t g_pwmWriteTimerCount;
volatile uint32_t g_pwmLateCount;
#ifdef SPI_DMA_TIMING_BENCH
volatile uint32_t g_pwmMinimumMarginTicks = UINT32_MAX;
volatile uint32_t g_pwmCommitCount;
#endif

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
        ++g_pwmLateCount;
        return PLATFORM_PWM_COMMIT_LATE;
    }

    TIM1->CCR1 = compareA;
    TIM1->CCR2 = compareB;
    TIM1->CCR3 = compareC;
    g_pwmWriteCycles = DWT->CYCCNT;
    g_pwmWriteTimerCount = TIM2->CNT;
#ifdef SPI_DMA_TIMING_BENCH
    const uint32_t limit = BOARD_PWM_PERIOD_TICKS - 100U;
    const uint32_t margin = g_pwmWriteTimerCount < limit ? limit - g_pwmWriteTimerCount : 0U;
    if (margin < g_pwmMinimumMarginTicks) g_pwmMinimumMarginTicks = margin;
    ++g_pwmCommitCount;
#endif
    __set_PRIMASK(primask);
    return PLATFORM_PWM_COMMIT_OK;
}
