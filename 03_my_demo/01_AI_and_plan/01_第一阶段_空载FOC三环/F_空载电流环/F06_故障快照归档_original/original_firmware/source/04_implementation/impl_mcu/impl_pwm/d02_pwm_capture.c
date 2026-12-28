/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file d02_pwm_capture.c
 * @brief 保留 D02 片内比较事件验证路径。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#include "d02_pwm_capture.h"

#include "board_config.h"
#include "main.h"

#define D02_CAPTURE_COUNT 16U
#define D02_FIRST_VALLEY_TICK BOARD_PWM_PERIOD_TICKS
#define D02_COMPARE_WRITE_MARGIN_TICKS 100U
#define D02_COMPARE_EARLY_TOLERANCE 24U
#define D02_COMPARE_LATE_TOLERANCE 80U

enum {
    D02_EXPECTED,
    D02_CAPTURED,
    D02_PASSED,
    D02_MISMATCH,
    D02_MISSING,
    D02_DMA_ERROR
};

static volatile uint32_t g_compareCapture[D02_CAPTURE_COUNT];
static volatile uint32_t g_timing[D02_TIMING_CHANNEL_COUNT];
static uint32_t g_captureCursor;
static uint32_t g_pendingCompare;

static volatile uint32_t g_lateWriteCount;

void d02_pwm_capture_init(void)
{
    /* TIM1_CH1 的 DMA 请求读取同一时间基准 TIM2->CNT。 */
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    DMA1->IFCR = DMA_IFCR_CGIF1;
    DMAMUX1_Channel0->CCR = DMA_REQUEST_TIM1_CH1;
    DMA1_Channel1->CPAR = (uint32_t)&TIM2->CNT;
    DMA1_Channel1->CMAR = (uint32_t)g_compareCapture;
    DMA1_Channel1->CNDTR = D02_CAPTURE_COUNT;
    DMA1_Channel1->CCR = DMA_CCR_PL_1 | DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1 |
                        DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;
    SET_BIT(TIM1->DIER, TIM_DIER_CC1DE);
}
 
static void record_previous_compare(void)
{
    const uint32_t head = (D02_CAPTURE_COUNT - DMA1_Channel1->CNDTR) % D02_CAPTURE_COUNT;
    uint32_t captured = 0U;
    uint32_t matches = 0U;

    while (g_captureCursor != head) {
        const uint32_t tick = g_compareCapture[g_captureCursor];
        g_captureCursor = (g_captureCursor + 1U) % D02_CAPTURE_COUNT;
        /* 首个谷底后的上数比较位于本帧 50–70.6 us。 */
        if (tick >= D02_FIRST_VALLEY_TICK && tick < 12000U) {
            captured = tick;
            ++matches;
        }
    }

    if ((DMA1->ISR & DMA_ISR_TEIF1) != 0U) {
        DMA1->IFCR = DMA_IFCR_CTEIF1;
        ++g_timing[D02_DMA_ERROR];
    }
    if (g_pendingCompare == 0U) {
        return;
    }

    const uint32_t expected = D02_FIRST_VALLEY_TICK + g_pendingCompare;
    g_timing[D02_EXPECTED] = expected;
    g_timing[D02_CAPTURED] = captured;
    g_pendingCompare = 0U;
    if (matches != 1U) {
        ++g_timing[D02_MISSING];
    } else if (captured + D02_COMPARE_EARLY_TOLERANCE < expected ||
               captured > expected + D02_COMPARE_LATE_TOLERANCE) {
        ++g_timing[D02_MISMATCH];
    } else {
        ++g_timing[D02_PASSED];
    }
}

void d02_pwm_on_sample(void)
{
    static uint32_t sampleCount;
    const uint32_t sampleTick = TIM2->CNT;
    ++sampleCount;
    record_previous_compare();
    if ((TIM1->BDTR & TIM_BDTR_MOE) != 0U &&
        (GPIOB->IDR & DRV_NSLEEP_OC_EN_Pin) == 0U) {
        /* D02 用 A 相 25% / 30% 交替标记每次预装载。 */
        /* TIM2 计数 8500 对应下一个 TIM1 谷底，留 100 tick 写入余量。 */
        if (sampleTick < BOARD_SAMPLE_TRIGGER_TICKS ||
            TIM2->CNT >= D02_FIRST_VALLEY_TICK - D02_COMPARE_WRITE_MARGIN_TICKS) {
            ++g_lateWriteCount;
            return;
        }
        const uint32_t dutyPercent = (sampleCount & 1U) != 0U ?
            BOARD_PWM_TEST_A_ALTERNATE_PERCENT : BOARD_PWM_TEST_A_PERCENT;
        g_pendingCompare = BOARD_PWM_HALF_PERIOD_TICKS * dutyPercent / 100U;
        TIM1->CCR1 = g_pendingCompare;
    }
}

void d02_pwm_read_timing(uint32_t values[D02_TIMING_CHANNEL_COUNT])
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint32_t i = 0U; i < D02_TIMING_CHANNEL_COUNT; ++i) {
        values[i] = g_timing[i];
    }
    __set_PRIMASK(primask);
}
