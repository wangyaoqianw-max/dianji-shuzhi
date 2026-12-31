/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_adc_g431.c
 * @brief 实现 G431 ADC 规则采样和注入采样。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#include "platform_adc.h"

#include "board_config.h"
#include "main.h"

#define ADC_TIMEOUT_MS 2U
static volatile uint16_t g_phaseRaw[3];
static volatile uint32_t g_injectedCount;
static volatile uint32_t g_incompleteCount;
static volatile uint32_t g_injectedTimerCount;
static platform_adc_sample_callback_t s_sampleCallback;

void platform_adc_set_sample_callback(platform_adc_sample_callback_t callback)
{
    s_sampleCallback = callback;
}

bool platform_adc_init(void)
{
    ADC_TypeDef *const converters[] = {ADC1, ADC2};
    GPIO_InitTypeDef pins = {0};
    pins.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
               GPIO_PIN_4 | GPIO_PIN_5;
    pins.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &pins);

    __HAL_RCC_ADC12_CLK_ENABLE();
    MODIFY_REG(ADC12_COMMON->CCR, ADC_CCR_CKMODE, ADC_CCR_CKMODE_0 | ADC_CCR_CKMODE_1);
    ADC1->SMPR1 = (BOARD_ADC_SAMPLE_TIME_CODE << ADC_SMPR1_SMP2_Pos) |
                  (BOARD_ADC_SAMPLE_TIME_CODE << ADC_SMPR1_SMP3_Pos) |
                  (BOARD_ADC_SAMPLE_TIME_CODE << ADC_SMPR1_SMP4_Pos);
    ADC2->SMPR1 = BOARD_ADC_SAMPLE_TIME_CODE << ADC_SMPR1_SMP1_Pos;
    ADC2->SMPR2 = (BOARD_ADC_SAMPLE_TIME_CODE << ADC_SMPR2_SMP13_Pos) |
                  (BOARD_ADC_SAMPLE_TIME_CODE << ADC_SMPR2_SMP17_Pos);

    for (uint32_t i = 0U; i < 2U; ++i) {
        ADC_TypeDef *const adc = converters[i];
        CLEAR_BIT(adc->CR, ADC_CR_DEEPPWD);
        SET_BIT(adc->CR, ADC_CR_ADVREGEN);
    }
    HAL_Delay(1U);

    for (uint32_t i = 0U; i < 2U; ++i) {
        ADC_TypeDef *const adc = converters[i];
        SET_BIT(adc->CR, ADC_CR_ADCAL);
        uint32_t start = HAL_GetTick();
        while ((adc->CR & ADC_CR_ADCAL) != 0U) {
            if (HAL_GetTick() - start >= ADC_TIMEOUT_MS) {
                return false;
            }
        }
        /* ADCAL 清零后须等待至少 4 个 ADC 时钟周期再使能。 */
        HAL_Delay(1U);
        adc->ISR = ADC_ISR_ADRDY;
        SET_BIT(adc->CR, ADC_CR_ADEN);
        start = HAL_GetTick();
        while ((adc->ISR & ADC_ISR_ADRDY) == 0U) {
            if (HAL_GetTick() - start >= ADC_TIMEOUT_MS) {
                return false;
            }
        }
    }

    /* JEXTSEL=2 选 TIM2_TRGO，JEXTEN=1 选上升沿。 */
    const uint32_t trigger = ADC_JSQR_JEXTSEL_1 | ADC_JSQR_JEXTEN_0;
    ADC1->JSQR = trigger | ADC_JSQR_JL_0 |
                 (2U << ADC_JSQR_JSQ1_Pos) | (4U << ADC_JSQR_JSQ2_Pos);
    ADC2->JSQR = trigger | (1U << ADC_JSQR_JSQ1_Pos);
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC1->IER = ADC_IER_JEOSIE;
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
    SET_BIT(ADC2->CR, ADC_CR_JADSTART);
    SET_BIT(ADC1->CR, ADC_CR_JADSTART);

    return true;
}

volatile uint32_t g_adcFastStartCycles;
volatile uint32_t g_adcFastEndCycles;
volatile uint32_t g_adcFastMaxCycles;

void ADC1_2_IRQHandler(void)
{
    const uint32_t start = DWT->CYCCNT;
    if ((ADC1->ISR & ADC_ISR_JEOS) == 0U) {
        return;
    }
    g_adcFastStartCycles = start;
    g_injectedTimerCount = TIM2->CNT;
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    if ((ADC2->ISR & ADC_ISR_JEOS) == 0U) {
        ++g_incompleteCount;
        if (s_sampleCallback != NULL) {
            s_sampleCallback(NULL);
        }
        goto done;
    }

    g_phaseRaw[0] = (uint16_t)ADC2->JDR1;
    g_phaseRaw[1] = (uint16_t)ADC1->JDR1;
    g_phaseRaw[2] = (uint16_t)ADC1->JDR2;
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ++g_injectedCount;

    if (s_sampleCallback != NULL) {
        const uint16_t phaseRaw[3] = {g_phaseRaw[0], g_phaseRaw[1], g_phaseRaw[2]};
        s_sampleCallback(phaseRaw);
    }

done: {
    g_adcFastEndCycles = DWT->CYCCNT;
    const uint32_t elapsed = g_adcFastEndCycles - start;
    if (elapsed > g_adcFastMaxCycles) g_adcFastMaxCycles = elapsed;
}
}

uint32_t platform_adc_injected_snapshot(uint16_t raw[3])
{
    raw[0] = g_phaseRaw[0];
    raw[1] = g_phaseRaw[1];
    raw[2] = g_phaseRaw[2];
    return g_injectedCount;
}

static bool adc_read_regular(ADC_TypeDef *adc, uint32_t channel, uint16_t *raw)
{
    if ((adc->CR & ADC_CR_ADSTART) != 0U) {
        return false;
    }
    adc->SQR1 = channel << ADC_SQR1_SQ1_Pos;
    adc->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    SET_BIT(adc->CR, ADC_CR_ADSTART);
    const uint32_t start = HAL_GetTick();
    while ((adc->ISR & ADC_ISR_EOS) == 0U) {
        if (HAL_GetTick() - start >= ADC_TIMEOUT_MS) {
            return false;
        }
    }
    *raw = (uint16_t)adc->DR;
    return true;
}

static bool adc_regular_window_is_open(void)
{
    if ((TIM1->CR1 & TIM_CR1_CEN) == 0U) {
        return true;
    }
    const uint32_t phase = TIM2->CNT;
    /* 规则转换在本拍注入转换之后执行，为下一次触发留出余量。 */
    return g_injectedCount != 0U && phase >= 5000U && phase <= 12000U;
}

bool platform_adc_read_bus_raw(uint16_t *raw)
{
    return adc_regular_window_is_open() && adc_read_regular(ADC2, 13U, raw);
}

bool platform_adc_read_raw(uint16_t values[PLATFORM_ADC_RAW_CHANNEL_COUNT])
{
    static const struct {
        ADC_TypeDef *adc;
        uint32_t channel;
    } inputs[PLATFORM_ADC_RAW_CHANNEL_COUNT] = {
        {ADC2, 1U}, {ADC1, 2U}, {ADC1, 4U},
        {ADC1, 3U}, {ADC2, 17U}, {ADC2, 13U},
    };

    if (!adc_regular_window_is_open()) {
        return false;
    }
    uint32_t first = 0U;
    if ((TIM1->CR1 & TIM_CR1_CEN) != 0U) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        values[0] = g_phaseRaw[0];
        values[1] = g_phaseRaw[1];
        values[2] = g_phaseRaw[2];
        __set_PRIMASK(primask);
        first = 3U;
    }

    for (uint32_t i = first; i < PLATFORM_ADC_RAW_CHANNEL_COUNT; ++i) {
        if (!adc_read_regular(inputs[i].adc, inputs[i].channel, &values[i])) {
            return false;
        }
    }
    return true;
}
