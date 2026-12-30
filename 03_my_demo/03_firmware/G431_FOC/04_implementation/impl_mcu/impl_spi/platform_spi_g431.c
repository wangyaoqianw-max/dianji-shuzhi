#include <stdbool.h>

#include "platform_spi.h"

#include "board_config.h"
#include "main.h"
#include "platform_time.h"

#define ENCODER_SPI_TIMEOUT_CYCLES (8U * (BOARD_TIMER_CLOCK_HZ / 1000000U))
#define ENCODER_CS_PIN GPIO_PIN_15
#define DMA_FLAGS (DMA_IFCR_CGIF2 | DMA_IFCR_CGIF3)
#define SPI_ERROR_FLAGS (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)

extern volatile uint32_t g_adcFastStartCycles;
extern volatile uint32_t g_adcFastEndCycles;
extern volatile uint32_t g_pwmWriteCycles;
extern volatile uint32_t g_pwmWriteTimerCount;

typedef struct {
    uint32_t result, tx, startCycles, elapsedCycles, allowedCycles;
    uint32_t remainingAtStart, remainingAtFailure;
    uint32_t sr, cr1, cr2, dmaIsr, rxRemaining, txRemaining;
    uint32_t adcStartCycles, adcEndCycles, pwmWriteCycles, pwmWriteTimerCount;
} encoder_spi_failure_t;

volatile encoder_spi_failure_t g_encoderSpiFirstFailure[3][PLATFORM_SPI_RESULT_COUNT - 1U];
volatile uint32_t g_encoderSpiObservedMaxCycles;
volatile uint32_t g_encoderSpiUncertainCount;
volatile uint32_t g_encoderSpiMaxStartCpuCycles;
volatile uint32_t g_encoderSpiMaxFinishCpuCycles;

#ifdef SPI_DMA_BENCH
extern volatile uint32_t g_spiBenchActive;
#endif
static uint16_t s_tx;
static volatile uint16_t s_rx;
static uint32_t s_startCycles, s_launchCycles, s_deadline, s_sampleDeadline;
static platform_spi_done_t volatile s_done;

static void encoder_spi_configure(void)
{
    SPI1->CR2 = SPI_CR2_DS;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_CPOL | SPI_CR1_CPHA |
                SPI_CR1_BR_1 | SPI_CR1_BR_0 | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE;
}

static void encoder_spi_arm_timer(uint32_t cycles)
{
    TIM6->CR1 = 0U;
    TIM6->ARR = cycles - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR1 = TIM_CR1_OPM | TIM_CR1_URS | TIM_CR1_CEN;
}

static void encoder_spi_finish(platform_spi_result_t result, uint32_t now, uint32_t sr,
                               uint32_t flags)
{
    const platform_spi_done_t done = s_done;
    const uint16_t rx = s_rx;
    /* Timestamp at launch plus nominal half-frame (16-bit frame, SPI clock /16). */
    const uint32_t midpoint = s_launchCycles + 128U;
    if (result != PLATFORM_SPI_OK) {
        const unsigned reg = (s_tx >> 8U) - 0x83U;
        const unsigned index = result - 1U;
        const int32_t remaining = (int32_t)(s_sampleDeadline - now);
        if (result == PLATFORM_SPI_COMPLETION_UNCERTAIN) ++g_encoderSpiUncertainCount;
        if (reg < 3U && g_encoderSpiFirstFailure[reg][index].result == 0U) {
            g_encoderSpiFirstFailure[reg][index] = (encoder_spi_failure_t){
                result, s_tx, s_startCycles, now - s_startCycles, s_deadline - s_startCycles,
                s_sampleDeadline - s_startCycles, remaining > 0 ? (uint32_t)remaining : 0U,
                sr, SPI1->CR1, SPI1->CR2, flags, DMA1_Channel2->CNDTR, DMA1_Channel3->CNDTR,
                g_adcFastStartCycles, g_adcFastEndCycles, g_pwmWriteCycles, g_pwmWriteTimerCount
            };
        }
    } else {
        const uint32_t elapsed = now - s_launchCycles;
        if (elapsed > g_encoderSpiObservedMaxCycles) g_encoderSpiObservedMaxCycles = elapsed;
    }

    s_done = 0;
    TIM6->CR1 = 0U;
    TIM6->SR = 0U;
    SPI1->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    DMA1_Channel3->CCR = 0U;
    DMA1_Channel2->CCR = 0U;
    DMA1->IFCR = DMA_FLAGS;
    NVIC_ClearPendingIRQ(DMA1_Channel2_IRQn);
    NVIC_ClearPendingIRQ(DMA1_Channel3_IRQn);
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    GPIOA->BSRR = ENCODER_CS_PIN;
    if (result != PLATFORM_SPI_OK) {
        __HAL_RCC_SPI1_FORCE_RESET();
        __HAL_RCC_SPI1_RELEASE_RESET();
        encoder_spi_configure();
    }
    const uint32_t cpu = platform_time_now_cycles() - now;
    if (cpu > g_encoderSpiMaxFinishCpuCycles) g_encoderSpiMaxFinishCpuCycles = cpu;
#ifdef SPI_DMA_BENCH
    if (g_spiBenchActive == 4U && result != PLATFORM_SPI_OK) {
        NVIC_SetPendingIRQ(DMA1_Channel2_IRQn);
    }
#endif
    done(result, rx, midpoint);
}

static void encoder_spi_event(void)
{
    if (s_done == 0) return;
    const uint32_t flags = DMA1->ISR;
    const uint32_t sr = SPI1->SR;
    const uint32_t now = platform_time_now_cycles();
    const int32_t left = (int32_t)(s_deadline - now);
    const bool received = (flags & DMA_ISR_TCIF2) != 0U;
    const bool shifted = received && (sr & SPI_SR_BSY) == 0U;
    platform_spi_result_t result;
    if ((flags & (DMA_ISR_TEIF2 | DMA_ISR_TEIF3)) != 0U || (sr & SPI_ERROR_FLAGS) != 0U) {
        result = PLATFORM_SPI_DMA_ERROR;
    } else if (left < 0 && shifted) {
        /* TC is latched, but supplies no timestamp. Late observation proves neither outcome. */
        result = PLATFORM_SPI_COMPLETION_UNCERTAIN;
    } else if (shifted) {
        result = PLATFORM_SPI_OK;
    } else if (left <= 0) {
        result = s_deadline == s_sampleDeadline ? PLATFORM_SPI_DEADLINE :
                 received ? PLATFORM_SPI_BUSY_TIMEOUT : PLATFORM_SPI_RX_TIMEOUT;
    } else {
        if (received) {
            DMA1_Channel2->CCR &= ~DMA_CCR_TCIE;
            encoder_spi_arm_timer(left < 64 ? (uint32_t)left : 64U);
        } else if ((TIM6->CR1 & TIM_CR1_CEN) == 0U) {
            encoder_spi_arm_timer((uint32_t)left);
        }
        return;
    }
    encoder_spi_finish(result, now, sr, flags);
}

void DMA1_Channel2_IRQHandler(void) { encoder_spi_event(); }
void DMA1_Channel3_IRQHandler(void) { encoder_spi_event(); }
void TIM6_DAC_IRQHandler(void)
{
    if ((TIM6->SR & TIM_SR_UIF) != 0U) {
        TIM6->SR = 0U;
        encoder_spi_event();
    }
}

void platform_spi_encoder_start16(uint16_t tx, uint32_t deadlineCycles, platform_spi_done_t done)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t start = platform_time_now_cycles();
    const int32_t remaining = (int32_t)(deadlineCycles - start);
    if (remaining <= 0) {
        __set_PRIMASK(mask);
        done(PLATFORM_SPI_DEADLINE, 0U, 0U);
        return;
    }
    s_tx = tx;
    s_rx = 0U;
    s_startCycles = start;
    s_sampleDeadline = deadlineCycles;
    s_deadline = remaining < (int32_t)ENCODER_SPI_TIMEOUT_CYCLES ?
                 deadlineCycles : start + ENCODER_SPI_TIMEOUT_CYCLES;
    s_done = done;
    DMA1->IFCR = DMA_FLAGS;
    DMA1_Channel2->CPAR = (uint32_t)(uintptr_t)&SPI1->DR;
    DMA1_Channel3->CPAR = (uint32_t)(uintptr_t)&SPI1->DR;
    DMA1_Channel2->CMAR = (uint32_t)(uintptr_t)&s_rx;
    DMA1_Channel3->CMAR = (uint32_t)(uintptr_t)&s_tx;
    DMA1_Channel2->CNDTR = 1U;
    DMA1_Channel3->CNDTR = 1U;
    DMA1_Channel2->CCR = DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_PL_1 |
                         DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
    DMA1_Channel3->CCR = DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_DIR |
                         DMA_CCR_TEIE | DMA_CCR_EN;
#ifdef SPI_DMA_BENCH
    const uint32_t injection = g_spiBenchActive;
    if (injection == 2U || injection == 4U) DMA1_Channel2->CCR = 0U;
#endif
    const int32_t left = (int32_t)(s_deadline - platform_time_now_cycles());
    if (left <= 0) {
        encoder_spi_arm_timer(1U);
    } else {
        GPIOA->BSRR = (uint32_t)ENCODER_CS_PIN << 16U;
        s_launchCycles = platform_time_now_cycles();
        SPI1->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
        encoder_spi_arm_timer((uint32_t)left);
    }
#ifdef SPI_DMA_BENCH
    if (injection == 3U) {
        /* Let both hardware events pend before allowing either handler to run. */
        while ((int32_t)(platform_time_now_cycles() - s_deadline) < 64) {}
    }
#endif
    const uint32_t cpu = platform_time_now_cycles() - start;
    if (cpu > g_encoderSpiMaxStartCpuCycles) g_encoderSpiMaxStartCpuCycles = cpu;
    __set_PRIMASK(mask);
}

void platform_spi_encoder_init(void)
{
    GPIO_InitTypeDef pins = {0};
    HAL_GPIO_WritePin(GPIOA, ENCODER_CS_PIN, GPIO_PIN_SET);
    pins.Pin = ENCODER_CS_PIN;
    pins.Mode = GPIO_MODE_OUTPUT_PP;
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &pins);

    pins.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOB, &pins);

    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();
    DMAMUX1_Channel1->CCR = DMA_REQUEST_SPI1_RX;
    DMAMUX1_Channel2->CCR = DMA_REQUEST_SPI1_TX;
    TIM6->PSC = 0U;
    TIM6->DIER = TIM_DIER_UIE;
    encoder_spi_configure();

    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 2U, 0U);
    HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 2U, 0U);
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}
