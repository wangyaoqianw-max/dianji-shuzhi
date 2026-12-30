#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define __CORE_CM4_H_GENERIC
#define __CMSIS_GENERIC
#define __IO volatile
#define __I volatile
#define __O volatile
#include "stm32g431xx.h"
#undef DMA1
#undef DMA1_Channel2
#undef DMA1_Channel3
#undef DMAMUX1_Channel1
#undef DMAMUX1_Channel2
#undef GPIOA
#undef GPIOB
#undef SPI1
#undef TIM6
static DMA_TypeDef dma;
static DMA_Channel_TypeDef rxDma, txDma;
static GPIO_TypeDef gpioA, gpioB;
static DMAMUX_Channel_TypeDef muxRx, muxTx;
static SPI_TypeDef spi;
static TIM_TypeDef timer;
#define DMA1 (&dma)
#define DMA1_Channel2 (&rxDma)
#define DMA1_Channel3 (&txDma)
#define DMAMUX1_Channel1 (&muxRx)
#define DMAMUX1_Channel2 (&muxTx)
#define GPIOA (&gpioA)
#define GPIOB (&gpioB)
#define SPI1 (&spi)
#define TIM6 (&timer)
#define DMA_REQUEST_SPI1_RX 10U
#define DMA_REQUEST_SPI1_TX 11U
#define __HAL_RCC_DMA1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DMAMUX1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM6_CLK_ENABLE() ((void)0)
#define __HAL_RCC_SPI1_CLK_ENABLE() ((void)0)
static unsigned resets;
#define __HAL_RCC_SPI1_FORCE_RESET() (++resets)
#define __HAL_RCC_SPI1_RELEASE_RESET() ((void)0)
#define HAL_NVIC_SetPriority(irq, priority, sub) ((void)(priority))
#define HAL_NVIC_EnableIRQ(irq) ((void)(irq))
#define NVIC_ClearPendingIRQ(irq) ((void)(irq))
typedef struct { unsigned Pin, Mode, Speed, Alternate; } GPIO_InitTypeDef;
#define GPIO_PIN_3 8U
#define GPIO_PIN_4 16U
#define GPIO_PIN_5 32U
#define GPIO_PIN_15 32768U
#define GPIO_PIN_SET 1U
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_AF_PP 2U
#define GPIO_SPEED_FREQ_HIGH 3U
#define GPIO_AF5_SPI1 5U
#define HAL_GPIO_WritePin(p, pin, value) ((p)->BSRR = (pin) * (value))
#define HAL_GPIO_Init(p, conf) ((void)(p), (void)(conf))

volatile uint32_t g_adcFastStartCycles, g_adcFastEndCycles, g_pwmWriteCycles, g_pwmWriteTimerCount;
static uint32_t now;
uint32_t platform_time_now_cycles(void) { return now; }

#include "../04_implementation/impl_mcu/impl_spi/platform_spi_g431.c"

static unsigned completed;
static platform_spi_result_t last;
static void on_done(platform_spi_result_t result, uint16_t rx, uint32_t midpoint)
{
    ++completed;
    last = result;
    if (result == PLATFORM_SPI_OK) {
        assert(rx == 0x1234U);
        assert(midpoint == s_launchCycles + 128U);
    }
    assert(s_done == NULL);
    assert(rxDma.CCR == 0U && txDma.CCR == 0U && timer.CR1 == 0U);
    assert((spi.CR2 & (SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN)) == 0U);
    assert(gpioA.BSRR == GPIO_PIN_15);
}

static void begin(uint32_t cycles)
{
    dma.ISR = 0U;
    spi.SR = 0U;
    platform_spi_encoder_start16(0x8500U, now + cycles, on_done);
    assert(rxDma.CNDTR == 1U && txDma.CNDTR == 1U);
    assert((rxDma.CCR & (DMA_CCR_PSIZE | DMA_CCR_MSIZE)) == (DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0));
    assert((txDma.CCR & (DMA_CCR_PSIZE | DMA_CCR_MSIZE)) == (DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0));
    assert(gpioA.BSRR == (GPIO_PIN_15 << 16U));
}

int main(void)
{
    platform_spi_encoder_init();
    assert(muxRx.CCR == DMA_REQUEST_SPI1_RX && muxTx.CCR == DMA_REQUEST_SPI1_TX);
    now = UINT32_MAX - 20U;
    begin(10000U);
    now += 300U;
    s_rx = 0x1234U;
    spi.SR = SPI_SR_BSY;
    dma.ISR = DMA_ISR_TCIF2;
    DMA1_Channel2_IRQHandler();
    assert(completed == 0U && (rxDma.CCR & DMA_CCR_TCIE) == 0U);
    now += 64U;
    spi.SR = 0U;
    timer.SR = TIM_SR_UIF;
    TIM6_DAC_IRQHandler();
    DMA1_Channel2_IRQHandler();
    assert(completed == 1U && last == PLATFORM_SPI_OK);

    begin(10000U);
    now += 1361U;
    dma.ISR = DMA_ISR_TCIF2;
    timer.SR = TIM_SR_UIF;
    TIM6_DAC_IRQHandler();
    DMA1_Channel2_IRQHandler();
    assert(completed == 2U && last == PLATFORM_SPI_COMPLETION_UNCERTAIN && resets == 1U);

    begin(10000U);
    DMA1_Channel2_IRQHandler();
    assert(completed == 2U);
    now += 1361U;
    timer.SR = TIM_SR_UIF;
    TIM6_DAC_IRQHandler();
    dma.ISR = DMA_ISR_TCIF2;
    DMA1_Channel2_IRQHandler();
    assert(completed == 3U && last == PLATFORM_SPI_RX_TIMEOUT && resets == 2U);

    begin(300U);
    now += 301U;
    timer.SR = TIM_SR_UIF;
    TIM6_DAC_IRQHandler();
    assert(completed == 4U && last == PLATFORM_SPI_DEADLINE);

    begin(10000U);
    dma.ISR = DMA_ISR_TEIF3;
    DMA1_Channel3_IRQHandler();
    assert(completed == 5U && last == PLATFORM_SPI_DMA_ERROR);

    begin(10000U);
    now += 300U;
    s_rx = 0x1234U;
    dma.ISR = DMA_ISR_TCIF2;
    DMA1_Channel2_IRQHandler();
    assert(completed == 6U && last == PLATFORM_SPI_OK && resets == 4U);
    puts("SPI DMA register path: 16-bit, CS, BSY, wrap, deadline, late IRQ and recovery PASS");
}
