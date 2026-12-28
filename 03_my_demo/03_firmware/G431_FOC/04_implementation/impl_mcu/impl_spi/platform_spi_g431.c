#include "platform_spi.h"

#include "main.h"
#include "platform_time.h"

#define ENCODER_SPI_TIMEOUT_MS 1U
#define ENCODER_CS_PIN GPIO_PIN_15

bool platform_spi_encoder_transfer16(uint16_t tx, uint16_t *rx, uint32_t *midpointCycles)
{
    const uint32_t start = HAL_GetTick();
    const uint32_t startCycles = platform_time_now_cycles();
    GPIOA->BSRR = (uint32_t)ENCODER_CS_PIN << 16U;
    *(__IO uint16_t *)&SPI1->DR = tx;

    while ((SPI1->SR & SPI_SR_RXNE) == 0U) {
        if (HAL_GetTick() - start >= ENCODER_SPI_TIMEOUT_MS) {
            GPIOA->BSRR = ENCODER_CS_PIN;
            return false;
        }
    }
    const uint16_t response = *(__IO uint16_t *)&SPI1->DR;
    while ((SPI1->SR & SPI_SR_BSY) != 0U) {
        if (HAL_GetTick() - start >= ENCODER_SPI_TIMEOUT_MS) {
            GPIOA->BSRR = ENCODER_CS_PIN;
            return false;
        }
    }
    GPIOA->BSRR = ENCODER_CS_PIN;
    *rx = response;
    *midpointCycles = startCycles + (platform_time_now_cycles() - startCycles) / 2U;
    return true;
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
    /* SPI mode 3，MSB first，16 个时钟构成一次寄存器读取。 */
    SPI1->CR2 = SPI_CR2_DS;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_CPOL | SPI_CR1_CPHA |
                SPI_CR1_BR_1 | SPI_CR1_BR_0 | SPI_CR1_SSM | SPI_CR1_SSI;
    SET_BIT(SPI1->CR1, SPI_CR1_SPE);
}
