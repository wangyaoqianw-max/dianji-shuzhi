#include "platform_flash.h"

#include <string.h>

#include "main.h"

/* 倒数第二页供本固件存储参数，最后一页保留旧 ENC1 数据。 */
#define PARAMETER_FLASH_ADDRESS 0x0801F000U
#define PARAMETER_FLASH_BYTES 0x800U
#define PARAMETER_FLASH_PAGE ((PARAMETER_FLASH_ADDRESS - FLASH_BASE) / FLASH_PAGE_SIZE)

static bool flash_is_idle(void)
{
    return (TIM1->CR1 & TIM_CR1_CEN) == 0U &&
           (TIM1->BDTR & TIM_BDTR_MOE) == 0U &&
           (GPIOB->IDR & DRV_NSLEEP_OC_EN_Pin) == 0U;
}

bool platform_flash_init(void)
{
    return FLASH_SIZE == 128U * 1024U && FLASH_PAGE_SIZE == PARAMETER_FLASH_BYTES;
}

bool platform_flash_erase(void)
{
    if (!platform_flash_init() || !flash_is_idle() || HAL_FLASH_Unlock() != HAL_OK) {
        return false;
    }

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = PARAMETER_FLASH_PAGE;
    erase.NbPages = 1U;
    uint32_t pageError;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS | FLASH_FLAG_EOP);
    const HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &pageError);
    const HAL_StatusTypeDef lockStatus = HAL_FLASH_Lock();
    return status == HAL_OK && lockStatus == HAL_OK;
}

bool platform_flash_write(const uint8_t *data, uint32_t length)
{
    if (data == NULL || length == 0U || length > PARAMETER_FLASH_BYTES ||
        length % sizeof(uint64_t) != 0U || !platform_flash_init() || !flash_is_idle()) {
        return false;
    }

    const uint8_t *const stored = (const uint8_t *)PARAMETER_FLASH_ADDRESS;
    for (uint32_t i = 0U; i < length; ++i) {
        if (stored[i] != UINT8_MAX) {
            return false;
        }
    }
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return false;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS | FLASH_FLAG_EOP);
    HAL_StatusTypeDef status = HAL_OK;
    for (uint32_t offset = 0U; offset < length; offset += sizeof(uint64_t)) {
        uint64_t word;
        memcpy(&word, data + offset, sizeof(word));
        /* 全 1 保持擦除态，避免无意义地编程对应的 ECC。 */
        if (word != UINT64_MAX) {
            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                       PARAMETER_FLASH_ADDRESS + offset, word);
            if (status != HAL_OK) {
                break;
            }
        }
    }
    const HAL_StatusTypeDef lockStatus = HAL_FLASH_Lock();
    return status == HAL_OK && lockStatus == HAL_OK && memcmp(stored, data, length) == 0;
}

bool platform_flash_read(uint8_t *data, uint32_t length)
{
    if (data == NULL || length == 0U || length > PARAMETER_FLASH_BYTES ||
        length % sizeof(uint64_t) != 0U || !platform_flash_init()) {
        return false;
    }
    memcpy(data, (const void *)PARAMETER_FLASH_ADDRESS, length);
    return true;
}

uint32_t platform_flash_get_address(void)
{
    return PARAMETER_FLASH_ADDRESS;
}

uint32_t platform_flash_get_size(void)
{
    return PARAMETER_FLASH_BYTES;
}
