#include "platform_encoder.h"

static platform_spi_transfer16_t s_transfer;

void platform_encoder_init(platform_spi_transfer16_t transfer)
{
    s_transfer = transfer;
}

static bool encoder_read_register(uint8_t address, uint8_t *value, uint32_t *midpointCycles)
{
    uint16_t response;
    if (!s_transfer((uint16_t)((0x80U | address) << 8U), &response, midpointCycles)) {
        return false;
    }
    *value = (uint8_t)response;
    return true;
}

bool platform_encoder_read_raw(uint16_t *angle, uint8_t *status, uint32_t *sampleCycles)
{
    uint8_t high;
    uint8_t low;
    uint8_t highAgain;
    uint8_t statusRaw;
    uint32_t otherCycles;
    uint32_t lowCycles;
    if (!encoder_read_register(0x03U, &high, &otherCycles) ||
        !encoder_read_register(0x04U, &low, &lowCycles) ||
        !encoder_read_register(0x03U, &highAgain, &otherCycles) ||
        !encoder_read_register(0x05U, &statusRaw, &otherCycles) || high != highAgain) {
        return false;
    }
    const uint16_t word = (uint16_t)((uint16_t)high << 8U) | low;
    uint16_t bits = word;
    for (uint32_t shift = 8U; shift != 0U; shift >>= 1U) {
        bits ^= bits >> shift;
    }
    if ((bits & 1U) != 0U) {
        return false;
    }
    *angle = word >> 2U;
    *status = statusRaw;
    *sampleCycles = lowCycles;
    return true;
}
