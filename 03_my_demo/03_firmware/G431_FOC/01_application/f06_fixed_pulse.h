#ifndef F06_FIXED_PULSE_H
#define F06_FIXED_PULSE_H

#include <stdbool.h>
#include <stdint.h>

#define F06_FIXED_RAMP_MS 100U
#define F06_FIXED_HARD_TIMEOUT_MS 700U
#define F06_FIXED_COOLDOWN_MS 5000U
#define F06_FIXED_DISPLACEMENT_COUNTS 32U

typedef struct {
    uint16_t angleDeg;
    uint16_t currentMa;
    uint16_t holdMs;
} f06_fixed_pulse_t;

/* Low to high: angle (9 bits), 100 mA steps (3 bits), hold time (9 bits). */
static inline bool f06_fixed_decode(uint32_t value, f06_fixed_pulse_t *pulse)
{
    pulse->angleDeg = (uint16_t)(value & 511U);
    pulse->currentMa = (uint16_t)(((value >> 9U) & 7U) * 100U);
    pulse->holdMs = (uint16_t)((value >> 12U) & 511U);
    return (value >> 21U) == 0U && pulse->angleDeg < 360U &&
           pulse->currentMa >= 100U && pulse->currentMa <= 300U &&
           pulse->holdMs >= 1U &&
           pulse->holdMs <= 500U;
}

static inline bool f06_fixed_displaced(uint16_t start, uint16_t sample, uint32_t countsPerTurn)
{
    const uint32_t delta = (sample + countsPerTurn - start) % countsPerTurn;
    return delta >= F06_FIXED_DISPLACEMENT_COUNTS &&
           countsPerTurn - delta >= F06_FIXED_DISPLACEMENT_COUNTS;
}

static inline float f06_fixed_current(uint16_t currentMa, uint32_t elapsedMs)
{
    const uint32_t rampMs = elapsedMs < F06_FIXED_RAMP_MS ? elapsedMs : F06_FIXED_RAMP_MS;
    return (float)currentMa * (0.001f / (float)F06_FIXED_RAMP_MS) * (float)rampMs;
}

static inline bool f06_fixed_hold_done(uint16_t holdMs, uint32_t elapsedMs)
{
    return elapsedMs >= F06_FIXED_RAMP_MS + holdMs;
}

#endif
