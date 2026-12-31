#ifndef F06_FIXED_PULSE_H
#define F06_FIXED_PULSE_H

#include <stdbool.h>
#include <stdint.h>

#define F06_FIXED_RAMP_MS 100U
#define F06_FIXED_HARD_TIMEOUT_MS 700U
#define F06_FIXED_COOLDOWN_MS 5000U
#define F06_FIXED_DISPLACEMENT_COUNTS 32U
#define F06_FIXED_EXTENDED_DISPLACEMENT_COUNTS 1024U
/* One encoder count over the nominal 5 ms speed window is 0.0767 rad/s. */
#define F06_FIXED_EXTENDED_START_SPEED_RAD_S 0.08f
#define F06_FIXED_STEP_FLAG (1U << 23U)
#define F06_FIXED_SWEEP_FLAG (1U << 24U)
#define F06_FIXED_STEP_TOTAL_MS 500U
#define F06_FIXED_STEP_HOLD_MS (F06_FIXED_STEP_TOTAL_MS - F06_FIXED_RAMP_MS)
#define F06_FIXED_MAP_240_SELECTOR 304U
#define F06_FIXED_MAP_360_SELECTOR 305U
#define F06_FIXED_TURN_SELECTOR 306U
#define F06_FIXED_ZERO_SELECTOR 308U
#define F06_FIXED_ZERO_TOTAL_MS 1800U
#define F06_FIXED_TURN_SEGMENT_MS 1800U
#define F06_FIXED_TURN_SEGMENTS 14U
#define F06_FIXED_MAP_360_DISPLACEMENT_COUNTS 1344U
/* Half an electrical turn is about 585 counts at 14 pole pairs. */
#define F06_ALIGN_LIMIT_COUNTS 640U
#define F06_SCAN_LIMIT_COUNTS 1404U
#define F06_TOTAL_LIMIT_COUNTS 1792U

typedef struct {
    int32_t minimum, maximum;
    uint16_t reference, count;
    uint32_t firstMs, lastMs;
    bool ready;
} f06_scan_guard_t;

static inline bool f06_scan_guard_update(f06_scan_guard_t *g, uint16_t origin,
                                          uint16_t raw, uint32_t ms)
{
    const int32_t delta = (int32_t)(((uint32_t)raw + 24576U - origin) % 16384U) - 8192;
    if (delta <= -(int32_t)F06_TOTAL_LIMIT_COUNTS || delta >= (int32_t)F06_TOTAL_LIMIT_COUNTS)
        return false;
    if (ms < 600U) {
        if (delta <= -(int32_t)F06_ALIGN_LIMIT_COUNTS || delta >= (int32_t)F06_ALIGN_LIMIT_COUNTS)
            return false;
        if (ms >= 500U) {
            if (g->count == 0U) { g->minimum = delta; g->maximum = delta; g->firstMs = ms; }
            if (delta < g->minimum) g->minimum = delta;
            if (delta > g->maximum) g->maximum = delta;
            g->lastMs = ms;
            g->reference = raw;
            ++g->count;
        }
        return true;
    }
    if (!g->ready) {
        if (g->count < 50U || g->firstMs > 505U || g->lastMs < 595U ||
            g->maximum - g->minimum > 4) return false;
        g->ready = true;
    }
    const int32_t scan = (int32_t)(((uint32_t)raw + 24576U - g->reference) % 16384U) - 8192;
    return scan > -(int32_t)F06_SCAN_LIMIT_COUNTS && scan < (int32_t)F06_SCAN_LIMIT_COUNTS;
}
#define F06_FIXED_MAP_240_INITIAL_MS (F06_FIXED_RAMP_MS + 500U)
#define F06_FIXED_MAP_240_STEP_MS 300U
#define F06_FIXED_MAP_240_TOTAL_MS (F06_FIXED_MAP_240_INITIAL_MS + 8U * F06_FIXED_MAP_240_STEP_MS)

typedef struct {
    uint16_t angleDeg;
    uint16_t currentMa;
    uint16_t holdMs;
    bool stepSequence;
    bool sweepSequence;
} f06_fixed_pulse_t;

/* Bits 21–22 select an extended current when the legacy current field is zero. */
static inline bool f06_fixed_decode(uint32_t value, f06_fixed_pulse_t *pulse)
{
    pulse->angleDeg = (uint16_t)(value & 511U);
    pulse->currentMa = (uint16_t)(((value >> 9U) & 7U) * 100U);
    pulse->holdMs = (uint16_t)((value >> 12U) & 511U);
    pulse->stepSequence = (value & F06_FIXED_STEP_FLAG) != 0U;
    pulse->sweepSequence = (value & F06_FIXED_SWEEP_FLAG) != 0U;
    const uint32_t extended = (value & ~(F06_FIXED_STEP_FLAG | F06_FIXED_SWEEP_FLAG)) >> 21U;
    const bool highCurrent = extended == 3U && (pulse->currentMa == 100U || pulse->currentMa == 200U);
    const bool validCurrent = extended == 0U ?
        pulse->currentMa >= 100U && pulse->currentMa <= 300U :
        extended <= 3U && (pulse->currentMa == 0U || highCurrent);
    if (highCurrent) {
        pulse->currentMa = pulse->currentMa == 100U ? 1250U : 1500U;
    }
    if (extended != 0U && validCurrent && !highCurrent) {
        pulse->currentMa = (uint16_t)(250U * (extended + 1U));
    }
    return validCurrent && pulse->angleDeg < 360U &&
           !(pulse->stepSequence && pulse->sweepSequence) &&
           (!pulse->sweepSequence || (pulse->angleDeg == 90U && pulse->currentMa >= 1000U &&
                                     (pulse->holdMs == 100U || pulse->holdMs == 200U ||
                                      pulse->holdMs == 300U || pulse->holdMs == 301U || pulse->holdMs == 302U || pulse->holdMs == 303U ||
                                      pulse->holdMs == 400U ||
                                      ((pulse->holdMs == F06_FIXED_MAP_240_SELECTOR ||
                                        pulse->holdMs == F06_FIXED_MAP_360_SELECTOR ||
                                        pulse->holdMs == F06_FIXED_TURN_SELECTOR ||
                                        pulse->holdMs == F06_FIXED_ZERO_SELECTOR) &&
                                       pulse->currentMa == 1500U)))) &&
           (!pulse->stepSequence || (pulse->angleDeg == 90U && pulse->currentMa == 1000U &&
                                     pulse->holdMs == F06_FIXED_STEP_HOLD_MS)) &&
           pulse->holdMs >= 1U &&
           pulse->holdMs <= 500U;
}

static inline float f06_fixed_zero_angle(uint32_t elapsedMs)
{
    if (elapsedMs >= 600U && elapsedMs < 900U) return 150.0f;
    if (elapsedMs >= 1200U && elapsedMs < 1500U) return 30.0f;
    return 90.0f;
}

static inline float f06_map_240_angle(uint32_t elapsedMs)
{
    const uint32_t step = elapsedMs < F06_FIXED_MAP_240_INITIAL_MS ? 0U :
        1U + (elapsedMs - F06_FIXED_MAP_240_INITIAL_MS) / F06_FIXED_MAP_240_STEP_MS;
    return 90.0f + 60.0f * (float)(step <= 4U ? step : step < 8U ? 8U - step : 0U);
}

static inline float f06_map_360_angle(uint32_t elapsedMs)
{
    const uint32_t step = elapsedMs < F06_FIXED_MAP_240_INITIAL_MS ? 0U :
        1U + (elapsedMs - F06_FIXED_MAP_240_INITIAL_MS) / 200U;
    return 90.0f + 60.0f * (float)(step <= 6U ? step : step < 12U ? 12U - step : 0U);
}

static inline float f06_closed_bidirectional_angle(uint32_t elapsedMs)
{
    if (elapsedMs < 600U) return 90.0f;
    if (elapsedMs < 1200U) return 150.0f;
    if (elapsedMs < 1800U) return 210.0f;
    if (elapsedMs < 2400U) return 150.0f;
    return 90.0f;
}

static inline int32_t f06_turn_delta(uint16_t previous, uint16_t raw)
{
    return (int32_t)(((uint32_t)raw + 24576U - previous) % 16384U) - 8192;
}

static inline bool f06_turn_outside(int32_t position)
{
    return position <= -1024 || position >= 17200;
}

static inline float f06_long_sweep_angle(uint32_t elapsedMs)
{
    if (elapsedMs < 600U) return 90.0f;
    if (elapsedMs < 750U) return 90.0f + 0.4f * (float)(elapsedMs - 600U);
    return 150.0f;
}

static inline float f06_bidirectional_angle(uint32_t elapsedMs)
{
    if (elapsedMs < 600U) return 90.0f;
    if (elapsedMs < 1200U) return 150.0f;
    if (elapsedMs < 1800U) return 210.0f;
    return 150.0f;
}

static inline float f06_fixed_sweep_angle(uint32_t elapsedMs)
{
    if (elapsedMs < 100U) return 90.0f;
    if (elapsedMs < 250U) return 90.0f + 0.4f * (float)(elapsedMs - 100U);
    if (elapsedMs < 300U) return 150.0f;
    if (elapsedMs < 450U) return 150.0f - 0.4f * (float)(elapsedMs - 300U);
    return 90.0f;
}

static inline uint32_t f06_fixed_step_angle(uint32_t elapsedMs)
{
    const uint32_t index = elapsedMs < F06_FIXED_RAMP_MS ? 0U :
        (elapsedMs - F06_FIXED_RAMP_MS) * 7U / F06_FIXED_STEP_HOLD_MS;
    return 90U + 45U * (index <= 3U ? index : index <= 6U ? 6U - index : 0U);
}

static inline bool f06_fixed_displaced(uint16_t start, uint16_t sample,
                                       uint32_t countsPerTurn, uint16_t currentMa)
{
    const uint32_t delta = (sample + countsPerTurn - start) % countsPerTurn;
    const uint32_t limit = currentMa >= 500U ? F06_FIXED_EXTENDED_DISPLACEMENT_COUNTS :
                                              F06_FIXED_DISPLACEMENT_COUNTS;
    return delta >= limit && countsPerTurn - delta >= limit;
}

static inline bool f06_map_360_displaced(uint16_t start, uint16_t sample, uint32_t countsPerTurn)
{
    const uint32_t delta = (sample + countsPerTurn - start) % countsPerTurn;
    return delta >= F06_FIXED_MAP_360_DISPLACEMENT_COUNTS &&
           countsPerTurn - delta >= F06_FIXED_MAP_360_DISPLACEMENT_COUNTS;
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
