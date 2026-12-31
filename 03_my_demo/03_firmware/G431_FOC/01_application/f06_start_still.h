#ifndef F06_START_STILL_H
#define F06_START_STILL_H

#include <stdbool.h>
#include <stdint.h>
#include "board_config.h"
#include "service_encoder.h"

#define F06_STILL_CAPACITY 128U
#define F06_STILL_WINDOW_CYCLES (BOARD_TIMER_CLOCK_HZ / 10U)
#define F06_STILL_MAX_GAP_CYCLES (BOARD_TIMER_CLOCK_HZ * 3U / 2000U)
#define F06_STILL_MAX_AGE_CYCLES (BOARD_TIMER_CLOCK_HZ / 200U)
#define F06_STILL_MAX_SPAN 4

typedef struct {
    uint32_t cycles;
    uint16_t raw;
} f06_still_sample_t;

typedef struct {
    f06_still_sample_t samples[F06_STILL_CAPACITY];
    unsigned head;
    unsigned count;
} f06_start_still_t;

static inline void f06_start_still_push(f06_start_still_t *history, uint32_t cycles,
                                       uint16_t raw, bool valid)
{
    if (!valid) {
        history->count = 0U;
        return;
    }
    if (history->count != 0U) {
        const unsigned latest = (history->head + F06_STILL_CAPACITY - 1U) % F06_STILL_CAPACITY;
        const uint32_t gap = cycles - history->samples[latest].cycles;
        if (gap == 0U || gap > F06_STILL_MAX_GAP_CYCLES) history->count = 0U;
    }
    history->samples[history->head].cycles = cycles;
    history->samples[history->head].raw = raw;
    history->head = (history->head + 1U) % F06_STILL_CAPACITY;
    if (history->count < F06_STILL_CAPACITY) ++history->count;
}

static inline bool f06_start_still_ready(const f06_start_still_t *history, uint32_t now)
{
    if (history->count == 0U) return false;
    unsigned index = (history->head + F06_STILL_CAPACITY - 1U) % F06_STILL_CAPACITY;
    const uint32_t latest = history->samples[index].cycles;
    if (now - latest > F06_STILL_MAX_AGE_CYCLES) return false;
    uint16_t previous = history->samples[index].raw;
    int position = 0;
    int minimum = 0;
    int maximum = 0;
    for (unsigned i = 1U; i < history->count; ++i) {
        index = (index + F06_STILL_CAPACITY - 1U) % F06_STILL_CAPACITY;
        const f06_still_sample_t sample = history->samples[index];
        int delta = (int)sample.raw - previous;
        if (delta > ENCODER_COUNTS_PER_TURN / 2) delta -= ENCODER_COUNTS_PER_TURN;
        if (delta < -ENCODER_COUNTS_PER_TURN / 2) delta += ENCODER_COUNTS_PER_TURN;
        position += delta;
        previous = sample.raw;
        if (position < minimum) minimum = position;
        if (position > maximum) maximum = position;
        if (maximum - minimum > F06_STILL_MAX_SPAN) return false;
        const uint32_t elapsed = latest - sample.cycles;
        if (elapsed >= F06_STILL_WINDOW_CYCLES) {
            const int travel = position < 0 ? -position : position;
            const float radians = (float)travel * (6.28318530718f / ENCODER_COUNTS_PER_TURN);
            return radians * BOARD_TIMER_CLOCK_HZ <= 0.05f * (float)elapsed;
        }
    }
    return false;
}

#endif
