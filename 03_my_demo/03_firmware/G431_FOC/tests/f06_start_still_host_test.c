#include <assert.h>
#include <stdio.h>
#include "f06_start_still.h"

int main(void)
{
    const uint32_t ms = BOARD_TIMER_CLOCK_HZ / 1000U;
    for (int direction = -1; direction <= 1; direction += 2) {
        for (int span = 3; span <= 5; ++span) {
            f06_start_still_t history = {0};
            const uint32_t start = UINT32_MAX - 40U * ms;
            for (unsigned i = 0; i <= 100; ++i) {
                const uint16_t raw = (uint16_t)((16383 + direction * (span * (int)i / 100))
                                               & (ENCODER_COUNTS_PER_TURN - 1));
                f06_start_still_push(&history, start + i * ms, raw, true);
                assert(f06_start_still_ready(&history, start + i * ms) == (i == 100 && span <= 4));
            }
            if (span <= 4) {
                assert(f06_start_still_ready(&history, start + 105U * ms));
                assert(!f06_start_still_ready(&history, start + 105U * ms + 1U));
            }
        }
    }
    f06_start_still_t history = {0};
    for (unsigned i = 0; i <= 100; ++i) {
        const unsigned travel = i < 50U ? i : 100U - i;
        f06_start_still_push(&history, i * ms, (uint16_t)(8000U + travel / 10U), true);
    }
    assert(!f06_start_still_ready(&history, 100U * ms));
    for (unsigned i = 101; i <= 200; ++i) {
        f06_start_still_push(&history, i * ms, 8000U, true);
    }
    assert(f06_start_still_ready(&history, 200U * ms));
    f06_start_still_push(&history, 201U * ms, 8000U, false);
    assert(!f06_start_still_ready(&history, 201U * ms));
    for (unsigned i = 202; i <= 302; ++i) {
        f06_start_still_push(&history, i * ms, 8000U, true);
        assert(f06_start_still_ready(&history, i * ms) == (i == 302));
    }
    f06_start_still_push(&history, 304U * ms, 8000U, true);
    assert(!f06_start_still_ready(&history, 304U * ms));
    puts("F06 start still: wrap, span, movement, stale, invalid and gap PASS");
    return 0;
}
