#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "f06_cal.h"

static void simulate(int sign, int motion, cal_result_t expected)
{
    f06_cal_t cal;
    const uint32_t start = UINT32_MAX - 400U;
    f06_cal_begin(&cal, start, 16370U, 0.1f, sign);
    for (unsigned t = 0; t <= CAL_TOTAL_MS && cal.result == CAL_RUNNING; ++t) {
        int counts = (int)roundf(cal.target * 16384.0f / (14.0f * 6.28318530718f));
        if (motion == 0) counts = 0;
        if (motion == 2) counts = (int)t / 150;
        if (motion == 3) counts = -counts;
        if (motion == 4) counts = 321;
        if (motion == 5 && cal.step == 12) counts = 30;
        if (motion == 6) counts /= 2;
        const uint16_t raw = (uint16_t)((16370 + sign * counts) & 16383);
        f06_cal_update(&cal, start + t, raw, 0, motion == 7 ? 0.0f : 0.1f, 0);
    }
    assert(cal.result == expected);
    if (expected == CAL_COMPLETE) {
        assert(cal.step == 12);
        assert(fabsf(sinf(cal.candidate + sign * 14 * 14 * 6.28318530718f / 16384)) < 0.004f);
    }
    assert(f06_cal_update(&cal, start + 16000, 0, 0, 0, 0) == expected);
}

int main(void)
{
    simulate(1, 1, CAL_COMPLETE);
    simulate(-1, 1, CAL_COMPLETE);
    simulate(1, 0, CAL_NO_MOTION);
    simulate(1, 2, CAL_UNSETTLED);
    simulate(1, 3, CAL_REVERSED);
    simulate(1, 4, CAL_TRAVEL);
    simulate(1, 5, CAL_FOLLOWING);
    simulate(1, 6, CAL_FOLLOWING);
    simulate(1, 7, CAL_CURRENT);
    puts("F06 step scan: signed wrap, stall, creep, reversal, travel, return, ratio, current PASS");
    return 0;
}
