#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "f06_fixed_pulse.h"
#include "service_command.h"
#include "service_encoder.h"

int main(void)
{
    const int32_t packed = 300 | (3 << 9) | (500 << 12);
    uint8_t frame[SERVICE_COMMAND_BYTES];
    service_command_t decoded;
    f06_fixed_pulse_t pulse;
    service_command_encode(frame, (service_command_t){.opcode = 0x1C, .sequence = 7, .value = packed});
    assert(service_command_decode(frame, &decoded));
    assert(decoded.opcode == 0x1C && decoded.sequence == 7 && decoded.value == packed);
    assert(f06_fixed_decode((uint32_t)decoded.value, &pulse));
    assert(pulse.angleDeg == 300 && pulse.currentMa == 300 && pulse.holdMs == 500);
    assert(f06_fixed_decode(359U | (1U << 9) | (1U << 12), &pulse));
    assert(!f06_fixed_decode(360U | (1U << 9) | (1U << 12), &pulse));
    assert(!f06_fixed_decode(1U << 12, &pulse));
    assert(!f06_fixed_decode((4U << 9) | (1U << 12), &pulse));
    assert(!f06_fixed_decode((5U << 9) | (1U << 12), &pulse));
    assert(!f06_fixed_decode((6U << 9) | (1U << 12), &pulse));
    assert(!f06_fixed_decode(1U << 9, &pulse));
    assert(!f06_fixed_decode((1U << 9) | (501U << 12), &pulse));
    assert(!f06_fixed_decode(UINT32_MAX, &pulse));
    const uint32_t stepCommand = F06_FIXED_STEP_FLAG | (3U << 21U) |
                                 (F06_FIXED_STEP_HOLD_MS << 12U) | 90U;
    assert(f06_fixed_decode(stepCommand, &pulse) && pulse.stepSequence);
    assert(!f06_fixed_decode(stepCommand + 1U, &pulse));
    assert(!f06_fixed_decode(stepCommand + (1U << 12U), &pulse));
    const uint32_t sweepCommand = (stepCommand & ~F06_FIXED_STEP_FLAG) | F06_FIXED_SWEEP_FLAG;
    assert(f06_fixed_decode(sweepCommand, &pulse) && pulse.sweepSequence);
    assert(!f06_fixed_decode(sweepCommand | F06_FIXED_STEP_FLAG, &pulse));
    assert(fabsf(f06_fixed_sweep_angle(100U) - 90.0f) < 0.001f);
    assert(fabsf(f06_fixed_sweep_angle(250U) - 150.0f) < 0.001f);
    assert(fabsf(f06_fixed_sweep_angle(300U) - 150.0f) < 0.001f);
    assert(fabsf(f06_fixed_sweep_angle(450U) - 90.0f) < 0.001f);
    assert(fabsf(f06_long_sweep_angle(600U) - 90.0f) < 0.001f);
    assert(fabsf(f06_long_sweep_angle(750U) - 150.0f) < 0.001f);
    assert(fabsf(f06_long_sweep_angle(2999U) - 150.0f) < 0.001f);
    assert(f06_bidirectional_angle(599U) == 90.0f);
    assert(f06_bidirectional_angle(600U) == 150.0f);
    assert(f06_bidirectional_angle(1200U) == 210.0f);
    assert(f06_bidirectional_angle(1800U) == 150.0f);
    assert(f06_bidirectional_angle(2999U) == 150.0f);
    const uint32_t stepAngles[] = {90U, 135U, 180U, 225U, 180U, 135U, 90U};
    for (uint32_t step = 0U; step < 7U; ++step) {
        const uint32_t start = F06_FIXED_RAMP_MS + (step * F06_FIXED_STEP_HOLD_MS + 6U) / 7U;
        assert(f06_fixed_step_angle(start) == stepAngles[step]);
        if (step != 0U) assert(f06_fixed_step_angle(start - 1U) == stepAngles[step - 1U]);
    }
    for (uint32_t level = 1U; level <= 3U; ++level) {
        assert(f06_fixed_decode((level << 21U) | (500U << 12U) | 90U, &pulse));
        assert(pulse.currentMa == 250U * (level + 1U));
        if (level < 3U) assert(!f06_fixed_decode((level << 21U) | (1U << 12U) | (1U << 9U), &pulse));
    }
    assert(f06_fixed_decode((3U << 21U) | (1U << 9U) | (1U << 12U), &pulse) && pulse.currentMa == 1250U);
    assert(f06_fixed_decode((3U << 21U) | (2U << 9U) | (1U << 12U), &pulse) && pulse.currentMa == 1500U);
    assert(f06_closed_bidirectional_angle(2399U) == 150.0f);
    assert(f06_closed_bidirectional_angle(2400U) == 90.0f);
    const uint32_t mapCommand = F06_FIXED_SWEEP_FLAG | (3U << 21U) |
        (2U << 9U) | (F06_FIXED_MAP_240_SELECTOR << 12U) | 90U;
    assert(f06_fixed_decode(mapCommand, &pulse) && pulse.sweepSequence && pulse.currentMa == 1500U);
    assert(!f06_fixed_decode(mapCommand - (1U << 9U), &pulse));
    assert(!f06_fixed_decode(mapCommand - (2U << 9U), &pulse));
    const float mapAngles[] = {90, 150, 210, 270, 330, 270, 210, 150, 90};
    for (uint32_t step = 0U; step < 9U; ++step) {
        const uint32_t start = step == 0U ? 0U : 600U + (step - 1U) * 300U;
        const uint32_t end = 600U + step * 300U;
        assert(f06_map_240_angle(start) == mapAngles[step]);
        assert(f06_map_240_angle(end - 1U) == mapAngles[step]);
    }
    assert(F06_FIXED_MAP_240_TOTAL_MS == 3000U);
    assert(f06_map_240_angle(3000U) == 90.0f);
    assert(f06_fixed_decode(mapCommand + (1U << 12U), &pulse) && pulse.currentMa == 1500U);
    assert(!f06_fixed_decode(mapCommand + (1U << 12U) - (1U << 9U), &pulse));
    const float cycleAngles[] = {90, 150, 210, 270, 330, 390, 450, 390, 330, 270, 210, 150, 90};
    for (uint32_t step = 0U; step < 13U; ++step) {
        const uint32_t start = step == 0U ? 0U : 600U + (step - 1U) * 200U;
        assert(f06_map_360_angle(start) == cycleAngles[step]);
        assert(f06_map_360_angle(599U + step * 200U) == cycleAngles[step]);
    }
    assert(f06_map_360_angle(3000U) == 90.0f);
    assert(f06_fixed_decode(mapCommand + (2U << 12U), &pulse) && pulse.currentMa == 1500U);
    assert(f06_map_360_angle(F06_FIXED_TURN_SEGMENT_MS - 1U) == 450.0f);
    assert(f06_turn_delta(16380U, 4U) == 8);
    assert(f06_turn_delta(4U, 16380U) == -8);
    f06_scan_guard_t guard = {0};
    for (uint32_t ms = 500U; ms < 600U; ++ms)
        assert(f06_scan_guard_update(&guard, 16300U, 16U, ms));
    assert(f06_scan_guard_update(&guard, 16300U, 16U, 600U));
    assert(guard.ready && guard.reference == 16U);
    assert(f06_scan_guard_update(&guard, 16300U, 1419U, 601U));
    assert(!f06_scan_guard_update(&guard, 16300U, 1420U, 602U));
    guard = (f06_scan_guard_t){0};
    assert(f06_scan_guard_update(&guard, 0U, 639U, 100U));
    assert(f06_scan_guard_update(&guard, 0U, 16384U - 639U, 101U));
    assert(!f06_scan_guard_update(&guard, 0U, 640U, 102U));
    assert(!f06_scan_guard_update(&guard, 0U, 16384U - 640U, 103U));
    assert(!f06_scan_guard_update(&guard, 0U, 0U, 600U));
    guard = (f06_scan_guard_t){0};
    for (uint32_t ms = 510U; ms < 600U; ++ms)
        assert(f06_scan_guard_update(&guard, 0U, 0U, ms));
    assert(!f06_scan_guard_update(&guard, 0U, 0U, 600U));
    guard = (f06_scan_guard_t){0};
    for (uint32_t ms = 500U; ms < 600U; ++ms)
        assert(f06_scan_guard_update(&guard, 0U, ms == 550U ? 5U : 0U, ms));
    assert(!f06_scan_guard_update(&guard, 0U, 0U, 600U));
    guard = (f06_scan_guard_t){.ready = true, .reference = 500U};
    assert(!f06_scan_guard_update(&guard, 0U, 1792U, 700U));
    int32_t turnPosition = 0;
    uint16_t raw = 10330U;
    for (unsigned i = 0U; i < 14U; ++i) {
        const uint16_t next = (raw + 1170U) % 16384U;
        turnPosition += f06_turn_delta(raw, next);
        raw = next;
    }
    assert(turnPosition == 16380 && !f06_turn_outside(turnPosition));
    assert(!f06_turn_outside(17199) && f06_turn_outside(17200));
    assert(!f06_turn_outside(-1023) && f06_turn_outside(-1024));
    assert(!f06_map_360_displaced(16380U, 1339U, ENCODER_COUNTS_PER_TURN));
    assert(f06_map_360_displaced(16380U, 1340U, ENCODER_COUNTS_PER_TURN));
    assert(!f06_map_360_displaced(1340U, 16381U, ENCODER_COUNTS_PER_TURN));
    assert(f06_map_360_displaced(1340U, 16380U, ENCODER_COUNTS_PER_TURN));
    const uint32_t counts = ENCODER_COUNTS_PER_TURN;
    assert(!f06_fixed_displaced(16380U, 27U, counts, 300U));
    assert(f06_fixed_displaced(16380U, 28U, counts, 300U));
    assert(!f06_fixed_displaced(28U, 16381U, counts, 300U));
    assert(f06_fixed_displaced(28U, 16380U, counts, 300U));
    assert(!f06_fixed_displaced(16380U, 1019U, counts, 500U));
    assert(f06_fixed_displaced(16380U, 1020U, counts, 500U));
    assert(!f06_fixed_displaced(1020U, 16381U, counts, 750U));
    assert(f06_fixed_displaced(1020U, 16380U, counts, 750U));
    assert(f06_fixed_displaced(1020U, 16380U, counts, 1000U));
    assert(f06_fixed_current(300U, 0U) == 0.0f);
    assert(fabsf(f06_fixed_current(300U, 50U) - 0.15f) < 1e-6f);
    assert(fabsf(f06_fixed_current(300U, 100U) - 0.3f) < 1e-6f);
    assert(fabsf(f06_fixed_current(300U, 599U) - 0.3f) < 1e-6f);
    assert(!f06_fixed_hold_done(500U, 599U));
    assert(f06_fixed_hold_done(500U, 600U));
    assert(f06_fixed_hold_done(1U, 101U));
    puts("F06 fixed pulse protocol, ramp, hold and displacement: PASS");
    return 0;
}
