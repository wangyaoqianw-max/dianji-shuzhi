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
    const uint32_t counts = ENCODER_COUNTS_PER_TURN;
    assert(!f06_fixed_displaced(16380U, 27U, counts));
    assert(f06_fixed_displaced(16380U, 28U, counts));
    assert(!f06_fixed_displaced(28U, 16381U, counts));
    assert(f06_fixed_displaced(28U, 16380U, counts));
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
