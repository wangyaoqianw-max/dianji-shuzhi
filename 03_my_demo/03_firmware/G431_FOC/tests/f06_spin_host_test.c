#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "control_config.h"
#include "f06_spin.h"
#include "motor_config.h"

static void test_following(int8_t direction)
{
    f06_spin_t spin;
    f06_spin_start(&spin, direction);
    const uint32_t hold = CONTROL_F06_SPIN_HOLD_MS;
    const uint32_t accel = CONTROL_F06_SPIN_ACCEL_MS;
    const float speed = CONTROL_F06_SPIN_OUTPUT_RAD_S * MOTOR_GEAR_RATIO;
    const float start = 6.2f;
    const float initialPosition = start + 0.12f;
    assert(f06_spin_update(&spin, 0U, initialPosition) == F06_SPIN_RUNNING);
    assert(spin.currentFraction == 0.0f);
    assert(f06_spin_update(&spin, CONTROL_F06_ALIGN_RAMP_MS / 2U, initialPosition) == F06_SPIN_RUNNING);
    assert(fabsf(spin.currentFraction - 0.5f) < 1e-6f);
    assert(!spin.originCaptured && spin.commandTravelRad == 0.0f);
    assert(f06_spin_update(&spin, hold, start) == F06_SPIN_RUNNING);
    assert(spin.originCaptured && spin.originRad == start && spin.currentFraction == 1.0f);
    assert(f06_spin_update(&spin, hold + accel, start) == F06_SPIN_RUNNING);
    assert(fabsf(spin.commandTravelRad - speed * (float)accel * 0.0005f) < 1e-6f);
    assert(f06_spin_update(&spin, hold + accel + 500U, start) == F06_SPIN_RUNNING);
    assert(fabsf(spin.commandTravelRad - speed * ((float)accel * 0.0005f + 0.5f)) < 1e-6f);

    uint32_t now = hold + accel + 501U;
    f06_spin_result_t result;
    do {
        const float simulatedRotor = start + (float)direction * spin.commandTravelRad;
        result = f06_spin_update(&spin, now, simulatedRotor);
        ++now;
    } while (result == F06_SPIN_RUNNING);
    assert(result == F06_SPIN_DONE && now < CONTROL_F06_SPIN_TIMEOUT_MS);
    assert(spin.commandTravelRad >= CONTROL_F06_SPIN_TRAVEL_RAD);
    printf("direction %+d: rotation completed at %u ms\n", direction, (unsigned int)(now - 1U));
}

int main(void)
{
    test_following(1);
    test_following(-1);

    f06_spin_t spin;
    f06_spin_start(&spin, 1);
    const uint32_t hold = CONTROL_F06_SPIN_HOLD_MS;
    const uint32_t timeout = CONTROL_F06_SPIN_TIMEOUT_MS;
    const float start = 3.0f;
    assert(f06_spin_update(&spin, hold, start) == F06_SPIN_RUNNING);
    assert(f06_spin_update(&spin, timeout - 1U, start) == F06_SPIN_RUNNING);
    assert(spin.commandTravelRad > CONTROL_F06_SPIN_TRAVEL_RAD);
    assert(f06_spin_update(&spin, timeout - 1U, start + CONTROL_F06_SPIN_TRAVEL_RAD - 0.001f)
           == F06_SPIN_RUNNING);
    assert(f06_spin_update(&spin, timeout, start) == F06_SPIN_TIMEOUT);
    assert(f06_spin_update(&spin, timeout, start + CONTROL_F06_SPIN_TRAVEL_RAD + 0.001f)
           == F06_SPIN_TIMEOUT);

    f06_spin_start(&spin, 1);
    assert(f06_spin_update(&spin, hold, start) == F06_SPIN_RUNNING);
    assert(f06_spin_update(&spin, hold + 1U, start - 0.02f) == F06_SPIN_RUNNING);
    assert(f06_spin_update(&spin, hold + 2U, start - CONTROL_F06_SPIN_REVERSE_RAD - 0.001f)
           == F06_SPIN_REVERSED);
    puts("actual turn count, stall timeout and reverse travel: PASS");
    return 0;
}
