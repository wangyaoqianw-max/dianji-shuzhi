#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "foc_control.h"
#include "platform_pwm.h"
#include "service_motor.h"

uint32_t platform_time_now_cycles(void)
{
    return 0U;
}

bool platform_pwm_is_test_running(void)
{
    return true;
}

platform_pwm_commit_result_t platform_pwm_stage_duty(float dutyA, float dutyB, float dutyC)
{
    (void)dutyA;
    (void)dutyB;
    (void)dutyC;
    return PLATFORM_PWM_COMMIT_OK;
}

int main(void)
{
    const uint16_t offsets[3] = {2043, 2044, 2043};
    const uint16_t raw[3] = {2053, 2039, 2046};
    float amps[3];
    const float scale = 3.3f / (4096.0f * 0.005f * 20.0f);

    service_motor_set_current_offsets(offsets);
    service_motor_convert_current(offsets, amps);
    assert(amps[0] == 0.0f && amps[1] == 0.0f && amps[2] == 0.0f);
    service_motor_convert_current(raw, amps);
    assert(fabsf(amps[0] - (-10.0f * scale)) < 1e-8f);
    assert(fabsf(amps[1] - (5.0f * scale)) < 1e-8f);
    assert(fabsf(amps[2] - (-3.0f * scale)) < 1e-8f);
    puts("three-phase current sign inversion: PASS");
    return 0;
}
