#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "foc_control.h"
#include "platform_pwm.h"
#include "service_motor.h"

static uint32_t g_now;
static uint32_t g_stageCalls;
static float g_lastDuty[3];

uint32_t platform_time_now_cycles(void)
{
    return g_now++;
}

bool platform_pwm_is_test_running(void)
{
    return true;
}

platform_pwm_commit_result_t platform_pwm_stage_duty(float dutyA, float dutyB, float dutyC)
{
    g_lastDuty[0] = dutyA;
    g_lastDuty[1] = dutyB;
    g_lastDuty[2] = dutyC;
    ++g_stageCalls;
    return PLATFORM_PWM_COMMIT_OK;
}

static int ccr_offset(float duty)
{
    return (int)lroundf(duty * 4250.0f) - 2125;
}

int main(void)
{
    static const int expected[][3] = {
        {0, 0, 0}, {2, -2, -2}, {0, 0, 0}, {-2, 2, -2}, {0, 0, 0},
        {-2, -2, 2}, {0, 0, 0}, {-2, 2, 2}, {0, 0, 0},
    };
    static const uint32_t lengths[] = {1600, 1600, 800, 1600, 800, 1600, 800, 1600, 1600};
    const uint16_t raw[3] = {2042, 2043, 2043};
    float status[SERVICE_MOTOR_STATUS_CHANNELS];
    uint32_t seen[9] = {0};

    service_motor_set_bus(24.0f, true);
    service_motor_set_powered(true);
    service_motor_start_sign_diagnostic();
    for (uint32_t i = 0; i < 12000; ++i) {
        assert(service_motor_on_sample(raw));
        service_motor_read_status(status);
        const int stage = (int)status[1];
        assert(stage >= 0 && stage < 9);
        assert(ccr_offset(g_lastDuty[0]) == expected[stage][0]);
        assert(ccr_offset(g_lastDuty[1]) == expected[stage][1]);
        assert(ccr_offset(g_lastDuty[2]) == expected[stage][2]);
        ++seen[stage];
        assert(service_motor_sign_diagnostic_is_done() == (i + 1 == 12000));
    }
    assert(g_stageCalls == 12000);
    for (unsigned int i = 0; i < 9; ++i) {
        assert(seen[i] == lengths[i]);
    }
    service_motor_set_powered(false);

    /* Over-current during the diagnostic must be rejected before any new duty. */
    service_motor_set_powered(true);
    service_motor_start_sign_diagnostic();
    const uint16_t overCurrent[3] = {2092, 2043, 2043};
    const uint32_t callsBefore = g_stageCalls;
    assert(!service_motor_on_sample(overCurrent));
    assert(g_stageCalls == callsBefore);
    puts("sign diagnostic sequence and over-current guard: PASS");
    return 0;
}
