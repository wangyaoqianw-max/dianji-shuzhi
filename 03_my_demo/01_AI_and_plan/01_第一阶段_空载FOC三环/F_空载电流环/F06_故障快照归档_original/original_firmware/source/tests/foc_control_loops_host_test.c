#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "foc_control.h"

static void expect_near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 1e-6f);
}

int main(void)
{
    foc_control_t control = {
        .id = {.kp = 1.0f, .ki = 1.0f},
        .iq = {.kp = 1.0f, .ki = 1.0f},
        .speed = {.kp = 0.5f, .ki = 1.0f},
        .positionKp = 2.0f,
        .iqLimitA = 1.0f,
        .speedLimitRadS = 3.0f,
    };
    const foc_feedback_t feedback = {.angleCosine = 1.0f, .busV = 24.0f};
    foc_control_command_t command = {
        .enabledLoops = FOC_LOOP_CURRENT,
        .idA = 2.0f,
        .iqA = -2.0f,
        .speedRadS = 1.0f,
        .positionRad = 0.25f,
    };
    foc_svpwm_result_t pwm;

    assert(foc_control_step(&control, &command, &feedback, &pwm));
    expect_near(control.id.integral, 0.0001f);
    expect_near(control.iqTargetA, -1.0f);
    expect_near(control.iq.integral, -0.0001f);
    expect_near(control.speedTargetRadS, 0.0f);
    assert(pwm.duty.a != pwm.duty.b);
    command.iqA = -0.5f;
    assert(foc_control_step(&control, &command, &feedback, &pwm));
    expect_near(control.iq.integral, -0.00015f);
    assert(control.tick == 2U);

    command.enabledLoops |= FOC_LOOP_SPEED;
    assert(foc_control_step(&control, &command, &feedback, &pwm));
    assert(control.tick == 1U);
    expect_near(control.speedTargetRadS, 1.0f);
    expect_near(control.iqTargetA, 0.501f);
    expect_near(control.id.integral, 0.0f);
    expect_near(control.iq.integral, 0.0000501f);
    command.speedRadS = 2.0f;
    for (unsigned int tick = 1U; tick < 10U; ++tick) {
        assert(foc_control_step(&control, &command, &feedback, &pwm));
        expect_near(control.iqTargetA, 0.501f);
    }
    assert(foc_control_step(&control, &command, &feedback, &pwm));
    expect_near(control.iqTargetA, 1.0f);

    command.enabledLoops |= FOC_LOOP_POSITION;
    assert(foc_control_step(&control, &command, &feedback, &pwm));
    assert(control.tick == 1U);
    expect_near(control.speedTargetRadS, 0.5f);
    expect_near(control.speed.integral, 0.0005f);
    expect_near(control.iqTargetA, 0.2505f);
    command.positionRad = -0.25f;
    for (unsigned int tick = 1U; tick < 50U; ++tick) {
        assert(foc_control_step(&control, &command, &feedback, &pwm));
        expect_near(control.speedTargetRadS, 0.5f);
    }
    assert(foc_control_step(&control, &command, &feedback, &pwm));
    expect_near(control.speedTargetRadS, -0.5f);
    assert(control.iqTargetA < 0.0f);

    command.enabledLoops = FOC_LOOP_CURRENT;
    assert(foc_control_step(&control, &command, &feedback, &pwm));
    assert(control.tick == 1U);
    expect_near(control.speedTargetRadS, 0.0f);
    expect_near(control.speed.integral, 0.0f);
    expect_near(control.iqTargetA, -0.5f);
    expect_near(control.iq.integral, -0.00005f);

    const unsigned int invalidLoops[] = {
        FOC_LOOP_SPEED,
        FOC_LOOP_POSITION,
        FOC_LOOP_SPEED | FOC_LOOP_POSITION,
        FOC_LOOP_CURRENT | FOC_LOOP_POSITION,
        8U,
    };
    const float dutyA = pwm.duty.a;
    for (unsigned int i = 0U; i < sizeof(invalidLoops) / sizeof(invalidLoops[0]); ++i) {
        command.enabledLoops = invalidLoops[i];
        assert(!foc_control_step(&control, &command, &feedback, &pwm));
        assert(control.activeLoops == FOC_LOOP_CURRENT && control.tick == 1U);
        expect_near(control.iq.integral, -0.00005f);
        expect_near(pwm.duty.a, dutyA);
    }

    command.enabledLoops = 0U;
    assert(!foc_control_step(&control, &command, &feedback, &pwm));
    assert(control.activeLoops == 0U && control.tick == 0U);
    expect_near(control.id.integral, 0.0f);
    expect_near(control.iq.integral, 0.0f);
    expect_near(control.speed.integral, 0.0f);
    expect_near(control.iqTargetA, 0.0f);
    expect_near(pwm.duty.a, dutyA);

    command.enabledLoops = FOC_LOOP_CURRENT | FOC_LOOP_SPEED;
    command.speedRadS = 0.5f;
    assert(foc_control_step(&control, &command, &feedback, &pwm));
    assert(control.tick == 1U);
    expect_near(control.iqTargetA, 0.2505f);
    puts("FOC loop combinations, references, dividers and transitions: PASS");
    return 0;
}
