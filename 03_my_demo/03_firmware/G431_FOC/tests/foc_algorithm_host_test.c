#include "foc_algorithm.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void expect_near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 1e-5f);
}

int main(void)
{
    const float quarter_turn = 1.5707963267948966f;
    foc_alphabeta_t stationary = foc_clarke((foc_abc_t){2.0f, -1.0f, -1.0f});
    expect_near(stationary.alpha, 2.0f);
    expect_near(stationary.beta, 0.0f);

    foc_dq_t rotating = foc_park(stationary, 0.0f);
    expect_near(rotating.d, 2.0f);
    expect_near(rotating.q, 0.0f);
    rotating = foc_park(stationary, quarter_turn);
    expect_near(rotating.d, 0.0f);
    expect_near(rotating.q, -2.0f);
    stationary = foc_clarke((foc_abc_t){0.0f, 1.0f, -1.0f});
    expect_near(stationary.alpha, 0.0f);
    expect_near(stationary.beta, 1.154700538f);
    rotating = foc_park(stationary, -quarter_turn);
    expect_near(rotating.d, -1.154700538f);
    expect_near(rotating.q, 0.0f);
    puts("E01 Clarke/Park: PASS");

    stationary = foc_inverse_park((foc_dq_t){3.0f, 4.0f}, quarter_turn);
    expect_near(stationary.alpha, -4.0f);
    expect_near(stationary.beta, 3.0f);
    rotating = foc_park(stationary, quarter_turn);
    expect_near(rotating.d, 3.0f);
    expect_near(rotating.q, 4.0f);
    puts("E02 inverse Park: PASS");

    foc_svpwm_result_t pwm;
    assert(foc_svpwm((foc_alphabeta_t){0.0f, 0.0f}, 24.0f, &pwm));
    expect_near(pwm.duty.a, 0.5f);
    expect_near(pwm.duty.b, 0.5f);
    expect_near(pwm.duty.c, 0.5f);
    assert(foc_svpwm((foc_alphabeta_t){8.0f, 0.0f}, 24.0f, &pwm));
    expect_near(pwm.duty.a, 0.75f);
    expect_near(pwm.duty.b, 0.25f);
    expect_near(pwm.duty.c, 0.25f);
    expect_near(pwm.voltage_scale, 1.0f);
    assert(foc_svpwm((foc_alphabeta_t){0.0f, 6.92820323f}, 24.0f, &pwm));
    expect_near(pwm.duty.a, 0.5f);
    expect_near(pwm.duty.b, 0.75f);
    expect_near(pwm.duty.c, 0.25f);
    assert(foc_svpwm((foc_alphabeta_t){20.0f, 0.0f}, 24.0f, &pwm));
    expect_near(pwm.duty.a, 1.0f);
    expect_near(pwm.duty.b, 0.0f);
    expect_near(pwm.duty.c, 0.0f);
    expect_near(pwm.voltage_scale, 0.8f);
    assert(!foc_svpwm((foc_alphabeta_t){8.0f, 0.0f}, 0.0f, &pwm));
    expect_near(pwm.duty.a, 0.5f);
    expect_near(pwm.duty.b, 0.5f);
    expect_near(pwm.duty.c, 0.5f);
    expect_near(pwm.voltage_scale, 0.0f);
    puts("E03 SVPWM and voltage limiting: PASS");
    return 0;
}
