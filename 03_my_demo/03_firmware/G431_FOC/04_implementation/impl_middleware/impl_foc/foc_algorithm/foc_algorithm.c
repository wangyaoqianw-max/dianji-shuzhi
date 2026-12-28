#include "foc_algorithm.h"

#include <float.h>
#include <math.h>

#define FOC_SQRT3 1.7320508075688772f

foc_alphabeta_t foc_clarke(foc_abc_t phase)
{
    const foc_alphabeta_t stationary = {
        (2.0f * phase.a - phase.b - phase.c) / 3.0f,
        (phase.b - phase.c) / FOC_SQRT3,
    };
    return stationary;
}

foc_dq_t foc_park(foc_alphabeta_t stationary, float electrical_angle_rad)
{
    const float cosine = cosf(electrical_angle_rad);
    const float sine = sinf(electrical_angle_rad);
    return foc_park_sincos(stationary, sine, cosine);
}

foc_dq_t foc_park_sincos(foc_alphabeta_t stationary, float sine, float cosine)
{
    const foc_dq_t rotating = {
        stationary.alpha * cosine + stationary.beta * sine,
        stationary.beta * cosine - stationary.alpha * sine,
    };
    return rotating;
}

foc_alphabeta_t foc_inverse_park(foc_dq_t rotating, float electrical_angle_rad)
{
    const float cosine = cosf(electrical_angle_rad);
    const float sine = sinf(electrical_angle_rad);
    return foc_inverse_park_sincos(rotating, sine, cosine);
}

foc_alphabeta_t foc_inverse_park_sincos(foc_dq_t rotating, float sine, float cosine)
{
    const foc_alphabeta_t stationary = {
        rotating.d * cosine - rotating.q * sine,
        rotating.d * sine + rotating.q * cosine,
    };
    return stationary;
}

bool foc_svpwm(foc_alphabeta_t voltage, float bus_voltage, foc_svpwm_result_t *result)
{
    const foc_svpwm_result_t neutral = {{0.5f, 0.5f, 0.5f}, 0.0f};
    *result = neutral;
    if (!(bus_voltage > 0.0f && bus_voltage <= FLT_MAX &&
          fabsf(voltage.alpha) <= FLT_MAX && fabsf(voltage.beta) <= FLT_MAX)) {
        return false;
    }

    const float a = voltage.alpha;
    const float b = -0.5f * voltage.alpha + (0.5f * FOC_SQRT3) * voltage.beta;
    const float c = -0.5f * voltage.alpha - (0.5f * FOC_SQRT3) * voltage.beta;
    const float maximum = fmaxf(a, fmaxf(b, c));
    const float minimum = fminf(a, fminf(b, c));
    const float span = maximum - minimum;
    if (!(span <= FLT_MAX)) {
        return false;
    }

    /* 限制三相电压跨度，按比例缩放以保留矢量方向。 */
    const bool limited = span > bus_voltage;
    const float normalization = limited ? span : bus_voltage;
    const float midpoint = 0.5f * maximum + 0.5f * minimum;
    result->duty.a = fminf(1.0f, fmaxf(0.0f, 0.5f + (a - midpoint) / normalization));
    result->duty.b = fminf(1.0f, fmaxf(0.0f, 0.5f + (b - midpoint) / normalization));
    result->duty.c = fminf(1.0f, fmaxf(0.0f, 0.5f + (c - midpoint) / normalization));
    result->voltage_scale = limited ? bus_voltage / span : 1.0f;
    return true;
}
