#include "f06_cal.h"
#include "f06_fixed_pulse.h"
#include "control_config.h"
#include "motor_config.h"
#include "service_encoder.h"
#include <math.h>

#define RAD_PER_COUNT (6.28318530718f / ENCODER_COUNTS_PER_TURN)
#define STEP_RAD 0.261799388f
#define CURRENT_ERROR_A 0.035f

void f06_cal_begin(f06_cal_t *cal, uint32_t now, uint16_t raw, float amps, int8_t direction)
{
    *cal = (f06_cal_t){.startMs = now, .stepMs = now, .origin = raw,
                       .amps = amps, .direction = direction};
}

static cal_result_t accept_position(f06_cal_t *cal, uint32_t now, float position)
{
    if (cal->step == 0U) {
        cal->base = position;
    } else {
        const float delta = (position - cal->previous) * cal->direction * MOTOR_POLE_PAIRS;
        const float expected = cal->step <= 6U ? STEP_RAD : -STEP_RAD;
        const float error = fabsf((position - cal->base) * cal->direction * MOTOR_POLE_PAIRS -
                                  cal->target);
        cal->maxError = fmaxf(cal->maxError, error);
        if (fabsf(delta) < 0.05f) return CAL_NO_MOTION;
        if (delta * expected < 0.0f) return CAL_REVERSED;
        if (fabsf(delta - expected) > CONTROL_F06_ALIGN_ERROR_RAD ||
            error > CONTROL_F06_ALIGN_ERROR_RAD) return CAL_FOLLOWING;
    }
    cal->previous = position;
    const float offset = (cal->origin * RAD_PER_COUNT + position) *
                         cal->direction * MOTOR_POLE_PAIRS - cal->target;
    cal->offsetSin += sinf(offset);
    cal->offsetCos += cosf(offset);
    if (cal->step == CAL_POSITIONS - 1U) {
        const float mean = atan2f(cal->offsetSin, cal->offsetCos);
        if (fabsf(atan2f(sinf(offset - mean), cosf(offset - mean))) >
            CONTROL_F06_ALIGN_ERROR_RAD) return CAL_OFFSET;
        cal->candidate = mean < 0.0f ? mean + 6.28318530718f : mean;
        return CAL_COMPLETE;
    }
    ++cal->step;
    cal->target = (cal->step <= 6U ? cal->step : 12U - cal->step) * STEP_RAD;
    cal->stepMs = now;
    cal->windows = 0U;
    return CAL_RUNNING;
}

cal_result_t f06_cal_update(f06_cal_t *cal, uint32_t now, uint16_t raw,
                            float speed, float d, float q)
{
    if (cal->result != CAL_RUNNING) return cal->result;
    int32_t counts = (int32_t)raw - cal->origin;
    if (counts > ENCODER_COUNTS_PER_TURN / 2) counts -= ENCODER_COUNTS_PER_TURN;
    if (counts < -ENCODER_COUNTS_PER_TURN / 2) counts += ENCODER_COUNTS_PER_TURN;
    const float position = counts * RAD_PER_COUNT;
    /* 独立限制初次吸合、单步和全程，包含回绕。 */
    if (counts >= 640 || counts <= -640 ||
        fabsf(position - cal->previous) >= (cal->step ? 80.0f : 320.0f) * RAD_PER_COUNT) {
        return cal->result = CAL_TRAVEL;
    }
    if (now - cal->stepMs >= CAL_STEP_MS || now - cal->startMs >= CAL_TOTAL_MS)
        return cal->result = CAL_UNSETTLED;
    if (now - cal->startMs < F06_FIXED_RAMP_MS) return CAL_RUNNING;
    if (!cal->samples) {
        cal->windowMs = now;
        cal->min = cal->max = position;
        cal->sum = cal->sumD = cal->sumQ = 0.0f;
    }
    cal->min = fminf(cal->min, position);
    cal->max = fmaxf(cal->max, position);
    cal->sum += position;
    cal->sumD += d;
    cal->sumQ += q;
    ++cal->samples;
    if (now - cal->windowMs < CONTROL_F06_ALIGN_WINDOW_MS) return CAL_RUNNING;

    const uint32_t n = cal->samples;
    cal->samples = 0U;
    if (n < CONTROL_F06_ALIGN_MIN_SAMPLES) return cal->result = CAL_UNSETTLED;
    if (fabsf(cal->sumD / n - cal->amps) > CURRENT_ERROR_A ||
        fabsf(cal->sumQ / n) > CURRENT_ERROR_A) return cal->result = CAL_CURRENT;
    const float mean = cal->sum / n;
    if (!cal->windows) cal->firstMean = mean;
    if (fabsf(speed) > 0.05f || cal->max - cal->min > CONTROL_F06_ALIGN_SPAN_RAD ||
        fabsf(mean - cal->firstMean) > CONTROL_F06_ALIGN_DRIFT_RAD) {
        cal->windows = 0U;
        return CAL_RUNNING;
    }
    if (++cal->windows == CONTROL_F06_ALIGN_WINDOWS)
        cal->result = accept_position(cal, now, mean);
    return cal->result;
}
