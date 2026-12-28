#include "f06_alignment.h"

#include <math.h>
#include <stdbool.h>

#include "control_config.h"
#include "motor_config.h"

static void reset_windows(f06_alignment_t *alignment)
{
    alignment->samples = 0U;
    alignment->stableWindows = 0U;
    alignment->stableSine = 0.0f;
    alignment->stableCosine = 0.0f;
}

static void enter_stage(f06_alignment_t *alignment, f06_alignment_stage_t stage,
                        uint32_t now)
{
    alignment->stage = stage;
    alignment->stageStartMs = now;
    reset_windows(alignment);
}

void f06_alignment_start(f06_alignment_t *alignment, uint32_t now, int8_t direction)
{
    *alignment = (f06_alignment_t){.stage = F06_ALIGN_BASE};
    alignment->direction = direction;
    enter_stage(alignment, F06_ALIGN_BASE, now);
}

static bool collect_stable_position(f06_alignment_t *alignment, uint32_t now,
                                    float position, float rawSine, float rawCosine,
                                    float *mean)
{
    if (alignment->samples == 0U) {
        alignment->windowStartMs = now;
        alignment->windowMin = position;
        alignment->windowMax = position;
        alignment->positionSum = 0.0f;
        alignment->sineSum = 0.0f;
        alignment->cosineSum = 0.0f;
    }
    alignment->windowMin = fminf(alignment->windowMin, position);
    alignment->windowMax = fmaxf(alignment->windowMax, position);
    alignment->positionSum += position;
    alignment->sineSum += rawSine;
    alignment->cosineSum += rawCosine;
    ++alignment->samples;
    if (now - alignment->windowStartMs < CONTROL_F06_ALIGN_WINDOW_MS) {
        return false;
    }

    *mean = alignment->positionSum / (float)alignment->samples;
    if (alignment->samples < CONTROL_F06_ALIGN_MIN_SAMPLES ||
        alignment->windowMax - alignment->windowMin > CONTROL_F06_ALIGN_SPAN_RAD ||
        (alignment->stableWindows != 0U &&
         fabsf(*mean - alignment->firstWindowMean) > CONTROL_F06_ALIGN_DRIFT_RAD)) {
        reset_windows(alignment);
        return false;
    }

    if (alignment->stableWindows == 0U) {
        alignment->firstWindowMean = *mean;
    }
    alignment->stableSine += alignment->sineSum / (float)alignment->samples;
    alignment->stableCosine += alignment->cosineSum / (float)alignment->samples;
    alignment->samples = 0U;
    ++alignment->stableWindows;
    return alignment->stableWindows >= CONTROL_F06_ALIGN_WINDOWS;
}

static float circular_error(float angle)
{
    return fabsf(atan2f(sinf(angle), cosf(angle)));
}

void f06_alignment_update(f06_alignment_t *alignment, uint32_t now, float position,
                          float rawSine, float rawCosine)
{
    if (alignment->stage >= F06_ALIGN_DONE) {
        return;
    }
    const uint32_t elapsed = now - alignment->stageStartMs;
    if (elapsed >= CONTROL_F06_ALIGN_STAGE_MS) {
        alignment->stage = F06_ALIGN_TIMED_OUT;
        return;
    }
    if (alignment->stage == F06_ALIGN_BASE) {
        alignment->currentFraction = fminf(1.0f, (float)elapsed / CONTROL_F06_ALIGN_RAMP_MS);
        if (elapsed < CONTROL_F06_ALIGN_RAMP_MS) {
            return;
        }
    } else {
        const float fraction = fminf(1.0f, (float)elapsed / CONTROL_F06_ALIGN_SWEEP_MS);
        alignment->targetElectrical = CONTROL_F06_ALIGN_TARGET_RAD *
                                       (alignment->stage == F06_ALIGN_OUTBOUND ?
                                        fraction : 1.0f - fraction);
        if (elapsed < CONTROL_F06_ALIGN_SWEEP_MS) {
            return;
        }
    }

    float mean;
    if (!collect_stable_position(alignment, now, position, rawSine, rawCosine, &mean)) {
        return;
    }
    const float rawElectrical = atan2f(alignment->stableSine, alignment->stableCosine);
    const float direction = (float)alignment->direction;
    if (alignment->stage == F06_ALIGN_BASE) {
        alignment->basePosition = mean;
        alignment->baseElectrical = rawElectrical;
        enter_stage(alignment, F06_ALIGN_OUTBOUND, now);
    } else if (alignment->stage == F06_ALIGN_OUTBOUND) {
        const float travel = direction * (mean - alignment->basePosition) * MOTOR_POLE_PAIRS;
        const float offsetError = direction * (rawElectrical - alignment->baseElectrical) -
                                  CONTROL_F06_ALIGN_TARGET_RAD;
        if (fabsf(travel - CONTROL_F06_ALIGN_TARGET_RAD) > CONTROL_F06_ALIGN_ERROR_RAD ||
            circular_error(offsetError) > CONTROL_F06_ALIGN_ERROR_RAD) {
            alignment->stage = F06_ALIGN_REJECTED;
            return;
        }
        alignment->outboundElectrical = rawElectrical;
        enter_stage(alignment, F06_ALIGN_RETURN, now);
    } else {
        const float returnError = fabsf(mean - alignment->basePosition) * MOTOR_POLE_PAIRS;
        const float offsetError = direction * (alignment->outboundElectrical - rawElectrical) -
                                  CONTROL_F06_ALIGN_TARGET_RAD;
        if (returnError > CONTROL_F06_ALIGN_ERROR_RAD ||
            circular_error(offsetError) > CONTROL_F06_ALIGN_ERROR_RAD) {
            alignment->stage = F06_ALIGN_REJECTED;
            return;
        }
        alignment->referenceRawElectrical = rawElectrical;
        alignment->stage = F06_ALIGN_DONE;
    }
}
