/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file foc_control.c
 * @brief 实现无 HAL 依赖的三环控制计算。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#include "foc_control.h"

#include <math.h>
#include <stddef.h>

#include "board_config.h"

#define FOC_SPEED_DIVIDER 10U
#define FOC_POSITION_DIVIDER 50U
#define FOC_DT_S (1.0f / (float)BOARD_CURRENT_SAMPLE_HZ)

static float foc_clamp(float value, float limit)
{
    return fminf(limit, fmaxf(-limit, value));
}

static float foc_pi_step(foc_pi_t *pi, float error, float dtS, float limit
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
                         , unsigned int *flags, unsigned int bit
#endif
                         )
{
    const float nextIntegral = pi->integral + pi->ki * dtS * error;
    const float output = pi->kp * error + nextIntegral;
    const float clipped = foc_clamp(output, limit);
    const bool integrate = output == clipped || output * error < 0.0f;
    if (integrate) {
        pi->integral = nextIntegral;
    }
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
    if (flags != NULL && output != clipped) {
        *flags |= bit;
        if (!integrate) *flags |= bit << 2U;
    }
#endif
    return clipped;
}

bool foc_control_step(foc_control_t *control, const foc_control_command_t *command,
                      const foc_feedback_t *feedback,
                      foc_svpwm_result_t *pwm)
{
    const unsigned int loops = command->enabledLoops;
    const unsigned int speedLoops = FOC_LOOP_CURRENT | FOC_LOOP_SPEED;
    const unsigned int positionLoops = speedLoops | FOC_LOOP_POSITION;
    if (loops != 0U && loops != FOC_LOOP_CURRENT && loops != speedLoops &&
        loops != positionLoops) {
        return false;
    }
    if (loops != control->activeLoops) {
        control->id.integral = 0.0f;
        control->iq.integral = 0.0f;
        control->speed.integral = 0.0f;
        control->speedTargetRadS = 0.0f;
        control->iqTargetA = 0.0f;
        control->tick = 0U;
        control->activeLoops = loops;
    }
    if (loops == 0U || !(feedback->busV > 0.0f)) {
        return false;
    }

    const unsigned int tick = control->tick++;
    if ((loops & FOC_LOOP_POSITION) != 0U) {
        if (tick % FOC_POSITION_DIVIDER == 0U) {
            control->speedTargetRadS = foc_clamp(
                control->positionKp * (command->positionRad - feedback->positionRad),
                control->speedLimitRadS);
        }
    } else if ((loops & FOC_LOOP_SPEED) != 0U) {
        control->speedTargetRadS = foc_clamp(command->speedRadS, control->speedLimitRadS);
    }
    float idTargetA = 0.0f;
    if ((loops & FOC_LOOP_SPEED) == 0U) {
        idTargetA = foc_clamp(command->idA, control->iqLimitA);
        control->iqTargetA = foc_clamp(command->iqA, control->iqLimitA);
    } else if (tick % FOC_SPEED_DIVIDER == 0U) {
        control->iqTargetA = foc_pi_step(&control->speed,
            control->speedTargetRadS - feedback->speedRadS,
            FOC_DT_S * FOC_SPEED_DIVIDER, control->iqLimitA
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
            , NULL, 0U
#endif
            );
    }

    /* 主循环按角度样本计算一次正余弦，本拍两个变换共用。 */
    const float sine = feedback->angleSine;
    const float cosine = feedback->angleCosine;
    const foc_dq_t current = foc_park_sincos(foc_clarke(feedback->currentA), sine, cosine);
    const float voltageLimit = 0.57735026919f * feedback->busV;
    const float idIntegral = control->id.integral;
    const float iqIntegral = control->iq.integral;
    const float idError = idTargetA - current.d;
    const float iqError = control->iqTargetA - current.q;
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
    unsigned int *flags = control->observeCurrent ? &control->currentLimitFlags : NULL;
    if (flags != NULL) {
        *flags = 0U;
        control->observedCurrent = current;
    }
#endif
    foc_dq_t voltage = {
        foc_pi_step(&control->id, idError, FOC_DT_S, voltageLimit
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
                    , flags, 1U
#endif
                    ),
        foc_pi_step(&control->iq, iqError, FOC_DT_S, voltageLimit
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
                    , flags, 2U
#endif
                    ),
    };
    const float magnitude = sqrtf(voltage.d * voltage.d + voltage.q * voltage.q);
    if (magnitude > voltageLimit) {
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
        if (flags != NULL) *flags |= 1U << 4U;
#endif
        const float scale = voltageLimit / magnitude;
        voltage.d *= scale;
        voltage.q *= scale;
        control->id.integral = idIntegral;
        control->iq.integral = iqIntegral;
    }
    return foc_svpwm(foc_inverse_park_sincos(voltage, sine, cosine), feedback->busV, pwm);
}
