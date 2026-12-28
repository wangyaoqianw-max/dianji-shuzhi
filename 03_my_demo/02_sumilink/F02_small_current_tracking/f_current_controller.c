#define S_FUNCTION_NAME f_current_controller
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "board_config.h"
#include "foc_control.h"
#include <math.h>
#include <string.h>

static void mdlInitializeSizes(SimStruct *S)
{
    ssSetNumSFcnParams(S, 3); /* Kp, Ki, comparison policy */
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) {
        return;
    }
    for (int i = 0; i < 3; ++i) {
        ssSetSFcnParamTunable(S, i, SS_PRM_NOT_TUNABLE);
    }
    if (!ssSetNumInputPorts(S, 2) || !ssSetNumOutputPorts(S, 1) ||
        !ssSetNumDWork(S, 1)) {
        return;
    }
    ssSetInputPortWidth(S, 0, 4); /* Id ref, Iq ref, bus, electrical angle */
    ssSetInputPortWidth(S, 1, 2); /* Id, Iq */
    for (int i = 0; i < 2; ++i) {
        ssSetInputPortDirectFeedThrough(S, i, 1);
        ssSetInputPortRequiredContiguous(S, i, 1);
    }
    ssSetOutputPortWidth(S, 0, 10);
    ssSetDWorkWidth(S, 0, sizeof(foc_control_t));
    ssSetDWorkDataType(S, 0, SS_UINT8);
    ssSetDWorkName(S, 0, "controller_state");
    ssSetDWorkUsedAsDState(S, 0, 1);
    ssSetNumSampleTimes(S, 1);
}

static void mdlInitializeSampleTimes(SimStruct *S)
{
    ssSetSampleTime(S, 0, 1.0 / BOARD_CURRENT_SAMPLE_HZ);
    ssSetOffsetTime(S, 0, 0.0);
}

#define MDL_INITIALIZE_CONDITIONS
static void mdlInitializeConditions(SimStruct *S)
{
    const float kp = (float)mxGetScalar(ssGetSFcnParam(S, 0));
    const float ki = (float)mxGetScalar(ssGetSFcnParam(S, 1));
    const foc_control_t initial = {
        .id = {.kp = kp, .ki = ki}, .iq = {.kp = kp, .ki = ki},
        .iqLimitA = 1.0f, .activeLoops = FOC_LOOP_CURRENT,
    };
    memcpy(ssGetDWork(S, 0), &initial, sizeof(initial));
}

static float clip(float x, float limit)
{
    return fminf(limit, fmaxf(-limit, x));
}

static bool controlStep(SimStruct *S, foc_control_t *state, real_T *out)
{
    const real_T *input = ssGetInputPortRealSignal(S, 0);
    const real_T *current = ssGetInputPortRealSignal(S, 1);
    const float bus = (float)input[2];
    const float angle = (float)input[3];
    const float sine = sinf(angle);
    const float cosine = cosf(angle);
    const foc_dq_t dq = {(float)current[0], (float)current[1]};
    const foc_alphabeta_t ab = foc_inverse_park_sincos(dq, sine, cosine);
    const float beta = 0.8660254037844386f * ab.beta;
    const foc_feedback_t feedback = {
        .currentA = {ab.alpha, -0.5f * ab.alpha + beta, -0.5f * ab.alpha - beta},
        .angleSine = sine, .angleCosine = cosine, .busV = bus,
    };
    const foc_control_command_t cmd = {
        .enabledLoops = FOC_LOOP_CURRENT, .idA = (float)input[0], .iqA = (float)input[1],
    };
    const int policy = (int)mxGetScalar(ssGetSFcnParam(S, 2));
    memcpy(state, ssGetDWork(S, 0), sizeof(*state));
    const foc_dq_t sensed = foc_park_sincos(foc_clarke(feedback.currentA), sine, cosine);
    const float ed = clip(cmd.idA, state->iqLimitA) - sensed.d;
    const float eq = clip(cmd.iqA, state->iqLimitA) - sensed.q;
    const float dt = 1.0f / BOARD_CURRENT_SAMPLE_HZ;
    const float limit = 0.57735026919f * bus;
    float idNext = state->id.integral + state->id.ki * dt * ed;
    float iqNext = state->iq.integral + state->iq.ki * dt * eq;
    if (policy == 1) {
        idNext = clip(idNext, limit);
        iqNext = clip(iqNext, limit);
    }
    const float ud = state->id.kp * ed + idNext;
    const float uq = state->iq.kp * eq + iqNext;
    foc_dq_t voltage = {clip(ud, limit), clip(uq, limit)};
    const float norm = sqrtf(voltage.d * voltage.d + voltage.q * voltage.q);
    const bool circleLimited = norm > limit;
    const bool axisLimited = voltage.d != ud || voltage.q != uq;
    if (circleLimited) {
        voltage.d *= limit / norm;
        voltage.q *= limit / norm;
    }
    foc_svpwm_result_t pwm;
    bool valid;
    if (policy == 0) {
        valid = foc_control_step(state, &cmd, &feedback, &pwm);
    } else {
        /* Compare only the integrator policy, with the same voltage limit and SVPWM. */
        if (policy == 1) {
            if ((ud - clip(ud, limit)) * ed <= 0.0f) {
                state->id.integral = idNext;
            }
            if ((uq - clip(uq, limit)) * eq <= 0.0f) {
                state->iq.integral = iqNext;
            }
        } else {
            const float recovery = dt / 0.001f;
            state->id.integral = idNext + recovery * (voltage.d - ud);
            state->iq.integral = iqNext + recovery * (voltage.q - uq);
        }
        valid = foc_svpwm(foc_inverse_park_sincos(voltage, sine, cosine), bus, &pwm);
    }
    if (!valid) {
        ssSetErrorStatus(S, "Current controller returned invalid PWM.");
        return false;
    }
    if (out != NULL) {
        const foc_alphabeta_t applied = foc_clarke(pwm.duty);
        const foc_dq_t reconstructed = foc_park_sincos(applied, sine, cosine);
        out[0] = bus * reconstructed.d;
        out[1] = bus * reconstructed.q;
        out[2] = pwm.duty.a;
        out[3] = pwm.duty.b;
        out[4] = pwm.duty.c;
        out[5] = axisLimited;
        out[6] = circleLimited;
        out[7] = pwm.voltage_scale;
        out[8] = state->id.integral;
        out[9] = state->iq.integral;
    }
    return true;
}

static void mdlOutputs(SimStruct *S, int_T tid)
{
    (void)tid;
    foc_control_t next;
    controlStep(S, &next, ssGetOutputPortRealSignal(S, 0));
}

#define MDL_UPDATE
static void mdlUpdate(SimStruct *S, int_T tid)
{
    (void)tid;
    foc_control_t next;
    if (controlStep(S, &next, NULL)) {
        memcpy(ssGetDWork(S, 0), &next, sizeof(next));
    }
}

static void mdlTerminate(SimStruct *S)
{
    (void)S;
}

#include "simulink.c"
