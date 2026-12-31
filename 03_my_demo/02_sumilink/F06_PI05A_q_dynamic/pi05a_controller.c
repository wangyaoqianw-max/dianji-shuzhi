#define S_FUNCTION_NAME pi05a_controller
#define S_FUNCTION_LEVEL 2

#include "simstruc.h"
#include "board_config.h"
#include "foc_control.h"
#include <string.h>

static void mdlInitializeSizes(SimStruct *S)
{
    ssSetNumSFcnParams(S, 5); /* D and Q Kp/Ki, bus voltage */
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) {
        return;
    }
    for (int i = 0; i < 5; ++i) {
        ssSetSFcnParamTunable(S, i, SS_PRM_NOT_TUNABLE);
    }
    if (!ssSetNumInputPorts(S, 2) || !ssSetNumOutputPorts(S, 1) ||
        !ssSetNumDWork(S, 1)) {
        return;
    }
    for (int i = 0; i < 2; ++i) {
        ssSetInputPortWidth(S, i, 2);
        ssSetInputPortDirectFeedThrough(S, i, 1);
        ssSetInputPortRequiredContiguous(S, i, 1);
    }
    ssSetOutputPortWidth(S, 0, 3);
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
        .id = {.kp = kp, .ki = ki},
        .iq = {.kp = (float)mxGetScalar(ssGetSFcnParam(S, 2)), .ki = (float)mxGetScalar(ssGetSFcnParam(S, 3))},
        .iqLimitA = 1.0f,
    };
    memcpy(ssGetDWork(S, 0), &initial, sizeof(initial));
}

static bool step(SimStruct *S, foc_control_t *state, foc_svpwm_result_t *pwm)
{
    const real_T *ref = ssGetInputPortRealSignal(S, 0);
    const real_T *current = ssGetInputPortRealSignal(S, 1);
    const float id = (float)current[0];
    const float iq = (float)current[1];
    const float beta = 0.8660254037844386f * iq;
    const foc_control_command_t cmd = {
        .enabledLoops = FOC_LOOP_CURRENT,
        .idA = (float)ref[0],
        .iqA = (float)ref[1],
    };
    const foc_feedback_t feedback = {
        .currentA = {id, -0.5f * id + beta, -0.5f * id - beta},
        .angleCosine = 1.0f,
        .busV = (float)mxGetScalar(ssGetSFcnParam(S, 4)),
    };
    memcpy(state, ssGetDWork(S, 0), sizeof(*state));
    if (!foc_control_step(state, &cmd, &feedback, pwm)) {
        ssSetErrorStatus(S, "FOC current step returned invalid PWM.");
        return false;
    }
    return true;
}

static void mdlOutputs(SimStruct *S, int_T tid)
{
    (void)tid;
    foc_control_t next;
    foc_svpwm_result_t pwm;
    if (step(S, &next, &pwm)) {
        real_T *out = ssGetOutputPortRealSignal(S, 0);
        out[0] = pwm.duty.a;
        out[1] = pwm.duty.b;
        out[2] = pwm.duty.c;
    }
}

#define MDL_UPDATE
static void mdlUpdate(SimStruct *S, int_T tid)
{
    (void)tid;
    foc_control_t next;
    foc_svpwm_result_t pwm;
    /* Advance controller state only in the discrete update callback. */
    if (step(S, &next, &pwm)) {
        memcpy(ssGetDWork(S, 0), &next, sizeof(next));
    }
}

static void mdlTerminate(SimStruct *S)
{
    (void)S;
}

#include "simulink.c"
