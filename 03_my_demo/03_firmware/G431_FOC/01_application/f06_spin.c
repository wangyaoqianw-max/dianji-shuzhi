#include "f06_spin.h"

#include "control_config.h"
#include "motor_config.h"

void f06_spin_start(f06_spin_t *spin, int8_t direction)
{
    *spin = (f06_spin_t){.direction = direction};
}

f06_spin_result_t f06_spin_update(f06_spin_t *spin, uint32_t elapsedMs, float positionRad)
{
    if (elapsedMs >= CONTROL_F06_SPIN_TIMEOUT_MS) {
        return F06_SPIN_TIMEOUT;
    }

    spin->currentFraction = elapsedMs < CONTROL_F06_ALIGN_RAMP_MS ?
                            (float)elapsedMs / CONTROL_F06_ALIGN_RAMP_MS : 1.0f;
    if (elapsedMs < CONTROL_F06_SPIN_HOLD_MS) {
        return F06_SPIN_RUNNING;
    }
    if (!spin->originCaptured) {
        spin->originRad = positionRad;
        spin->originCaptured = true;
    }

    const float travel = (float)spin->direction * (positionRad - spin->originRad);
    if (travel >= CONTROL_F06_SPIN_TRAVEL_RAD) {
        return F06_SPIN_DONE;
    }
    if (travel < -CONTROL_F06_SPIN_REVERSE_RAD) {
        return F06_SPIN_REVERSED;
    }

    const float seconds = (float)(elapsedMs - CONTROL_F06_SPIN_HOLD_MS) * 0.001f;
    const float speed = CONTROL_F06_SPIN_OUTPUT_RAD_S * MOTOR_GEAR_RATIO;
    const float ramp = (float)CONTROL_F06_SPIN_ACCEL_MS * 0.001f;
    /* 积分线性加速曲线。软件调度抖动不会累积到指令相位。 */
    spin->commandTravelRad = seconds < ramp ? speed * seconds * seconds / (2.0f * ramp) :
                                              speed * (seconds - 0.5f * ramp);
    return F06_SPIN_RUNNING;
}
