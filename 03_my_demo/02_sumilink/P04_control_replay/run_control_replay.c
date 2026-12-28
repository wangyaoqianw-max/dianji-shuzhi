#include "foc_control.h"
#include "board_config.h"

#include <math.h>
#include <stdio.h>

int main(int argc, char *argv[])
{
    if (argc != 4) {
        fprintf(stderr, "Usage: control_replay config.csv inputs.csv trace.csv\n");
        return 1;
    }

    FILE *config = fopen(argv[1], "r");
    if (config == NULL) {
        perror(argv[1]);
        return 1;
    }
    char line[1024];
    float gain[9];
    char extra;
    const bool haveConfig = fgets(line, sizeof(line), config) != NULL &&
        fgets(line, sizeof(line), config) != NULL &&
        sscanf(line, "%f,%f,%f,%f,%f,%f,%f,%f,%f %c",
               &gain[0], &gain[1], &gain[2], &gain[3], &gain[4], &gain[5],
               &gain[6], &gain[7], &gain[8], &extra) == 9;
    fclose(config);
    if (!haveConfig) {
        fprintf(stderr, "Invalid control configuration\n");
        return 1;
    }
    for (unsigned int i = 0U; i < 9U; ++i) {
        if (!isfinite(gain[i]) || gain[i] < 0.0f || (i >= 7U && gain[i] == 0.0f)) {
            fprintf(stderr, "Invalid gain or limit at column %u\n", i + 1U);
            return 1;
        }
    }
    const foc_control_t initial = {
        .id = {.kp = gain[0], .ki = gain[1]},
        .iq = {.kp = gain[2], .ki = gain[3]},
        .speed = {.kp = gain[4], .ki = gain[5]},
        .positionKp = gain[6],
        .iqLimitA = gain[7],
        .speedLimitRadS = gain[8],
    };
    foc_control_t control = initial;

    FILE *input = fopen(argv[2], "r");
    if (input == NULL) {
        perror(argv[2]);
        return 1;
    }
    FILE *output = fopen(argv[3], "w");
    if (output == NULL) {
        perror(argv[3]);
        fclose(input);
        return 1;
    }
    fputs("time_s,reset,enabled_loops,valid,active_loops,control_tick,"
          "id_A,iq_A,speed_target_rad_s,iq_target_A,id_integral_V,iq_integral_V,"
          "speed_integral_A,duty_a,duty_b,duty_c,svpwm_scale\n", output);

    const double period = 1.0 / BOARD_CURRENT_SAMPLE_HZ;
    unsigned int row = 0U;
    bool ok = fgets(line, sizeof(line), input) != NULL;
    while (ok && fgets(line, sizeof(line), input) != NULL) {
        double time;
        unsigned int reset;
        float angle;
        foc_control_command_t command;
        foc_feedback_t feedback;
        const int count = sscanf(line, "%lf,%u,%u,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f %c",
            &time, &reset, &command.enabledLoops, &command.idA, &command.iqA,
            &command.speedRadS, &command.positionRad, &feedback.currentA.a,
            &feedback.currentA.b, &feedback.currentA.c, &angle, &feedback.speedRadS,
            &feedback.positionRad, &feedback.busV, &extra);
        if (count != 14 || reset > 1U || !isfinite(time) ||
            fabs(time - row * period) > 1e-9) {
            fprintf(stderr, "Invalid replay row %u or timestamp outside the control grid\n", row + 1U);
            ok = false;
            break;
        }
        if (reset != 0U) {
            control = initial;
        }
        feedback.angleSine = sinf(angle);
        feedback.angleCosine = cosf(angle);
        const foc_dq_t current = foc_park_sincos(foc_clarke(feedback.currentA),
                                                feedback.angleSine, feedback.angleCosine);
        foc_svpwm_result_t pwm;
        const bool valid = foc_control_step(&control, &command, &feedback, &pwm);
        if (!valid) {
            pwm = (foc_svpwm_result_t){.duty = {NAN, NAN, NAN}, .voltage_scale = NAN};
        }
        fprintf(output, "%.17g,%u,%u,%d,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
                        "%.9g,%.9g,%.9g,%.9g,%.9g\n",
                time, reset, command.enabledLoops, valid, control.activeLoops, control.tick,
                current.d, current.q, control.speedTargetRadS, control.iqTargetA,
                control.id.integral, control.iq.integral, control.speed.integral,
                pwm.duty.a, pwm.duty.b, pwm.duty.c, pwm.voltage_scale);
        ++row;
    }
    ok = ok && row != 0U && !ferror(input) && !ferror(output);
    fclose(input);
    if (fclose(output) != 0) {
        ok = false;
    }
    return ok ? 0 : 1;
}
