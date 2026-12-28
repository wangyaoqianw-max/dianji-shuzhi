#include "foc_algorithm.h"

#include <stdio.h>

int main(int argc, char *argv[])
{
    if (argc != 3) {
        return 1;
    }
    FILE *input = fopen(argv[1], "r");
    if (input == NULL) {
        return 1;
    }
    FILE *output = fopen(argv[2], "w");
    if (output == NULL) {
        fclose(input);
        return 1;
    }
    char header[256];
    if (fgets(header, sizeof(header), input) == NULL) {
        fclose(input);
        fclose(output);
        return 1;
    }
    fputs("case_id,i_alpha_A,i_beta_A,id_A,iq_A,u_alpha_V,u_beta_V,duty_a,duty_b,duty_c,scale,valid\n", output);
    int id;
    foc_abc_t current;
    foc_dq_t voltage;
    float angle;
    float bus;
    int fields;
    while ((fields = fscanf(input, "%d,%f,%f,%f,%f,%f,%f,%f",
                            &id, &current.a, &current.b, &current.c,
                            &angle, &voltage.d, &voltage.q, &bus)) == 8) {
        const foc_alphabeta_t stationary = foc_clarke(current);
        const foc_dq_t rotating = foc_park(stationary, angle);
        const foc_alphabeta_t command = foc_inverse_park(voltage, angle);
        foc_svpwm_result_t pwm;
        const bool valid = foc_svpwm(command, bus, &pwm);
        fprintf(output, "%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d\n",
                id, stationary.alpha, stationary.beta, rotating.d, rotating.q,
                command.alpha, command.beta, pwm.duty.a, pwm.duty.b, pwm.duty.c,
                pwm.voltage_scale, valid);
    }
    const int input_error = ferror(input);
    fclose(input);
    const int output_error = fclose(output);
    return fields == EOF && !input_error && !output_error ? 0 : 1;
}
