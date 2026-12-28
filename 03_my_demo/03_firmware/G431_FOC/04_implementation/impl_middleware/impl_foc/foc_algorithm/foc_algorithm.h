#ifndef FOC_ALGORITHM_H
#define FOC_ALGORITHM_H

#include <stdbool.h>

typedef struct {
    float a;
    float b;
    float c;
} foc_abc_t;

typedef struct {
    float alpha;
    float beta;
} foc_alphabeta_t;

typedef struct {
    float d;
    float q;
} foc_dq_t;

typedef struct {
    foc_abc_t duty;
    float voltage_scale;
} foc_svpwm_result_t;

/* 幅值不变 Clarke。角度参数均为电角度，单位 rad。 */
foc_alphabeta_t foc_clarke(foc_abc_t phase);
foc_dq_t foc_park(foc_alphabeta_t stationary, float electrical_angle_rad);
foc_alphabeta_t foc_inverse_park(foc_dq_t rotating, float electrical_angle_rad);

/* 同一控制拍可复用一次电角度正余弦，坐标约定与上面两个接口一致。 */
foc_dq_t foc_park_sincos(foc_alphabeta_t stationary, float sine, float cosine);
foc_alphabeta_t foc_inverse_park_sincos(foc_dq_t rotating, float sine, float cosine);

/* 输入为 V，输出占空比为 [0, 1]。无效输入返回 false 和全相 50%。 */
bool foc_svpwm(foc_alphabeta_t voltage, float bus_voltage, foc_svpwm_result_t *result);

#endif
