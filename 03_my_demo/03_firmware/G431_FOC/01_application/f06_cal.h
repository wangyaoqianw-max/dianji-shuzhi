#ifndef F06_CAL_H
#define F06_CAL_H
#include <stdint.h>
#include <stdbool.h>

#define CAL_TOTAL_MS 15000U
#define CAL_STEP_MS 1600U
#define CAL_POSITIONS 13U

typedef enum {
    CAL_RUNNING, CAL_COMPLETE, CAL_TRAVEL, CAL_CURRENT, CAL_UNSETTLED,
    CAL_NO_MOTION, CAL_REVERSED, CAL_FOLLOWING, CAL_OFFSET
} cal_result_t;

typedef struct {
    uint32_t startMs, stepMs, windowMs, samples;
    uint16_t origin;
    uint8_t step, windows;
    int8_t direction;
    float amps, target, firstMean, min, max, sum, sumD, sumQ;
    float base, previous, offsetSin, offsetCos, candidate, maxError;
    cal_result_t result;
} f06_cal_t;

void f06_cal_begin(f06_cal_t *cal, uint32_t now, uint16_t raw, float amps, int8_t direction);
cal_result_t f06_cal_update(f06_cal_t *cal, uint32_t now, uint16_t raw,
                            float speed, float d, float q);
#endif
