#ifndef F06_SPIN_H
#define F06_SPIN_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    F06_SPIN_RUNNING,
    F06_SPIN_DONE,
    F06_SPIN_TIMEOUT,
    F06_SPIN_REVERSED
} f06_spin_result_t;

typedef struct {
    int8_t direction;
    bool originCaptured;
    float originRad;
    float commandTravelRad;
    float currentFraction;
} f06_spin_t;

void f06_spin_start(f06_spin_t *spin, int8_t direction);
f06_spin_result_t f06_spin_update(f06_spin_t *spin, uint32_t elapsedMs, float positionRad);

#endif
