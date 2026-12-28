#ifndef F06_ALIGNMENT_H
#define F06_ALIGNMENT_H

#include <stdint.h>

typedef enum {
    F06_ALIGN_BASE,
    F06_ALIGN_OUTBOUND,
    F06_ALIGN_RETURN,
    F06_ALIGN_DONE,
    F06_ALIGN_REJECTED,
    F06_ALIGN_TIMED_OUT
} f06_alignment_stage_t;

typedef struct {
    f06_alignment_stage_t stage;
    uint32_t stageStartMs;
    uint32_t windowStartMs;
    uint32_t samples;
    unsigned int stableWindows;
    float positionSum;
    float windowMin;
    float windowMax;
    float firstWindowMean;
    float sineSum;
    float cosineSum;
    float stableSine;
    float stableCosine;
    float basePosition;
    float baseElectrical;
    float outboundElectrical;
    float targetElectrical;
    float currentFraction;
    float referenceRawElectrical;
    int8_t direction;
} f06_alignment_t;

void f06_alignment_start(f06_alignment_t *alignment, uint32_t now, int8_t direction);
void f06_alignment_update(f06_alignment_t *alignment, uint32_t now, float position,
                          float rawSine, float rawCosine);

#endif
