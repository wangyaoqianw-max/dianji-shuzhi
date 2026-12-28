#include <inttypes.h>
#include <math.h>
#include <stdio.h>

#include "f06_alignment.h"

int main(void)
{
    int direction;
    if (scanf("%d", &direction) != 1) {
        return 1;
    }
    f06_alignment_t alignment;
    f06_alignment_start(&alignment, 0U, (int8_t)direction);
    uint32_t now;
    float position;
    float rawElectrical;
    while (scanf("%" SCNu32 " %f %f", &now, &position, &rawElectrical) == 3) {
        const f06_alignment_stage_t previous = alignment.stage;
        f06_alignment_update(&alignment, now, position, sinf(rawElectrical), cosf(rawElectrical));
        if (alignment.stage != previous) {
            printf("%" PRIu32 " %d %.8f\n", now, alignment.stage,
                   alignment.referenceRawElectrical);
        }
    }
    return 0;
}
