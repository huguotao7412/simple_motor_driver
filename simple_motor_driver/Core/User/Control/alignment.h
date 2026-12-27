#ifndef MOTOR_ALIGNMENT_H
#define MOTOR_ALIGNMENT_H
#include <stdint.h>

typedef struct {
    float mean, low, high;
    unsigned count;
} AlignmentWindow;

typedef struct {
    AlignmentWindow stop[3];
    float forward_rad, reverse_rad;
    float direction, offset_rad, spread_rad;
} Alignment;

enum { ALIGN_END_MS = 4200 };
float alignment_command(uint32_t ms);
void alignment_sample(Alignment *a, uint32_t ms, float absolute_unwrapped_rad);
/* 1 success, 2 unstable, 3 travel mismatch, 4 inconsistent zero. */
int alignment_finish(Alignment *a, unsigned pole_pairs);
#endif
