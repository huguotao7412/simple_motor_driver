#include "alignment.h"
#include <math.h>

static const float tau = 6.283185307f;

float alignment_command(uint32_t ms)
{
    if (ms < 900 || ms >= 3700) return 0;
    if (ms >= 2100 && ms < 2500) return tau;
    float t = (ms < 2100 ? ms - 900 : 3700 - ms) / 1200.0f;
    return tau * t * t * (3.0f - 2.0f * t);
}

void alignment_sample(Alignment *a, uint32_t ms, float rad)
{
    const uint32_t end[] = {900, 2500, ALIGN_END_MS};
    for (unsigned i = 0; i < 3; ++i) {
        if (ms >= end[i] || ms < end[i] - 150) continue;
        AlignmentWindow *w = &a->stop[i];
        if (!w->count || rad < w->low) w->low = rad;
        if (!w->count || rad > w->high) w->high = rad;
        w->mean += (rad - w->mean) / ++w->count;
        break;
    }
}

int alignment_finish(Alignment *a, unsigned pole_pairs)
{
    a->direction = 0;
    a->offset_rad = 0;
    a->forward_rad = a->stop[1].mean - a->stop[0].mean;
    a->reverse_rad = a->stop[2].mean - a->stop[1].mean;
    if (!pole_pairs) return 3;
    for (unsigned i = 0; i < 3; ++i) {
        AlignmentWindow w = a->stop[i];
        if (w.count < 100 || w.high - w.low > tau / 360) return 2;
    }
    float sign = a->forward_rad > 0 ? 1 : -1;
    float pitch = tau / pole_pairs;
    if (fabsf(a->forward_rad - sign * pitch) > 0.06f * pitch ||
        fabsf(a->reverse_rad + sign * pitch) > 0.06f * pitch) return 3;

    /* Refer all three static d-axis positions to the same electrical turn. */
    float x = a->stop[0].mean;
    float y = a->stop[1].mean - sign * pitch;
    float z = a->stop[2].mean;
    a->spread_rad = pole_pairs * (fmaxf(x, fmaxf(y,z)) - fminf(x, fminf(y,z)));
    if (a->spread_rad > tau * (15.0f / 360.0f)) return 4;
    a->direction = sign;
    float zero = sign * pole_pairs * (x + y + z) / 3.0f;
    a->offset_rad = zero - tau * floorf(zero / tau);
    return 1;
}
