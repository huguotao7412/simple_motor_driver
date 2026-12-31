#ifndef RIPPLE_H
#define RIPPLE_H

#include <stdbool.h>

/* Learns the voltage that cancels a speed ripple repeating 12 times per
   mechanical turn. Coefficients are tied to rotor angle, not time, so they
   survive speed changes. Zero-initialize before each run. */
typedef struct {
    float cos_v;
    float sin_v;
} Ripple;

/* All inputs are projected onto the commanded direction. The angle must be
   the absolute mechanical angle. Returns volts to add to the speed loop. */
float ripple_update(Ripple *ripple, float angle_rad, float reference_rad_s,
                    float velocity_rad_s, float dt, bool adapt);

#endif
