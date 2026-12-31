#ifndef COMMUTATION_H
#define COMMUTATION_H

#include "../Config/motor_2804.h"
#include <math.h>

/* Field angle in [0, 2 pi) for an absolute single-turn mechanical angle. */
static inline float commutation_angle(float mechanical)
{
    const float turn = 6.283185307f;
    float angle = MOTOR_2804_DIRECTION * MOTOR_2804_POLE_PAIRS * mechanical
                  - MOTOR_2804_OFFSET_RAD;
    angle = fmodf(angle, turn);
    if (angle < 0) angle += turn;
    return angle < turn ? angle : 0;
}

/* Sample-to-field delay: half of the 1 ms hold, plus roughly 0.3 ms for the
   AS5600 filter and I2C read. Estimated, kept on the low side. */
#define COMMUTATION_DELAY_S 0.0008f

/* Electrical angle the rotor covers during that delay, 12 deg at most. */
static inline float commutation_lead(float mechanical_rad_s)
{
    float lead = MOTOR_2804_DIRECTION * MOTOR_2804_POLE_PAIRS *
                 mechanical_rad_s * COMMUTATION_DELAY_S;
    return fminf(0.21f, fmaxf(-0.21f, lead));
}

#endif
