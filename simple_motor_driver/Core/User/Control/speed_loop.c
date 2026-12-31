#include "speed_loop.h"
#include "../Config/motor_2804.h"
#include <math.h>

/* Starting values, not bench-tuned. More gain cuts the low-speed ripple but the
   15 ms speed filter eats phase: a rough 2804 model leaves about 21 to 37 deg
   at 0.15, and only 2 to 22 deg at the nine-speed build's 0.25. */
static const struct { float rad_s; SpeedGains gains; } table[] = {
    { 4.1888f, {0.150f, 1.40f}},      /*  40 rpm and below */
    { 8.9012f, {0.120f, 1.00f}},      /*  85 rpm */
    {15.7080f, {0.080f, 0.60f}},      /* 150 rpm and up */
};
enum { ROWS = sizeof table / sizeof table[0] };

static const float brake_v = 0.10f;
static const float brake_full_rad_s = 0.5f;

SpeedGains speed_loop_gains(float reference)
{
    float speed = fabsf(reference);
    if (speed <= table[0].rad_s) return table[0].gains;
    for (unsigned i = 1; i < ROWS; ++i) {
        if (speed > table[i].rad_s) continue;
        float t = (speed - table[i - 1].rad_s) /
                  (table[i].rad_s - table[i - 1].rad_s);
        SpeedGains a = table[i - 1].gains, b = table[i].gains;
        return (SpeedGains){a.kp + t * (b.kp - a.kp), a.ki + t * (b.ki - a.ki)};
    }
    return table[ROWS - 1].gains;
}

float speed_loop_floor(float velocity)
{
    return -brake_v * fminf(1.0f, fmaxf(0.0f, velocity / brake_full_rad_s));
}

float speed_loop_update(SpeedLoop *loop, float reference, float velocity,
                        float extra, float dt, float low, float high)
{
    SpeedGains gains = speed_loop_gains(reference);
    float error = reference - velocity;
    /* Feed forward from the reference. Using measured speed would add
       positive feedback and cancel the motor's natural damping. */
    float base = gains.kp * error + MOTOR_2804_KE_V_S_RAD * reference + extra;
    float candidate = loop->integral_v + gains.ki * error * dt;
    float output = base + candidate;
    /* Integrate unless it pushes further into the active limit. */
    if ((error >= 0.0f && output <= high) || (error < 0.0f && output >= low))
        loop->integral_v = fminf(high, fmaxf(-brake_v, candidate));
    return fminf(high, fmaxf(low, base + loop->integral_v));
}
