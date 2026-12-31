#include "ripple.h"
#include "speed_loop.h"
#include "../Config/motor_2804.h"
#include <math.h>

static const float order = 12.0f;
static const float limit_v = 0.08f;
static const float learn_rate = 0.8f;           /* 1/s, about 4 s to settle */
/* Above this the ripple outruns the 15 ms speed filter. Fade out. */
static const float fade_start = 6.5f;           /* 62 rpm */
static const float fade_end = 7.9f;             /* 75 rpm */
/* Rough loop model, used only for the phase of the learning direction. */
static const float motor_s = 0.020f;
static const float filter_s = 0.015f;
static const float delay_s = 0.002f;

float ripple_update(Ripple *r, float angle, float reference, float velocity,
                    float dt, bool adapt)
{
    float scale = fminf(1.0f, (fade_end - reference) / (fade_end - fade_start));
    if (!(scale > 0.0f)) return 0.0f;
    float cs = cosf(order * angle);
    float sn = sinf(order * angle);
    float error = reference - velocity;
    if (adapt && scale == 1.0f && velocity > 0.2f * reference && fabsf(error) < 3.0f) {
        /* Inverse of the closed-loop response from added volts to measured
           speed at the ripple frequency: 1/P + C, as x + jy. */
        float w = order * reference;
        SpeedGains gains = speed_loop_gains(reference);
        float x = 1.0f - w * w * motor_s * filter_s;
        float y = w * (motor_s + filter_s);
        float t = x - y * w * delay_s;
        y = (y + x * w * delay_s) * MOTOR_2804_KE_V_S_RAD - gains.ki / w;
        x = t * MOTOR_2804_KE_V_S_RAD + gains.kp;
        /* Correlate the error with the phase-shifted expected response. */
        float step = 2.0f * learn_rate * dt * error;
        r->cos_v += step * (x * cs + y * sn);
        r->sin_v += step * (x * sn - y * cs);
        float size = sqrtf(r->cos_v * r->cos_v + r->sin_v * r->sin_v);
        if (size > limit_v) {
            r->cos_v *= limit_v / size;
            r->sin_v *= limit_v / size;
        }
    }
    return scale * (r->cos_v * cs + r->sin_v * sn);
}
