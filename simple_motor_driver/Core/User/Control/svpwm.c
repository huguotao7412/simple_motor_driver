#include "svpwm.h"
#include <math.h>

bool svpwm_compute(MotorVoltageDQ voltage, float angle_rad, float bus_v,
                   MotorDutyABC *out)
{
    if (!out) return false;
    *out = (MotorDutyABC){0.5f, 0.5f, 0.5f};
    if (!isfinite(bus_v) || bus_v <= 0 || !isfinite(angle_rad)) return false;

    float d = voltage.d_v / bus_v;
    float q = voltage.q_v / bus_v;
    float norm_sq = d * d + q * q;
    if (!isfinite(norm_sq)) return false;
    if (norm_sq > 1.0f / 3.0f) {
        float scale = 0.577350269f / sqrtf(norm_sq);
        d *= scale;
        q *= scale;
    }

    float cs = cosf(angle_rad);
    float sn = sinf(angle_rad);
    float alpha = d * cs - q * sn;
    float beta = d * sn + q * cs;
    float a = alpha;
    float b = -0.5f * alpha + 0.866025404f * beta;
    float c = -0.5f * alpha - 0.866025404f * beta;

    /* Center both zero-vector intervals without changing line voltages. */
    float high = fmaxf(a, fmaxf(b, c));
    float low = fminf(a, fminf(b, c));
    float offset = 0.5f - 0.5f * (high + low);
    out->a = fminf(1, fmaxf(0, a + offset));
    out->b = fminf(1, fmaxf(0, b + offset));
    out->c = fminf(1, fmaxf(0, c + offset));
    return true;
}
