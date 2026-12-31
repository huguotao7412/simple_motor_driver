/* Linear plant with a 12-per-turn load. The compensator must reduce the real
   ripple even when the motor differs from the model it was tuned with. */
#include "Control/ripple.h"
#include "Control/speed_loop.h"
#include <math.h>
#include <stdio.h>

static float run(float rpm, float gain, float lag, bool enable, float *size)
{
    SpeedLoop loop = {0};
    Ripple ripple = {0};
    float reference = rpm * 0.104719755f, speed = 0, filtered = 0;
    double theta = 0;
    float held = 0, square = 0;
    unsigned count = 0;
    for (int ms = 0; ms < 40000; ++ms) {
        float extra = enable ? ripple_update(&ripple, (float)fmod(theta, 6.283185307179586),
                                             reference, filtered,
                                             0.001f, ms > 500) : 0;
        float u = speed_loop_update(&loop, reference, filtered, extra, 0.001f,
                                    -0.10f, 0.45f);
        for (int i = 0; i < 20; ++i) {
            float load = 0.045f * (float)cos(12 * theta + 1.1) + 0.05f;
            speed += 5e-5f / lag * (gain * (held - load) - speed);
            theta += 5e-5 * speed;
        }
        held = u;
        filtered += (speed - filtered) / 16;
        if (ms >= 30000) {
            square += (speed - reference) * (speed - reference);
            ++count;
        }
    }
    *size = hypotf(ripple.cos_v, ripple.sin_v);
    return sqrtf(square / count) * 9.549297f;
}

int main(void)
{
    static const float rpms[] = {10, 15, 25, 40, 60};
    static const float gains[] = {28, 40, 55};
    static const float lags[] = {0.010f, 0.020f, 0.050f};
    int bad = 0;
    for (int i = 0; i < 5; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) {
                float size;
                float off = run(rpms[i], gains[j], lags[k], false, &size);
                float on = run(rpms[i], gains[j], lags[k], true, &size);
                if (!(on < 0.4f * off) || size > 0.0801f) {
                    printf("rpm %.0f gain %.0f lag %.3f: off %.2f on %.2f size %.3f\n",
                           rpms[i], gains[j], lags[k], off, on, size);
                    ++bad;
                }
            }
    /* Silent above the working range, and bounded under a constant error. */
    Ripple r = {0};
    for (int i = 0; i < 20000; ++i) (void)ripple_update(&r, 0.3f, 2, 1, 0.001f, true);
    if (hypotf(r.cos_v, r.sin_v) > 0.0801f) ++bad;
    if (ripple_update(&r, 0.3f, 8, 8, 0.001f, true) != 0) ++bad;
    return bad != 0;
}
