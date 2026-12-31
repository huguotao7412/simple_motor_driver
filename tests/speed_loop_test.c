/* Portable checks for the scheduled, limited-braking speed PI. */
#include "Control/speed_loop.h"
#include <math.h>

#define CHECK(test) do { if (!(test)) return __LINE__; } while (0)

int main(void)
{
    /* Gains stay continuous, and symmetric in direction. */
    SpeedGains last = speed_loop_gains(0);
    for (int i = 1; i <= 2500; ++i) {
        SpeedGains g = speed_loop_gains(i * 0.01f);
        CHECK(g.kp > 0 && g.ki > 0 && g.kp <= 0.1501f && g.ki <= 1.4001f);
        CHECK(fabsf(g.kp - last.kp) < 0.001f && fabsf(g.ki - last.ki) < 0.005f);
        CHECK(speed_loop_gains(-i * 0.01f).kp == g.kp);
        last = g;
    }

    /* No reverse drive at rest or when already turning backwards. */
    CHECK(speed_loop_floor(0) == 0 && speed_loop_floor(-3) == 0);
    CHECK(fabsf(speed_loop_floor(0.25f) + 0.05f) < 1e-6f);
    CHECK(fabsf(speed_loop_floor(20) + 0.10f) < 1e-6f);

    /* Overspeed brakes, clamped to the floor. */
    SpeedLoop loop = {0};
    CHECK(speed_loop_update(&loop, 1, 5, 0, 0.001f, speed_loop_floor(5), 0.35f) == -0.10f);

    /* Long saturation must not wind up the integral. */
    loop = (SpeedLoop){0};
    for (int i = 0; i < 5000; ++i)
        CHECK(speed_loop_update(&loop, 10, 0, 0, 0.001f, 0, 0.35f) <= 0.35f);
    CHECK(loop.integral_v <= 0.35f);
    for (int i = 0; i < 5000; ++i)
        CHECK(speed_loop_update(&loop, 1, 5, 0, 0.001f, -0.10f, 0.35f) >= -0.10f);
    CHECK(loop.integral_v >= -0.10f);
    return 0;
}
