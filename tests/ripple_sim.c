/* Whole-app simulation against a rough 2804 model with position-dependent
   load, static friction and AS5600 quantization. Every motor parameter is an
   assumption, so use this to compare builds, not to predict bench numbers.
   argv scenario = speed level index, plus 100 to press KEY2 while running. Prints mean, deviation, min, max rpm. */
#include "App/app.h"
#include "Targets/explorer_mini/board.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef SENSOR_LAG_S
#define SENSOR_LAG_S 0.0011f      /* default AS5600 slow filter, approximate */
#endif
#ifndef INERTIA_S
#define INERTIA_S 0.020f          /* J R / (Kt Ke) */
#endif
volatile unsigned scenario;
static uint32_t tick;
static bool key, enabled;
/* double: single precision loses the 10 us angle steps after a few turns */
static double theta = 1, sensed = 1;
static float omega, q, frame[16];

static void step(void)
{
    const float ke = 0.0245f, dt = 1e-5f;
    for (int i = 0; i < 100; ++i) {
        float load = 0.045f * (float)sin(12 * theta + 0.7) + 0.015f * (float)sin(7 * theta);
        float drive = (enabled ? -q : 0) - load - ke * omega;
        float friction = 0.05f;
        if (fabsf(omega) < 0.02f && fabsf(drive) < friction) omega = 0;
        else {
            float sign = omega ? copysignf(1, omega) : copysignf(1, drive);
            omega += dt * (drive - sign * friction) / (ke * INERTIA_S);
        }
        theta += dt * omega;
        sensed += dt / SENSOR_LAG_S * (theta - sensed);
    }
}
static void disable(void *ctx) { enabled = false; q = 0; }
static bool enable(void *ctx) { return enabled = key; }
static bool read_angle(void *ctx, float *rad, uint32_t *stamp)
{
    const double turn = 6.283185307179586;
    double wrapped = sensed - turn * floor(sensed / turn);
    *rad = (float)(fmod(round(wrapped * (4096 / turn)), 4096) * (turn / 4096));
    *stamp = tick * 1000;
    return true;
}
static bool write_duty(void *ctx, MotorDutyABC d)
{
    /* Torque-producing component at the true rotor angle. */
    float e = (float)fmod(-7 * theta - 299.21 * 0.01745329252, 6.283185307179586);
    float a = (2 * d.a - d.b - d.c) * 4;
    float b = (d.b - d.c) * 6.92820323f;
    q = -a * sinf(e) + b * cosf(e);
    return true;
}
const MotorIO explorer_mini_io = {
    .enable = enable, .disable = disable, .read_angle = read_angle, .write_duty = write_duty
};
void board_init_spin_key(void) {}
void board_start_sampling(void) {}
bool board_fast_encoder(void) { return true; }
bool board_spin_key(void) { return key; }
uint32_t board_sample_tick_ms(void) { return tick; }
bool board_refresh_spin(void) { return enabled; }
As5600Status board_encoder_status(void) { return AS5600_OK; }
unsigned board_level_keys(void)
{
    if (scenario >= 100 && tick >= 5000 && tick < 5100) return 4;
    uint32_t t = tick - 1100;
    return tick >= 1100 && t < scenario % 100 * 80 && t % 80 < 40 ? 2 : 0;
}
bool board_send(const uint8_t *data, uint16_t len)
{
    memcpy(frame, data, len - 4);
    return true;
}
int main(void)
{
    double sum = 0, square = 0;
    float low = 1e9f, high = -1e9f;
    unsigned count = 0;
    motor_app_init();
    for (tick = 1; tick <= 40000; ++tick) {
        key = tick >= 2000;
        step();
        motor_app_poll();
        if (tick > 22000) {
            float rpm = fabsf(omega) * 9.549297f;
            sum += rpm;
            square += rpm * rpm;
            low = fminf(low, rpm);
            high = fmaxf(high, rpm);
            ++count;
        }
    }
    double mean = sum / count;
    printf("%7.1f %7.2f %6.2f %7.2f %7.2f  state %.0f reason %.0f\n", fabsf(frame[11]),
           mean, sqrt(fmax(0, square / count - mean * mean)), low, high, frame[1], frame[9]);
    return !enabled;
}
