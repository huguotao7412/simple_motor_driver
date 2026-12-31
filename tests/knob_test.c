/* Whole-app knob simulation: quantized sensor, 1 ms hold, 0.5 to 2 times the
   assumed 2804 inertia. scenario = case * 10 + inertia index. */
#include "App/app.h"
#include "Config/motor_2804.h"
#include "Experiments/HapticKnob/haptic_knob.h"
#include "Targets/explorer_mini/board.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

volatile unsigned scenario;
static uint32_t tick;
static bool key, enabled, encoder_ok = true;
static double theta = 1, sensed = 1;
static float omega, torque_v, hand_v, frame[14];
static unsigned mode_presses, errors, starts;

static void step(void)
{
    static const float inertia[] = {0.010f, 0.020f, 0.040f};
    const float ke = 0.0245f, dt = 1e-5f, friction = 0.03f;
    for (int i = 0; i < 100; ++i) {
        float drive = (enabled ? torque_v : 0) + hand_v - ke * omega;
        if (fabsf(omega) < 0.02f && fabsf(drive) < friction) omega = 0;
        else {
            float sign = omega ? copysignf(1, omega) : copysignf(1, drive);
            omega += dt * (drive - sign * friction) / (ke * inertia[scenario % 10]);
        }
        theta += (double)dt * omega;
        sensed += dt / 0.0003 * (theta - sensed);
    }
}
static void disable(void *ctx) { enabled = false; torque_v = 0; }
static bool enable(void *ctx) { ++starts; return enabled = key; }
static bool read_angle(void *ctx, float *rad, uint32_t *stamp)
{
    const double turn = 6.283185307179586;
    double wrapped = sensed - turn * floor(sensed / turn);
    *rad = (float)(fmod(round(wrapped * (4096 / turn)), 4096) * (turn / 4096));
    *stamp = tick * 1000;
    return encoder_ok;
}
static bool write_duty(void *ctx, MotorDutyABC d)
{
    float e = (float)fmod(-7 * theta - 299.21 * 0.01745329252, 6.283185307179586);
    float a = (2 * d.a - d.b - d.c) * 4, b = (d.b - d.c) * 6.92820323f;
    if (!enabled || !(hypotf(a, b) <= KNOB_LIMIT_V + 1e-4f)) ++errors;
    torque_v = MOTOR_2804_DIRECTION * (-a * sinf(e) + b * cosf(e));
    return true;
}
const MotorIO explorer_mini_io = {
    .enable = enable, .disable = disable, .read_angle = read_angle, .write_duty = write_duty
};
void board_init_spin_key(void) {}
void board_start_sampling(void) {}
bool board_fast_encoder(void) { return scenario / 10 != 8; }
bool board_spin_key(void) { return key; }
uint32_t board_sample_tick_ms(void) { return tick; }
bool board_refresh_spin(void) { return enabled; }
As5600Status board_encoder_status(void) { return encoder_ok ? AS5600_OK : AS5600_WEAK; }
unsigned board_level_keys(void)
{
    uint32_t t = tick - 1100;
    return tick >= 1100 && t < mode_presses * 80 && t % 80 < 40 ? 2 : 0;
}
bool board_send(const uint8_t *data, uint16_t len)
{
    if (len != 60) ++errors;
    memcpy(frame, data, sizeof frame);
    return true;
}
static void run(unsigned ms)
{
    while (ms--) {
        ++tick;
        step();
        motor_app_poll();
    }
}
/* Peak-to-peak true angle over the next 300 ms. */
static float wobble(void)
{
    double low = theta, high = theta;
    for (int i = 0; i < 300; ++i) {
        run(1);
        low = fmin(low, theta);
        high = fmax(high, theta);
    }
    return (float)(high - low);
}
#define CHECK(test) do { if (!(test)) { printf("case %u line %d x %.3f frame %.3f %.0f\n", \
    scenario, __LINE__, theta - start, frame[4], frame[1]); return 1; } } while (0)

int main(void)
{
    const float deg = 0.01745329252f;
    unsigned test = scenario / 10;
    double start = theta;
    mode_presses = test < 5 ? test : 0;
    motor_app_init();
    run(2000);
    CHECK(!enabled && frame[1] == 1 && frame[0] == 12);
    key = true;
    run(1500);
    if (test == 8) {
        CHECK(starts == 0);
        return 0;
    }
    CHECK(enabled && frame[1] == 3 && frame[10] == mode_presses);
    CHECK(wobble() < 0.2f * deg);                 /* no hum at rest */

    if (test == KNOB_DETENT) {
        hand_v = 0.15f;                           /* below the click */
        run(500);
        CHECK(theta - start > 1 * deg && theta - start < 12 * deg && frame[11] == 0);
        hand_v = 0;
        run(500);
        CHECK(fabs(theta - start) < 2 * deg);
        while (theta - start < 22 * deg && tick < 6000) {
            hand_v = 0.6f;
            run(1);
        }
        hand_v = 0;
        run(800);
        CHECK(frame[11] >= 1 && fabs(remainder(theta - start, 30 * deg)) < 2 * deg);
        CHECK(wobble() < 0.2f * deg);
    } else if (test == KNOB_SPRING) {
        hand_v = 0.4f;
        run(1000);
        CHECK(theta - start > 14 * deg && theta - start < 24 * deg);
        hand_v = 0;
        run(1500);
        CHECK(fabs(theta - start) < 3 * deg && wobble() < 0.2f * deg);
    } else if (test == KNOB_ENDSTOP) {
        hand_v = 0.1f;
        run(300);
        CHECK(frame[4] == 0);                     /* free inside the range */
        run(2500);
        CHECK(theta - start > 59 * deg && theta - start < 63 * deg);
        hand_v = 0.4f;
        run(800);
        CHECK(theta - start < 68 * deg && wobble() < 0.3f * deg);
        hand_v = -0.4f;
        run(2500);
        CHECK(theta - start > -68 * deg && theta - start < -62 * deg);
    } else if (test == KNOB_VISCOUS) {
        hand_v = 0.3f;
        run(1000);
        CHECK(omega > 3 && omega < 7);            /* about 11 without drag */
        hand_v = 0;
        run(800);
        CHECK(wobble() < 0.2f * deg);
    } else if (test == KNOB_BOUNDED) {
        CHECK(fabs(theta - start) < 2 * deg && frame[11] == 0);
        hand_v = 0.5f;
        run(2500);
        CHECK(frame[11] == 5 && theta - start < 84 * deg);
        hand_v = 0;
        run(800);
        CHECK(fabs(theta - start - 75 * deg) < 2 * deg && wobble() < 0.2f * deg);
        hand_v = -0.5f;
        run(3500);
        CHECK(frame[11] == -4 && theta - start > -69 * deg);
    } else if (test == 5) {                       /* hand spins it too fast */
        hand_v = 2.0f;
        run(500);
        CHECK(!enabled && frame[1] == 5 && frame[9] == 5);
    } else if (test == 6) {                       /* sensor loss latches */
        encoder_ok = false;
        run(1);
        CHECK(!enabled);
        encoder_ok = true;
        run(3000);
        CHECK(!enabled && starts == 1 && frame[1] == 5 && frame[9] == 3);
    } else if (test == 7) {                       /* release, then run again */
        key = false;
        run(20);
        CHECK(!enabled && frame[4] == 0 && frame[9] == 2);
        run(1500);
        CHECK(frame[1] == 1);
        key = true;
        run(1200);
        CHECK(enabled && starts == 2);
    }
    key = false;
    run(1);
    CHECK(!enabled && errors == 0);
    return 0;
}
