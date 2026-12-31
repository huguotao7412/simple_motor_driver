/* One reset per scenario. Reconstruct q voltage from the PWM outputs. */
#include "App/app.h"
#include "Targets/explorer_mini/board.h"
#include <math.h>
#include <string.h>

volatile unsigned scenario;
#ifdef FOC_SMOOTH
/* Limited braking: up to 0.10 V against the commanded direction. */
#define BRAKE_V 0.10001f
#else
#define BRAKE_V 0.00001f
#endif
#ifndef EXPECT_VERSION
#ifdef FOC_150RPM
#define EXPECT_VERSION 8
#else
#define EXPECT_VERSION 7
#endif
#endif
static uint32_t tick;
static bool key, enabled;
static unsigned starts, powered, errors;
#ifdef FOC_RIPPLE
enum { CHANNELS = 15 };       /* I14 is the compensation voltage */
static unsigned compensated;
#else
enum { CHANNELS = 14 };
#endif
static float angle, speed, q, frame[CHANNELS];
#ifdef FOC_LOW_LATENCY
#include "Control/commutation.h"
static float lead;
#endif

static void disable(void *ctx) { enabled = false; q = 0; }
static bool enable(void *ctx) { ++starts; return enabled = key; }
static bool read_angle(void *ctx, float *rad, uint32_t *stamp)
{
#ifdef FOC_150RPM
    /* Synthetic plants only. Scenario 5 cannot reach the high setpoint. */
    speed += 0.05f * (-(scenario == 5 ? 30 : 40) * q - speed);
    if (scenario == 4 && tick >= 3900) speed = -27; /* above the 240 rpm trip */
#else
    speed += 0.05f * (-30 * q - speed);
#endif
    if (scenario != 2) angle += speed * 0.001f;
    if (angle < 0) angle += 6.283185307f;
    if (angle >= 6.283185307f) angle -= 6.283185307f;
    *rad = angle;
    *stamp = tick * 1000;
    return !(scenario == 3 && tick == 3700);
}
static bool write_duty(void *ctx, MotorDutyABC d)
{
    float e = -7 * angle - 299.21f * 0.01745329252f;
    float a = (2 * d.a - d.b - d.c) * 4;
    float b = (d.b - d.c) * 6.92820323f;
    q = -a * sinf(e) + b * cosf(e);
#ifdef FOC_LOW_LATENCY
    /* The vector leads the measured angle, so compare its length here and its
       direction in board_send(), where the speed estimate is visible. */
    lead = atanf((-a * cosf(e) - b * sinf(e)) / q);
    q = copysignf(hypotf(a, b), q);
#endif
#ifdef FOC_150RPM
    if (!enabled || !key || !(fabsf(q) <= 0.80001f)) ++errors;
    if (scenario == 2 && fabsf(q) > 0.35001f) ++errors;
#else
    if (!enabled || !key || !(fabsf(q) <= 0.20001f)) ++errors;
#endif
    return true;
}
const MotorIO explorer_mini_io = {
    .enable = enable, .disable = disable, .read_angle = read_angle, .write_duty = write_duty
};
void board_init_spin_key(void) {}
void board_start_sampling(void) {}
bool board_fast_encoder(void) { return scenario != 6; }
bool board_spin_key(void) { return key; }
uint32_t board_sample_tick_ms(void) { return tick; }
bool board_refresh_spin(void) { return enabled; }
As5600Status board_encoder_status(void) { return AS5600_OK; }
unsigned board_level_keys(void)
{
    if (scenario == 1 && tick >= 1050 && tick < 1120) return 4;
    if (tick >= 2900 && tick < 3300) return 2;
    if (tick >= 3500 && tick < 3570) return 2;
    if (tick >= 3800 && tick < 3870) return 4;
    if (tick >= 4200 && tick < 4270) return 1;
    if (tick >= 6300 && tick < 6370) return 4;
    return 0;
}
bool board_send(const uint8_t *data, uint16_t len)
{
    if (len != 4 * CHANNELS + 4) { ++errors; return false; }
    memcpy(frame, data, sizeof frame);
#ifdef FOC_150RPM
    float following = fminf(fabsf(frame[12]), fmaxf(0, -frame[10] * frame[6]));
    if (frame[0] != EXPECT_VERSION || fabsf(q) > 0.35001f + 0.002f * 9.549297f * following) ++errors;
#else
    if (frame[0] != EXPECT_VERSION) ++errors;
#endif
    if (fabsf(frame[4] - q) > 0.00001f) ++errors;
#ifdef FOC_RIPPLE
    if (!(fabsf(frame[14]) <= 0.08001f)) ++errors;
    if (enabled && frame[14] != 0) ++compensated;
    /* KEY2 at 3800 ms turns compensation off, it does not reverse the motor. */
    if ((!enabled || (scenario <= 1 && starts == 1 && tick >= 3900)) && frame[14] != 0)
        ++errors;
#endif
#ifdef FOC_LOW_LATENCY
    if (enabled && fabsf(q) > 0.02f &&
        fabsf(lead - commutation_lead(frame[6])) > 0.001f) ++errors;
#endif
    if (scenario <= 1 && enabled) {
        int sign = (scenario == 1 ? -1 : 1) * (starts == 1 ? 1 : -1);
#ifdef FOC_150RPM
        int rpm = tick < 2920 ? 10 : tick < 3520 ? 15 : tick < 4220 ? 25 : 15;
        if (tick == 2800 || tick == 3500 || tick == 4200 || tick == 5000) {
            if (fabsf(frame[12] * 9.549297f - frame[11]) > 0.01f ||
                fabsf(frame[13] - frame[11]) > 4) ++errors;
        }
#else
        int rpm = tick < 2920 ? 10 : tick < 3520 ? 20 : tick < 4220 ? 30 : 20;
        if ((tick == 2800 || tick == 3400 || tick == 4100 || tick == 5000 || tick == 8100)
            && fabsf(frame[13] - frame[11]) > 2) ++errors;
#endif
        if (frame[10] != sign || frame[11] != -sign * rpm || q * sign < -BRAKE_V) ++errors;
    }
    return true;
}
int main(void)
{
    motor_app_init();
    for (tick = 1; tick <= 8400; ++tick) {
        key = (tick >= 1200 && tick < 5100) || (tick >= 6500 && tick < 8200);
        motor_app_poll();
        if (enabled) {
            ++powered;
            if (!key || tick < 2200 || (tick >= 5100 && tick < 7500)) return 1;
        }
    }
    if (scenario == 6) return starts != 0 || powered != 0 || frame[1] != 0;
    if (errors || enabled || frame[4] != 0 || frame[12] != 0) return 2;
#ifdef FOC_150RPM
#ifdef FOC_RIPPLE
    if (scenario <= 1 && !compensated) return 3;
#endif
    if (scenario == 4) return starts != 1 || frame[1] != 5 || frame[9] != 5 ||
                              powered < 1700 || powered > 1760;
    if (scenario == 5) return starts != 2 || powered != 3600 || frame[9] != 2;
#endif
    if (scenario >= 2)
        return starts != 1 || frame[1] != 5 || frame[9] != (scenario == 2 ? 8 : 3)
            || powered != (scenario == 2 ? 1000 : 1500);
    return starts != 2 || powered != 3600 || frame[1] != 4 || frame[9] != 2;
}
