/* ARM simulation with mocked board, one reset per scenario. */
#include "App/app.h"
#include "Targets/explorer_mini/board.h"
#include <string.h>
#include <math.h>
volatile unsigned scenario;
static uint32_t tick;
#if MOTOR_EXPERIMENT == EXP_ALIGNMENT
#include "Control/alignment.h"
static float report[14];
#elif MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
static float report[14], mechanical, q, velocity, position, observed, peak;
static int expected_sign(void)
{
    if (scenario == 21 || scenario == 26 || (scenario == 24 && tick >= 3840))
        return -FOC_SIGN;
    return FOC_SIGN;
}
static float expected_level(void)
{
    if (scenario == 15 || scenario == 19) return 30;
    if (scenario == 16 || scenario == 17) return 20;
    return 10;
}
unsigned board_level_keys(void)
{
    if (scenario == 21 || scenario == 26) return tick >= 1030 && tick < 1190 ? 4 : 0;
    if (scenario == 22) return (tick >= 1030 && tick < 1070) ||
                               (tick >= 1110 && tick < 1150) ? 4 : 0;
    if (scenario == 23) return (tick >= 1300 && tick < 1500) ||
                               (tick >= 2250 && tick < 2400) ? 4 : 0;
    if (scenario == 24 || scenario == 14) return tick >= 3820 && tick < 3860 ? 4 : 0;
    if (scenario == 25) return tick >= 1030 && tick < 1100 ? 6 : 0;
    if (tick >= 2250 && tick < 2350) return 2;
    if (tick < 1010 || tick >= 1200) return 0;
    unsigned t = tick - 1010;
    if (scenario == 15 || scenario == 16 || scenario == 19)
        return t % 60 < 30 ? (scenario == 16 && t >= 120 ? 1 : 2) : 0;
    if (scenario == 17) return 2;
    if (scenario == 18) return t < 40 ? 1 : t < 80 ? 0 : t < 90 ? 2 : 3;
    return 0;
}
static unsigned writes, wraps;
static float last_e;
#endif
static bool enabled;
static bool pressed;
static As5600Status status;
static unsigned starts, powered_ticks, bad_duty;
static float state;
static void disable(void *ctx) { enabled = false; }
static bool enable(void *ctx) { ++starts; return enabled = pressed; }
static bool read_angle(void *ctx, float *rad, uint32_t *stamp)
{
    *rad = 0;
#if MOTOR_EXPERIMENT == EXP_ALIGNMENT
    float cmd = tick >= 2200 ? alignment_command(tick - 2200) : 0;
    float sign = scenario == 6 ? 1 : -1;
    float pos = sign * (-0.2f + cmd / (scenario == 8 ? 6 : 7));
    if (scenario == 7) pos = 0;
    if (scenario == 9 && tick > 6000) pos += 0.045f;
    if (scenario == 10 && tick == 6300) pos += 0.03f;
    *rad = pos < 0 ? pos + 6.283185307f : pos;
#endif
    *stamp = tick * 1000;
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    if (tick < 1000) *rad = tick * 0.006283185307f;
    if (tick > 2200) {
        float travel = (tick - 2200) * 0.004f;
        *rad = FOC_SIGN > 0 ? 6.283185307f - travel : travel;
        if (scenario == 6 && tick == 2300) *rad += 0.1f;
        if (scenario == 7 && tick == 2300) *stamp -= 1000;
        if (scenario == 10 && tick >= 2300)
            *rad = fmodf(*rad + 6.283185307f - FOC_SIGN * 0.023f * (tick - 2299), 6.283185307f);
        if (scenario == 11 && tick == 2300) *rad = NAN;
        if (tick > 2500) *rad = 0;
        if ((scenario >= 15 && scenario <= 18) || (scenario >= 21 && scenario <= 25)) {
            /* Synthetic first-order plant with 20 ms time constant. */
            velocity += 0.05f * (-30 * (enabled ? q : 0) - velocity);
            position += 0.001f * velocity;
            *rad = position < 0 ? position + 6.283185307f : position;
            if (tick == 2420) observed = -FOC_SIGN * velocity;
        }
        if (scenario == 19) *rad = 0;
        if (scenario == 20) *rad = 6.283185307f - *rad;
    }
    mechanical = *rad;
#endif
    return status == AS5600_OK;
}
static bool write_duty(void *ctx, MotorDutyABC duty)
{
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    ++writes;
    float e = -7 * mechanical - 299.21f * 0.01745329252f;
    float alpha = (2 * duty.a - duty.b - duty.c) * 4;
    float beta = (duty.b - duty.c) * 6.92820323f;
    uint32_t ms = tick - (starts == 2 ? 4900 : 2200);
    q = -alpha * sinf(e) + beta * cosf(e);
    peak = fmaxf(peak, fabsf(q));
    if (expected_sign() * q < -0.00001f ||
        fabsf(q) > 0.2f * fminf(1, fminf(ms, 300 - ms) / 75) + 0.00001f) ++bad_duty;
    if (!enabled || fabsf(alpha + q * sinf(e)) > 0.00002f ||
        fabsf(beta - q * cosf(e)) > 0.00002f) ++bad_duty;
    if (scenario == 8 && tick == 2300) return false;
#endif
    float values[] = {duty.a, duty.b, duty.c};
    for (unsigned i = 0; i < 3; ++i)
        if (!(values[i] >= 0.45f && values[i] <= 0.55f)) ++bad_duty;
    return true;
}
const MotorIO explorer_mini_io = {
    .disable = disable, .enable = enable, .read_angle = read_angle, .write_duty = write_duty
};
void board_init_spin_key(void) {}
void board_start_sampling(void) {}
bool board_spin_key(void) { return pressed; }
uint32_t board_sample_tick_ms(void) { return tick; }
bool board_refresh_spin(void) { return enabled; }
As5600Status board_encoder_status(void) { return status; }
bool board_send(const uint8_t *data, uint16_t len)
{
    memcpy(&state, data + 4, 4);
#if MOTOR_EXPERIMENT == EXP_ALIGNMENT
    if (len != 60) return false;
    memcpy(report, data, sizeof report);
#elif MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    if (len != 60) { ++bad_duty; return false; }
    memcpy(report, data, sizeof report);
    if (scenario == 22 && tick == 1080 && report[10] != -FOC_SIGN) ++bad_duty;
    if (scenario >= 21 && tick >= 1200 && report[10] != expected_sign()) ++bad_duty;
    if (state == 3 && (fabsf(report[4] - q) > 0.00001f ||
        fabsf(report[13] - report[6] * 9.549297f) > 0.001f)) ++bad_duty;
    if (tick <= 1000 && status == AS5600_OK) {
        if (report[8] > last_e && tick > 10) ++wraps;
        last_e = report[8];
        if (last_e < 0 || last_e >= 360 ||
            fabsf(remainderf(last_e + 7 * report[7] + 299.21f, 360)) > 0.002f) ++bad_duty;
    }
#endif
    return true;
}

int main(void)
{
    motor_app_init();
    for (tick = 1; tick <= 8000; ++tick) {
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
        if (tick > ((scenario >= 12 && scenario <= 14) || scenario == 24 ? 5400 : 2700)) break;
        if (scenario == 9 && tick >= 2300 && tick <= 2302) continue;
#endif
        pressed = scenario == 1 || tick >= 1200;
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
        if ((scenario >= 12 && scenario <= 14) || scenario == 24) {
            if (scenario == 14 && tick == 2300) status = AS5600_WEAK;
            if (tick == 2301) status = AS5600_OK;
            if (tick >= (scenario == 12 ? 2300 : 2800) && tick < 3900) pressed = false;
            if (tick == 3891 && scenario != 14 &&
                (state != 1 || report[9] != (scenario == 12 ? 2 : 1))) return 7;
            if (tick == 4911 && scenario != 14 &&
                (state != 3 || report[9] != 0)) return 8;
        }
#endif
        if (scenario == 2 && tick == 2300) pressed = false;
        if (scenario == 3 && tick == 2300) status = AS5600_WEAK;
        if (scenario == 4 && tick == 2300) status = AS5600_BUS_ERROR;
        if (scenario == 5) status = AS5600_WEAK;
        motor_app_poll();
        if (enabled) {
            if (tick < 2200 || !pressed || status != AS5600_OK) return 1;
            powered_ticks++;
        }
    }
    if (enabled || bad_duty) return 2;
    if (scenario == 1 || scenario == 5) return starts != 0;
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    if (report[11] != -expected_sign() * expected_level() || report[12] != 0) return 9;
    if (scenario == 24) return starts != 2 || powered_ticks != 600 || state != 4 || report[9] != 1;
    if (scenario == 20 || scenario == 26) return state != 5 || report[9] != 7 || powered_ticks != 50;
    /* Conditional integration may stop one 1 ms integral step below the cap. */
    if (scenario == 19 && peak < 0.197f) return 10;
    if (scenario >= 15 && scenario <= 18 &&
        fabsf(observed / (expected_level() * 0.104719755f) - 1) > 0.22f) return 11;
    if (scenario >= 15)
        return starts != 1 || powered_ticks != 300 || writes != 299 || state != 4;
    if (scenario == 14)
        return starts != 1 || powered_ticks != 100 || state != 5 || report[9] != 3;
    if (scenario >= 12)
        return starts != 2 || powered_ticks != (scenario == 12 ? 400 : 600) ||
               state != 4 || report[9] != 1;
    const int expected[] = {1,0,2,3,3,0,5,4,6,4,5,3};
    if (starts != 1 || wraps != 7 || report[0] != 6 || report[4] != 0 ||
        report[9] != expected[scenario] || report[10] != FOC_SIGN) return 4;
    if (state != (scenario <= 2 ? 4 : 5)) return 5;
    if (scenario == 10) return powered_ticks < 101 || powered_ticks > 140;
    if (!scenario && writes != 299) return 6;
    return powered_ticks != (scenario ? 100 : 300);
#elif MOTOR_EXPERIMENT == EXP_ALIGNMENT
    if (starts != 1 || report[0] != 5 || report[4] != 0) return 4;
    if (scenario >= 2 && scenario <= 4)
        return state != 5 || report[10] != 0 || report[13] != 0 || powered_ticks != 100;
    if (powered_ticks != 4200) return 5;
    if (scenario >= 7) {
        int expected = scenario == 9 ? 4 : scenario == 10 ? 2 : 3;
        return state != 5 || report[10] != 0 || report[13] != expected;
    }
    if (state != 4 || report[13] != 1 || report[10] != (scenario == 6 ? 1 : -1)) return 6;
    if (fabsf(report[11] - 279.7859f) > 0.01f) return 7;
    return 0;
#else
    if (starts != 1 || powered_ticks != (scenario == 0 ? 4500 : 100)) return 3;
    return state != (scenario >= 3 ? 5 : 4);
#endif
}
