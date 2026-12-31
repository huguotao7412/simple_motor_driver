#include "app.h"
#if POWERED_EXPERIMENT
#include "../Control/angle_tracker.h"
#include "../Control/svpwm.h"
#include "../Services/justfloat.h"
#include "../Targets/explorer_mini/board.h"

enum SpinState { WAIT_RELEASE, READY, HOLD, SPIN, DONE, FAULT };
static enum SpinState state;
static const MotorIO *const io = &explorer_mini_io;
static AngleTracker tracker;
static uint32_t last_tick, last_tx, since;
static float drive_v, initial_rad;
#if MOTOR_EXPERIMENT == EXP_ALIGNMENT
#include "../Control/alignment.h"
#include "../Config/motor_2804.h"
static Alignment alignment;
static float start_absolute, command_rad;
static int result;
#elif MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
#include "../Config/motor_2804.h"
#include <math.h>
#if FOC_SIGN != 1 && FOC_SIGN != -1
#error "Select initial FOC_SIGN=1 or -1"
#endif
enum { PULSE_MS = 300, RAMP_MS = 75 };
enum FocStop { NONE, COMPLETE, RELEASED, SENSOR, TIMING, SPEED, OUTPUT, REVERSED, STALLED };
#ifdef FOC_CONTINUOUS
static uint32_t motion_since;
static float motion_start;
#endif
static enum FocStop reason;
static float electrical;
#ifdef FOC_150RPM
#ifndef FOC_CONTINUOUS
#error "FOC_150RPM requires FOC_CONTINUOUS"
#endif
    /* Dense low-speed steps and progressively wider high-speed steps cover
       the MT measurement range with nine key-selected targets. */
    static const float levels[] = {
        10, 15, 25, 40, 60, 85, 115, 150, 200
    };
static const float speed_trip = 240.0f * 0.104719755f;
static const float voltage_cap = 0.80f;
#else
static const float levels[] = {10, 20, 30}; /* mechanical rpm magnitude */
static const float speed_trip = 12.0f;
static const float voltage_cap = 0.20f;
#endif
static float integral_v, reference;
static uint32_t previous_ms;
static unsigned level;
static int uq_sign = FOC_SIGN;
#ifdef FOC_SMOOTH
#ifndef FOC_150RPM
#error "FOC_SMOOTH requires FOC_150RPM"
#endif
#include "../Control/speed_loop.h"
static SpeedLoop speed_loop;
#endif
#ifdef FOC_LOW_LATENCY
#ifndef FOC_SMOOTH
#error "FOC_LOW_LATENCY requires FOC_SMOOTH"
#endif
#include "../Control/commutation.h"
#endif
#ifdef FOC_RIPPLE
#ifndef FOC_LOW_LATENCY
#error "FOC_RIPPLE requires FOC_LOW_LATENCY"
#endif
#include "../Control/ripple.h"
static Ripple ripple;
static bool ripple_on = true;
static float ripple_v;
#endif

/* Project sensor velocity onto the commanded direction. Never command
   an opposite-polarity q voltage. */
static float speed_voltage(uint32_t ms)
{
    float dt = (ms - previous_ms) * 0.001f;
    previous_ms = ms;
    const float direction = uq_sign * MOTOR_2804_DIRECTION;
#ifdef FOC_CONTINUOUS
    float ramp = ms < RAMP_MS ? (float)ms / RAMP_MS : 1.0f;
    float target = direction * levels[level] * 0.104719755f;
    float step = 1.04719755f * dt / 0.075f;
    reference += fminf(step, fmaxf(-step, target - reference));
#else
    uint32_t edge = ms < PULSE_MS / 2 ? ms : PULSE_MS - ms;
    float ramp = edge < RAMP_MS ? (float)edge / RAMP_MS : 1.0f;
    reference = direction * levels[level] * 0.104719755f * ramp;
#endif
    float error = direction * (reference - tracker.motion.velocity_rad_s);
    float limit = 0.20f * ramp;
#ifdef FOC_SMOOTH
    (void)error;
    float along = direction * tracker.motion.velocity_rad_s;
    float target_speed = direction * reference;
    float following = fminf(fabsf(reference), fmaxf(0.0f, along));
    limit = ramp * fminf(voltage_cap, 0.35f + 0.002f * 9.549297f * following);
    float extra = 0.0f;
#ifdef FOC_RIPPLE
    if (ripple_on)
        extra = ripple_update(&ripple, direction * tracker.previous_rad, target_speed,
                              along, dt, ramp >= 1.0f && reference == target);
    ripple_v = extra;
#endif
    return uq_sign * speed_loop_update(&speed_loop, target_speed, along, extra, dt,
                                       ramp * speed_loop_floor(along), limit);
#else
    float min_out = 0.0f;
#ifdef FOC_150RPM
    float following = fminf(fabsf(reference), fmaxf(0.0f, direction * tracker.motion.velocity_rad_s));
    limit = ramp * fminf(voltage_cap, 0.35f + 0.002f * 9.549297f * following);
    min_out = 0.0f;      /* 先关闭反向刹车，避免低速刹停触发反向抖动 */
    float kp = 0.25f;    /* 原 0.09 -> 0.15，避免 0.25 配合相位滞后自激 */
    float ki = 2.5f;     /* 原 0.8 -> 1.4 */
#elif defined(FOC_CONTINUOUS)
    float kp = 0.09f;
    float ki = 0.8f;
#else
    float kp = 0.06f;
    float ki = 0.8f;
#endif
    float p = kp * error;
    float candidate = integral_v + ki * error * dt;
    /* 积分仍钳在 >= 0，防止稳态倒转触发 REVERSED；靠负向 P 项实现瞬间点刹 */
    if ((error < 0.0f && p + candidate >= min_out) ||
        (error >= 0.0f && p + candidate <= limit)) {
        integral_v = fminf(limit, fmaxf(0.0f, candidate));
    }
    return uq_sign * fminf(limit, fmaxf(min_out, p + integral_v));
#endif
}

static void select_command(uint32_t now, bool allowed)
{
    static unsigned previous;
    static uint32_t changed;
    static bool armed;
    unsigned keys = board_level_keys();
    if (!allowed || (keys & (keys - 1u))) armed = false;
    if (keys != previous) {
        previous = keys;
        changed = now;
    }
    if (now - changed < 20u) return;
    if (!keys) {
        armed = true;
    } else if (armed) {
        if (keys == 1 && level > 0) --level;
        if (keys == 2 && level + 1 < sizeof levels / sizeof levels[0]) ++level;
#ifdef FOC_KEY2
        if (keys == 4 && state == READY) uq_sign = -uq_sign;
#ifdef FOC_RIPPLE
        /* While running, KEY2 compares with and without compensation. */
        if (keys == 4 && state == SPIN) {
            ripple_on = !ripple_on;
            ripple = (Ripple){0};
        }
#endif
#endif
        armed = false;
    }
}

static float electrical_angle(float mechanical)
{
    const float turn = 6.283185307f;
    float angle = MOTOR_2804_DIRECTION * MOTOR_2804_POLE_PAIRS * mechanical
                  - MOTOR_2804_OFFSET_RAD;
    angle = fmodf(angle, turn);
    if (angle < 0) angle += turn;
    return angle < turn ? angle : 0;
}
#endif

static void stop(enum SpinState next)
{
    io->disable(io->context);
    drive_v = 0;
    state = next;
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    if (reason == NONE) reason = OUTPUT;
    reference = integral_v = 0;
#ifdef FOC_SMOOTH
    speed_loop = (SpeedLoop){0};
#ifdef FOC_RIPPLE
    ripple = (Ripple){0};
    ripple_v = 0;
#endif
#endif
    previous_ms = 0;
#endif
}

static bool drive(uint32_t ms)
{
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    drive_v = speed_voltage(ms);
    if (!(fabsf(drive_v) <= voltage_cap)) return false;
    MotorVoltageDQ voltage = {0, drive_v};
    float angle = electrical;
#ifdef FOC_LOW_LATENCY
    angle += commutation_lead(tracker.motion.velocity_rad_s);
#endif
#else
#if MOTOR_EXPERIMENT == EXP_ALIGNMENT
    drive_v = ms < 500 ? 0.65f * (ms / 500.0f) : 0.65f;
    command_rad = alignment_command(ms);
    alignment_sample(&alignment, ms, start_absolute + (tracker.motion.position_rad - initial_rad));
    float angle = command_rad;
#else
    float t = ms * 0.001f;
    float turns = 0;
    drive_v = 0.65f;
    if (ms < 500) {
        drive_v *= t * 2;
    } else if (ms < 1000) {
        turns = 2 * (t - 0.5f) * (t - 0.5f);
    } else if (ms < 4000) {
        turns = 0.5f + 2 * (t - 1);
    } else {
        float remaining = 4.5f - t;
        turns = 7 - 2 * remaining * remaining;
    }
    float angle = turns * 6.283185307f;
#endif
    MotorVoltageDQ voltage = {drive_v, 0};
#endif
    MotorDutyABC duty;
    return svpwm_compute(voltage, angle,
                         12.0f, &duty) &&
           io->write_duty(io->context, duty) && board_refresh_spin();
}

void motor_app_init(void)
{
    io->disable(io->context);
    board_init_spin_key();
    board_start_sampling();
}

void motor_app_poll(void)
{
    uint32_t now = board_sample_tick_ms();
    if (now == last_tick) return;
    uint32_t gap = now - last_tick;
    last_tick = now;
    float rad;
    uint32_t stamp;
    bool valid = io->read_angle(io->context, &rad, &stamp);
    bool key = board_spin_key();
    bool late = gap > 3u || board_sample_tick_ms() - now >= 3u;
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    valid = valid && rad >= 0 && rad < 6.283185307f;
    float step_speed = 0;
    if (valid) {
        electrical = electrical_angle(rad);
        if (tracker.initialized) {
            uint32_t dt = stamp - tracker.previous_us;
            if (!dt || dt > 3000u) late = true;
            else {
                float delta = fabsf(rad - tracker.previous_rad);
                step_speed = fminf(delta, 6.283185307f - delta) * 1e6f / dt;
            }
        }
    }
#endif
    if (valid) angle_update(&tracker, rad, stamp);
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
    /* Require a fresh, uninterrupted release before the next hold. */
    if (state == DONE) {
        if (key || !valid || late) since = now;
        else if (now - since >= 1000u) state = READY;
    }
    bool allow_adjust = state == READY && !key;
#ifdef FOC_CONTINUOUS
    allow_adjust |= state == SPIN && key;
#endif
    select_command(now, valid && !late && allow_adjust);
#endif
    if (state != DONE && state != FAULT) {
        if (!valid || late) {
            if (state == SPIN || state == HOLD) {
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
                reason = valid ? TIMING : SENSOR;
#endif
                stop(FAULT);
            } else {
                state = WAIT_RELEASE;
                since = now;
                tracker = (AngleTracker){0};
            }
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
        } else if ((state == HOLD || state == SPIN) &&
                   (step_speed > 40 || fabsf(tracker.motion.velocity_rad_s) > speed_trip)) {
            reason = SPEED;
            stop(FAULT);
        } else if (state == SPIN && now - since >= 50u &&
                   uq_sign * MOTOR_2804_DIRECTION * tracker.motion.velocity_rad_s < -1.5f) {
            reason = REVERSED;
            stop(FAULT);
#endif
        } else if (state == WAIT_RELEASE) {
            if (key) since = now;
            else if (now - since >= 1000u) state = READY;
        } else if (state == READY && key) {
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
            reason = NONE;
#endif
            since = now;
            state = HOLD;
#ifdef FOC_LOW_LATENCY
            /* Every run, since a sensor power cycle restores the slow filter. */
            if (!board_fast_encoder()) state = WAIT_RELEASE;
#endif
        } else if (state == HOLD) {
            if (!key) state = READY;
            else if (now - since >= 1000u) {
                initial_rad = tracker.motion.position_rad;
#ifdef FOC_CONTINUOUS
                motion_since = now;
                motion_start = initial_rad;
#endif
#if MOTOR_EXPERIMENT == EXP_ALIGNMENT
                start_absolute = rad;
#endif
                since = now;
                if (io->enable(io->context)) state = SPIN;
                else stop(FAULT);
            }
        } else if (state == SPIN) {
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
#ifdef FOC_CONTINUOUS
            if (!key) {
                reason = RELEASED;
                stop(DONE);
                since = now;
            } else {
                float travel = (tracker.motion.position_rad - motion_start)
                               * uq_sign * MOTOR_2804_DIRECTION;
                if (travel >= 0.05f) {
                    motion_start = tracker.motion.position_rad;
                    motion_since = now;
                }
                if (now - motion_since >= 1000u) {
                    reason = STALLED;
                    stop(FAULT);
                } else if (!drive(now - since)) stop(FAULT);
            }
#else
            if (!key || now - since >= PULSE_MS) {
                reason = !key ? RELEASED : COMPLETE;
                stop(DONE);
                since = now;
            }
#endif
#elif MOTOR_EXPERIMENT == EXP_ALIGNMENT
            if (!key) stop(FAULT);
            else if (now - since >= ALIGN_END_MS) {
                bool complete = board_refresh_spin();
                stop(DONE);
                result = complete ? alignment_finish(&alignment, MOTOR_2804_POLE_PAIRS) : 0;
                if (result != 1) state = FAULT;
            }
#else
            if (!key || now - since >= 4500u) stop(DONE);
#endif
#ifndef FOC_CONTINUOUS
            else if (!drive(now - since)) stop(FAULT);
#endif
        }
    }
    if (now - last_tx >= 10u) {
        last_tx = now;
#ifdef FOC_RIPPLE
        const float version = 11;
#elif defined(FOC_LOW_LATENCY)
        const float version = 10;
#elif defined(FOC_SMOOTH)
        const float version = 9;
#elif defined(FOC_150RPM)
        const float version = 8;
#elif defined(FOC_CONTINUOUS)
        const float version = 7;
#else
        const float version = MOTOR_EXPERIMENT;
#endif
        float channels[] = {version, (float)state, (float)key,
            (float)board_encoder_status(), drive_v,
            valid ? (tracker.motion.position_rad - initial_rad) * 57.29578f : 0,
            valid ? tracker.motion.velocity_rad_s : 0,
#if MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC
            valid ? rad * 57.29578f : -1, valid ? electrical * 57.29578f : -1,
            (float)reason, uq_sign, MOTOR_2804_DIRECTION * uq_sign * levels[level],
            reference, valid ? tracker.motion.velocity_rad_s * 9.549297f : 0,
#endif
#ifdef FOC_RIPPLE
            ripple_v,
#endif
#if MOTOR_EXPERIMENT == EXP_ALIGNMENT
            command_rad * 57.29578f, alignment.forward_rad * 57.29578f,
            alignment.reverse_rad * 57.29578f, alignment.direction,
            alignment.offset_rad * 57.29578f, alignment.spread_rad * 57.29578f,
            (float)result,
#endif
        };
        uint8_t frame[sizeof channels + 4];
        justfloat_encode(frame, channels, sizeof channels / sizeof channels[0]);
        (void)board_send(frame, sizeof frame);
    }
}
#endif
