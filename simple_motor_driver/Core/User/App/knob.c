#include "app.h"
#if MOTOR_EXPERIMENT == EXP_HAPTIC_KNOB
#include "../Config/motor_2804.h"
#include "../Control/angle_tracker.h"
#include "../Control/commutation.h"
#include "../Control/svpwm.h"
#include "../Experiments/HapticKnob/haptic_knob.h"
#include "../Services/justfloat.h"
#include "../Targets/explorer_mini/board.h"

/* State and stop numbers match the voltage FOC telemetry. */
enum KnobState { WAIT_RELEASE, READY, HOLD, RUN, DONE, FAULT };
enum KnobStop { NONE = 0, RELEASED = 2, SENSOR = 3, TIMING = 4, SPEED = 5, OUTPUT = 6 };

static const MotorIO *const io = &explorer_mini_io;
static const float speed_trip = 30.0f;
/* Shorter than the tracker's 15 ms filter, which is too late for stiff feels. */
static const float fast_filter_s = 0.003f;
static enum KnobState state;
static enum KnobStop reason;
static AngleTracker tracker;
static HapticKnob knob;
static KnobMode mode;
static uint32_t last_tick, last_tx, since;
static float fast_velocity, uq, electrical;

static void stop(enum KnobState next, enum KnobStop why)
{
    io->disable(io->context);
    uq = 0;
    state = next;
    reason = why;
}

/* KEY_UP next feel, KEY1 previous. Debounced, one step per press. */
static void select_mode(uint32_t now, bool allowed)
{
    static unsigned previous;
    static uint32_t changed;
    static bool armed;
    unsigned keys = board_level_keys() & 3u;
    if (!allowed || keys == 3u) armed = false;
    if (keys != previous) {
        previous = keys;
        changed = now;
    }
    if (now - changed < 20u) return;
    if (!keys) {
        armed = true;
    } else if (armed) {
        armed = false;
        mode = (KnobMode)((mode + (keys == 2u ? 1u : KNOB_MODES - 1u)) % KNOB_MODES);
        if (state == RUN) knob_select(&knob, mode, tracker.motion.position_rad);
    }
}

static bool drive(float dt)
{
    uq = MOTOR_2804_DIRECTION * knob_update(&knob, tracker.motion.position_rad,
                                            fast_velocity, dt);
    if (!(fabsf(uq) <= KNOB_LIMIT_V)) return false;
    MotorDutyABC duty;
    return svpwm_compute((MotorVoltageDQ){0, uq},
                         electrical + commutation_lead(fast_velocity), 12.0f, &duty) &&
           io->write_duty(io->context, duty) && board_refresh_spin();
}

void motor_app_init(void)
{
    io->disable(io->context);
    board_init_spin_key();
    board_start_sampling();
}

static void send_frame(bool valid, bool key, float rad)
{
    const float degrees = 57.29578f;
    float x = tracker.motion.position_rad - knob.anchor_rad;
    float channels[] = {
        12, (float)state, (float)key, (float)board_encoder_status(), uq,
        valid ? x * degrees : 0, valid ? fast_velocity : 0,
        valid ? rad * degrees : -1, valid ? electrical * degrees : -1,
        (float)reason, (float)mode,
        valid ? (float)knob_detent(&knob, tracker.motion.position_rad) : 0,
        knob.fade, valid ? tracker.motion.velocity_rad_s * 9.549297f : 0,
    };
    uint8_t frame[sizeof channels + 4];
    justfloat_encode(frame, channels, sizeof channels / sizeof channels[0]);
    (void)board_send(frame, sizeof frame);
}

void motor_app_poll(void)
{
    uint32_t now = board_sample_tick_ms();
    if (now == last_tick) return;
    uint32_t gap = now - last_tick;
    last_tick = now;
    float rad = 0;
    uint32_t stamp = 0;
    bool valid = io->read_angle(io->context, &rad, &stamp) &&
                 rad >= 0 && rad < 6.283185307f;
    bool key = board_spin_key();
    bool late = gap > 3u || board_sample_tick_ms() - now >= 3u;
    float dt = 0;
    if (valid) {
        electrical = commutation_angle(rad);
        uint32_t elapsed = stamp - tracker.previous_us;
        float before = tracker.motion.position_rad;
        if (tracker.initialized && (!elapsed || elapsed > 3000u)) late = true;
        if (angle_update(&tracker, rad, stamp)) {
            fast_velocity = 0;                /* new segment */
        } else if (elapsed) {
            dt = elapsed * 1e-6f;
            float raw = (tracker.motion.position_rad - before) / dt;
            fast_velocity += dt / (fast_filter_s + dt) * (raw - fast_velocity);
        }
    }
    bool good = valid && !late;
    select_mode(now, good && ((state == READY && !key) || (state == RUN && key)));

    switch (state) {
    case WAIT_RELEASE:
    case DONE:
        if (key || !good) since = now;
        else if (now - since >= 1000u) state = READY;
        break;
    case READY:
        if (!good) {
            state = WAIT_RELEASE;
            since = now;
        } else if (key) {
            reason = NONE;
            since = now;
            /* Every run, since a sensor power cycle restores the slow filter. */
            state = board_fast_encoder() ? HOLD : WAIT_RELEASE;
        }
        break;
    case HOLD:
        if (!good) stop(FAULT, valid ? TIMING : SENSOR);
        else if (!key) state = READY;
        else if (now - since >= 1000u) {
            /* Starts at zero volts and fades in around the current angle. */
            knob_select(&knob, mode, tracker.motion.position_rad);
            if (io->enable(io->context)) state = RUN;
            else stop(FAULT, OUTPUT);
        }
        break;
    case RUN:
        if (!good) stop(FAULT, valid ? TIMING : SENSOR);
        else if (!key) {
            since = now;
            stop(DONE, RELEASED);
        } else if (fabsf(fast_velocity) > speed_trip) stop(FAULT, SPEED);
        else if (!drive(dt)) stop(FAULT, OUTPUT);
        break;
    case FAULT:
        break;                                /* latched until reset */
    }
    if (now - last_tx >= 10u) {
        last_tx = now;
        send_frame(valid, key, rad);
    }
}
#endif
