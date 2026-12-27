#include "app.h"
#if MOTOR_EXPERIMENT == EXP_HAND_TURN
#include "../Targets/explorer_mini/board.h"

#include "../Control/angle_tracker.h"
#include "../Services/justfloat.h"

static const MotorIO *const io = &explorer_mini_io;
static AngleTracker tracker;
static uint32_t errors;
static uint32_t last_read_ms;
static uint32_t last_tx_ms;
static float single_rad;
static uint32_t segment;
static uint32_t window_start_us;
static float min_rad;
static float max_rad;
static float span_deg = -1.0f;
static const float degrees = 360.0f / 6.283185307f;

/* Peak-to-peak travel over the last completed second. Interpret as jitter
   only while stationary. Unwrapped position avoids a spike at 0/360. */
static void track_hand_motion(uint32_t sample_us)
{
    bool restarted = angle_update(&tracker, single_rad, sample_us);
    float position = tracker.motion.position_rad;
    if (restarted) {
        ++segment;
        span_deg = -1.0f;
    } else if (sample_us - window_start_us < 1000000u) {
        if (position < min_rad) min_rad = position;
        if (position > max_rad) max_rad = position;
        return;
    } else {
        span_deg = (max_rad - min_rad) * degrees;
    }
    window_start_us = sample_us;
    min_rad = position;
    max_rad = position;
}

void motor_app_init(void)
{
    io->disable(io->context);
    board_start_sampling();
}

void motor_app_poll(void)
{
    uint32_t now = board_sample_tick_ms();
    /* Skip missed slots. Back off on failure so diagnostics still run. */
    uint32_t interval = tracker.initialized ? 1u : 10u;
    if (now - last_read_ms >= interval) {
        last_read_ms = now;
        uint32_t sample_us;
        if (board_read_hand_angle(&single_rad, &sample_us)) {
            track_hand_motion(sample_us);
        } else {
            ++errors;
            tracker = (AngleTracker){0};
            single_rad = 0.0f;
            span_deg = -1.0f;
        }
    }

    if (now - last_tx_ms >= 10u) {
        last_tx_ms = now;
        EncoderDiagnostics diag = board_encoder_diagnostics();
        const float channels[] = {
            single_rad * degrees, tracker.motion.position_rad * degrees,
            tracker.motion.velocity_rad_s, (float)board_encoder_status(),
            (float)errors, (float)(now % 1000u),
            (float)diag.raw_count, (float)diag.agc, (float)diag.magnitude,
            tracker.motion.position_rad / 6.283185307f, span_deg, (float)segment
        };
        uint8_t frame[sizeof channels + 4];
        justfloat_encode(frame, channels, sizeof channels / sizeof channels[0]);
        (void)board_send(frame, sizeof frame); /* Drop if DMA is busy. */
    }
}
#endif
