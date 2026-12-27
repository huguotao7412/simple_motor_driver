#include "angle_tracker.h"
#include <math.h>

enum {
    AS5600_COUNTS = 4096,
    T_COUNTS = 4,
    M_MIN_WINDOW_US = 1000
};

static const float tau = 6.283185307f;
static const float count_rad = 6.283185307f / 4096.0f;

static float wrapped_delta(float current, float previous)
{
    const float pi = 3.141592654f;
    float delta = current - previous;
    if (delta > pi) delta -= tau;
    if (delta < -pi) delta += tau;
    return delta;
}

static uint16_t angle_count(float rad)
{
    int32_t count = (int32_t)(rad * (4096.0f / tau) + 0.5f);
    count %= AS5600_COUNTS;
    if (count < 0) count += AS5600_COUNTS;
    return (uint16_t)count;
}

static void reset_estimator(AngleTracker *t, float rad, uint32_t sample_us)
{
    t->m_anchor_rad = rad;
    t->m_anchor_us = sample_us;
    t->m_speed_rad_s = 0;
    t->m_span_counts = 0;
    t->m_valid = true;
    t->previous_count = angle_count(rad);
    t->t_accum_counts = 0;
    t->t_direction = 0;
    t->t_last_cross_us = 0;
    t->t_period_us = 0;
    t->t_speed_rad_s = 0;
    t->count_initialized = true;
}

static void update_m_method(AngleTracker *t, float rad, uint32_t sample_us)
{
    uint32_t elapsed = sample_us - t->m_anchor_us;
    if (elapsed < M_MIN_WINDOW_US) return;
    float delta = wrapped_delta(rad, t->m_anchor_rad);
    t->m_speed_rad_s = delta * 1000000.0f / elapsed;
    t->m_span_counts = fabsf(delta) / count_rad;
    t->m_anchor_rad = rad;
    t->m_anchor_us = sample_us;
}

static uint32_t t_timeout_us(const AngleTracker *t)
{
    if (!t->t_period_us) return 20000u;
    uint32_t timeout = t->t_period_us * 3u;
    if (timeout < 20000u) timeout = 20000u;
    if (timeout > 250000u) timeout = 250000u;
    return timeout;
}

static void update_t_method(AngleTracker *t, uint16_t current_count,
                            uint32_t previous_us, uint32_t sample_us)
{
    int32_t delta = (int32_t)current_count - (int32_t)t->previous_count;
    if (delta > AS5600_COUNTS / 2) delta -= AS5600_COUNTS;
    if (delta < -AS5600_COUNTS / 2) delta += AS5600_COUNTS;

    if (delta) {
        int direction = delta > 0 ? 1 : -1;
        uint32_t step_count = (uint32_t)(delta > 0 ? delta : -delta);
        if (t->t_direction != direction) {
            t->t_direction = (int8_t)direction;
            t->t_accum_counts = 0;
            t->t_last_cross_us = 0;
            t->t_period_us = 0;
            t->t_speed_rad_s = 0;
        }

        uint32_t total = (uint32_t)t->t_accum_counts + step_count;
        uint32_t crossings = total / T_COUNTS;
        for (uint32_t i = 0; i < crossings; ++i) {
            /* Interpolate each threshold crossing within this sample period. */
            uint32_t count_to_cross = (T_COUNTS - t->t_accum_counts) +
                                      i * T_COUNTS;
            uint32_t dt = sample_us - previous_us;
            uint32_t cross_us = previous_us +
                (uint32_t)(((uint64_t)count_to_cross * dt + step_count / 2u) /
                           step_count);
            if (t->t_last_cross_us) {
                uint32_t period = cross_us - t->t_last_cross_us;
                if (period) {
                    t->t_period_us = period;
                    t->t_speed_rad_s = direction *
                        (T_COUNTS * count_rad) * 1000000.0f / period;
                }
            }
            t->t_last_cross_us = cross_us;
        }
        t->t_accum_counts = (uint16_t)(total % T_COUNTS);
    }

    if (t->t_last_cross_us &&
        sample_us - t->t_last_cross_us > t_timeout_us(t)) {
        t->t_last_cross_us = 0;
        t->t_period_us = 0;
        t->t_speed_rad_s = 0;
        t->t_accum_counts = 0;
    }
}

static float select_speed(const AngleTracker *t, uint32_t sample_us)
{
    bool m_valid = t->m_valid;
    bool t_valid = t->t_last_cross_us &&
                   sample_us - t->t_last_cross_us <= t_timeout_us(t) &&
                   t->t_speed_rad_s != 0;
    if (!m_valid) return t_valid ? t->t_speed_rad_s : 0;
    if (!t_valid) return t->m_speed_rad_s;

    /* Two counts are still quantized. Eight counts are already a good M sample. */
    float weight = (t->m_span_counts - 2.0f) / 6.0f;
    if (weight < 0) weight = 0;
    if (weight > 1) weight = 1;
    if (t->m_speed_rad_s * t->t_speed_rad_s < 0) {
        /* A direction change is handled by T first until M has a clear span. */
        weight = t->m_span_counts >= 8.0f ? 1.0f : 0.0f;
    }
    return t->t_speed_rad_s + weight * (t->m_speed_rad_s - t->t_speed_rad_s);
}

bool angle_update(AngleTracker *t, float rad, uint32_t sample_us)
{
    uint32_t elapsed = sample_us - t->previous_us;
    bool restarted = !t->initialized || elapsed > 10000u;
    if (restarted) {
        /* A long gap makes the turn count ambiguous. Start a new segment. */
        t->motion = (MotorMotion){0};
        t->initialized = true;
        t->previous_rad = rad;
        t->previous_us = sample_us;
        reset_estimator(t, rad, sample_us);
        return true;
    } else {
        if (!elapsed) return false;
        float delta = wrapped_delta(rad, t->previous_rad);
        t->motion.position_rad += delta;
        uint16_t current_count = angle_count(rad);
        update_m_method(t, rad, sample_us);
        update_t_method(t, current_count, t->previous_us, sample_us);
        float dt = elapsed * 1e-6f;
        float alpha = dt / (0.010f + dt);
        float estimate = select_speed(t, sample_us);
        t->motion.velocity_rad_s += alpha *
            (estimate - t->motion.velocity_rad_s);
        t->previous_count = current_count;
    }
    t->previous_rad = rad;
    t->previous_us = sample_us;
    return restarted;
}
