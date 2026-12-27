#ifndef ANGLE_TRACKER_H
#define ANGLE_TRACKER_H

#include <stdbool.h>
#include "motor_types.h"

typedef struct {
    MotorMotion motion;
    float previous_rad;
    uint32_t previous_us;
    bool initialized;
    /* M-method state. The control loop still supplies every encoder sample. */
    float m_anchor_rad;
    float m_speed_rad_s;
    float m_span_counts;
    uint32_t m_anchor_us;
    bool m_valid;
    /* T-method state, based on groups of AS5600 raw-angle counts. */
    uint16_t previous_count;
    uint16_t t_accum_counts;
    int8_t t_direction;
    uint32_t t_last_cross_us;
    uint32_t t_period_us;
    float t_speed_rad_s;
    bool count_initialized;
} AngleTracker;

/* Zero-initialize before first use. Position is relative to the first sample. */
/* Returns true on the first sample of a new continuous segment. */
bool angle_update(AngleTracker *tracker, float rad, uint32_t sample_us);

#endif
