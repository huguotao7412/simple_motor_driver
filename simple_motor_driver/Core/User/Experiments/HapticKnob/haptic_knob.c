#include "haptic_knob.h"
#include <math.h>

static const float turn = 6.283185307f;
static const float fade_s = 0.2f;

/* Volts, radians and seconds. Starting values, not tuned by hand yet. */
static const float detent_v = 0.40f;
static const float detent_pitch = 6.283185307f / 12.0f;
static const float spring_v_rad = 1.20f;
static const float wall_v_rad = 4.0f;
static const float stop_rad = 1.047197551f;           /* 60 deg each way */
static const float bounded_pitch = 6.283185307f / 24.0f;
static const float bounded_half = 4.5f;               /* clicks each way */
static const float damping = 0.006f;                  /* V / (rad/s) */
static const float viscous = 0.030f;

/* The feel may push the rotor only up to this speed. A wrong direction
   constant then gives a slow drift instead of a runaway. */
static const float drive_full = 8.0f;
static const float drive_none = 12.0f;

void knob_select(HapticKnob *knob, KnobMode mode, float position)
{
    knob->mode = mode;
    knob->fade = 0;
    knob->anchor_rad = position;
    /* Bounded mode has an even click count. Start resting on a click. */
    if (mode == KNOB_BOUNDED) knob->anchor_rad += 0.5f * bounded_pitch;
}

static float clamp(float value, float limit)
{
    return fminf(limit, fmaxf(-limit, value));
}

static float wall(float x, float half_range)
{
    return -wall_v_rad * (x - clamp(x, half_range));
}

float knob_update(HapticKnob *knob, float position, float velocity, float dt)
{
    float x = position - knob->anchor_rad;
    float volts = 0;
    float drag = damping;
    switch (knob->mode) {
    case KNOB_DETENT:
        volts = -detent_v * sinf(turn / detent_pitch * x);
        break;
    case KNOB_SPRING:
        volts = -spring_v_rad * x;
        break;
    case KNOB_ENDSTOP:
        volts = wall(x, stop_rad);
        if (fabsf(x) < stop_rad) drag = 0;            /* leave the travel free */
        break;
    case KNOB_VISCOUS:
        drag = viscous;
        break;
    case KNOB_BOUNDED: {
        float edge = bounded_half * bounded_pitch;
        /* Clicks rest at odd half pitches. Past the last one, only the wall. */
        volts = fabsf(x) < edge ? detent_v * sinf(turn / bounded_pitch * x)
                                : wall(x, edge);
        break;
    }
    default:
        return 0;
    }
    volts -= drag * velocity;
    if (volts * velocity > 0)
        volts *= fminf(1.0f, fmaxf(0.0f, (drive_none - fabsf(velocity)) /
                                         (drive_none - drive_full)));
    knob->fade = fminf(1.0f, knob->fade + dt / fade_s);
    return knob->fade * clamp(volts, KNOB_LIMIT_V);
}

int knob_detent(const HapticKnob *knob, float position)
{
    float x = position - knob->anchor_rad;
    if (knob->mode == KNOB_DETENT) return (int)lroundf(x / detent_pitch);
    if (knob->mode == KNOB_BOUNDED) {
        float index = roundf(x / bounded_pitch + 0.5f);
        return (int)fminf(5.0f, fmaxf(-4.0f, index));
    }
    return 0;
}
