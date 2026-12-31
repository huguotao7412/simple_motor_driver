#ifndef HAPTIC_KNOB_H
#define HAPTIC_KNOB_H

#include <stdint.h>

typedef enum {
    KNOB_DETENT,              /* 12 clicks per turn, endless */
    KNOB_SPRING,              /* returns to the anchor */
    KNOB_ENDSTOP,             /* free within +-60 deg, then a wall */
    KNOB_VISCOUS,             /* drag proportional to speed */
    KNOB_BOUNDED,             /* 10 clicks between two walls */
    KNOB_MODES
} KnobMode;

typedef struct {
    KnobMode mode;
    float anchor_rad;         /* zero position of the current feel */
    float fade;               /* 0 to 1 after a start or mode change */
} HapticKnob;

/* 0.6 V over about 2.75 ohm per phase is about 0.22 A with the rotor held.
   There is no current sensor to verify it. */
#define KNOB_LIMIT_V 0.60f

void knob_select(HapticKnob *knob, KnobMode mode, float position_rad);
/* Requested voltage, positive pushes toward increasing mechanical angle.
   Convert to Uq with the motor direction. */
float knob_update(HapticKnob *knob, float position_rad, float velocity_rad_s,
                  float dt);
/* Click number, 0 at the anchor. Zero in modes without clicks. */
int knob_detent(const HapticKnob *knob, float position_rad);

#endif
