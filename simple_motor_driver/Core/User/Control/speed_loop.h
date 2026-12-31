#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

/* Voltage-mode speed PI. Speeds are projected onto the commanded direction,
   so reference and output are positive while driving. SI units, volts. */
typedef struct {
    float integral_v;
} SpeedLoop;

typedef struct {
    float kp;                 /* V / (rad/s) */
    float ki;                 /* V / rad */
} SpeedGains;

SpeedGains speed_loop_gains(float reference_rad_s);
/* Braking floor (<= 0). It fades to zero with speed, so the loop can slow the
   rotor but cannot drive it backwards from standstill. */
float speed_loop_floor(float velocity_rad_s);
/* extra_v is added before clamping (ripple compensation, normally zero). */
float speed_loop_update(SpeedLoop *loop, float reference_rad_s,
                        float velocity_rad_s, float extra_v, float dt,
                        float low_v, float high_v);

#endif
