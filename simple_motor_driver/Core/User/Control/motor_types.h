#ifndef MOTOR_TYPES_H
#define MOTOR_TYPES_H

#include <stdint.h>

typedef struct {
    float position_rad;       /* Continuous mechanical angle */
    float velocity_rad_s;
} MotorMotion;

typedef struct {
    float d_v;
    float q_v;
} MotorVoltageDQ;

typedef struct {
    float a;
    float b;
    float c;
} MotorDutyABC;

typedef struct {
    float a_a;
    float b_a;
    float c_a;                /* Measured or reconstructed */
    uint32_t pwm_cycle;
} MotorCurrentSample;

#endif
