#ifndef MOTOR_IO_H
#define MOTOR_IO_H

#include <stdbool.h>
#include "../Control/motor_types.h"

/* A missing operation is NULL. Never substitute zeros for missing feedback. */
typedef struct {
    void *context;
    void (*disable)(void *context);
    bool (*enable)(void *context);
    bool (*write_duty)(void *context, MotorDutyABC duty); /* [0, 1] per phase */
    bool (*read_angle)(void *context, float *single_turn_rad, uint32_t *sample_us);
    /* NULL on boards without phase sensing. Require a matching PWM cycle. */
    bool (*read_current)(void *context, MotorCurrentSample *sample);
} MotorIO;

#endif
