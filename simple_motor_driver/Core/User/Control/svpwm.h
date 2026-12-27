#ifndef MOTOR_SVPWM_H
#define MOTOR_SVPWM_H

#include <stdbool.h>
#include "motor_types.h"

/* Electrical angle in radians. Invalid input returns false and neutral duty.
   Vectors outside the linear circle are scaled uniformly to Vbus/sqrt(3). */
bool svpwm_compute(MotorVoltageDQ voltage, float angle_rad, float bus_v,
                   MotorDutyABC *out);

#endif
