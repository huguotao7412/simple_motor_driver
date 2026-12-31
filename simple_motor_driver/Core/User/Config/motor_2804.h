#ifndef MOTOR_2804_H
#define MOTOR_2804_H

/* Stage 5, current phase order and sensor mounting only. */
enum { MOTOR_2804_POLE_PAIRS = 7, MOTOR_2804_DIRECTION = -1 };
#define MOTOR_2804_OFFSET_RAD (299.21f * 0.01745329252f)

/* Phase back-EMF per mechanical rad/s, estimated from the nominal 220 KV:
   60 / (2 pi 220 sqrt 3) = 0.0251. Not measured on this motor. */
#define MOTOR_2804_KE_V_S_RAD 0.025f

#endif
