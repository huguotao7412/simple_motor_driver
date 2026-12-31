#ifndef EXPLORER_MINI_BOARD_H
#define EXPLORER_MINI_BOARD_H

#include "../../Ports/motor_io.h"
#include "../../Devices/as5600/as5600.h"

extern const MotorIO explorer_mini_io;
void board_start_sampling(void);
void board_init_spin_key(void);
bool board_spin_key(void);
unsigned board_level_keys(void);
bool board_refresh_spin(void);
void board_start_bench_pwm(void);
void board_pwm_snapshot(float duty_percent[3]);
uint32_t board_sample_tick_ms(void);
As5600Status board_encoder_status(void);
/* Select the 0.55 ms AS5600 filter. Call before each run, bridge disabled. */
bool board_fast_encoder(void);
/* Unpowered hand-turn telemetry only. Never use as motor feedback. */
bool board_read_hand_angle(float *rad, uint32_t *sample_us);
typedef struct {
    int raw_count;
    int agc;
    int magnitude;
} EncoderDiagnostics;

EncoderDiagnostics board_encoder_diagnostics(void);
bool board_send(const uint8_t *data, uint16_t size);

#endif
