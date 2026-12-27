#include "app.h"
#if MOTOR_EXPERIMENT == EXP_SVPWM_BENCH
#include "../Control/svpwm.h"
#include "../Services/justfloat.h"
#include "../Targets/explorer_mini/board.h"
#include "main.h"

static const MotorIO *const io = &explorer_mini_io;
static uint32_t last_tick;
static uint32_t last_tx;
static uint32_t phase_ms;
static uint32_t missed_ticks;

void motor_app_init(void)
{
    io->disable(io->context);
    board_start_bench_pwm();
    board_start_sampling();
}

void motor_app_poll(void)
{
    uint32_t now = board_sample_tick_ms();
    uint32_t elapsed = now - last_tick;
    if (!elapsed) return;
    last_tick = now;
    missed_ticks += elapsed - 1u;
    phase_ms = (phase_ms + elapsed % 1000u) % 1000u;

    /* Virtual 12 V bus and 1 Hz electrical sweep. No encoder or bridge. */
    float angle = phase_ms * (6.283185307f / 1000.0f);
    MotorDutyABC duty;
    if (!svpwm_compute((MotorVoltageDQ){0, 4.8f}, angle, 12.0f, &duty)
        || !io->write_duty(io->context, duty)) {
        io->disable(io->context);
        Error_Handler();
        return;
    }
    if (now - last_tx >= 10u) {
        last_tx = now;
        float channels[6];
        board_pwm_snapshot(channels);
        channels[3] = phase_ms * 0.36f;
        channels[4] = channels[0] - channels[1];
        channels[5] = (float)missed_ticks;
        uint8_t frame[sizeof channels + 4];
        justfloat_encode(frame, channels, 6);
        (void)board_send(frame, sizeof frame);
    }
}
#elif MOTOR_EXPERIMENT != EXP_HAND_TURN && !POWERED_EXPERIMENT
#error "Unknown MOTOR_EXPERIMENT"
#endif
