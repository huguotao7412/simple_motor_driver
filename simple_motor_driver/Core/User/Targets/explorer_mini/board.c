#include "board.h"
#include "../../App/app.h"
#include "main.h"
#include "tim.h"
#include "i2c.h"
#include "usart.h"
#include <string.h>

#define LEVEL_KEYS (MOTOR_EXPERIMENT == EXP_VOLTAGE_FOC || MOTOR_EXPERIMENT == EXP_HAPTIC_KNOB)

static volatile uint32_t sample_tick;
static As5600Status status = AS5600_BUS_ERROR;
static uint16_t raw;
static uint32_t us_clock_last_cycles;
static uint32_t us_clock_accum;
static uint32_t us_clock_remainder;
static uint32_t us_clock_cycles_per_us;
static bool us_clock_ready;

#if POWERED_EXPERIMENT
static volatile uint32_t lease_ms;
static volatile bool running;

void board_init_spin_key(void)
{
    __HAL_RCC_GPIOE_CLK_ENABLE();
    GPIO_InitTypeDef key = {.Pin = GPIO_PIN_4, .Mode = GPIO_MODE_INPUT,
                            .Pull = GPIO_PULLUP};
    HAL_GPIO_Init(GPIOE, &key);
#if LEVEL_KEYS
    key.Pin = GPIO_PIN_3;
#ifdef FOC_KEY2
    key.Pin |= GPIO_PIN_2;
#endif
    HAL_GPIO_Init(GPIOE, &key);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    key.Pin = GPIO_PIN_0;
    key.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &key);
#endif
}

#if LEVEL_KEYS
unsigned board_level_keys(void)
{
    unsigned down = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_3) == GPIO_PIN_RESET;
    unsigned up = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET;
    unsigned keys = down | (up << 1);
#ifdef FOC_KEY2
    if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_2) == GPIO_PIN_RESET) keys |= 4u;
#endif
    return keys;
}
#endif

bool board_spin_key(void)
{
    return HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_4) == GPIO_PIN_RESET;
}

static void cut_output(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
    CLEAR_BIT(htim8.Instance->BDTR, TIM_BDTR_MOE);
    running = false;
}

static bool start_spin(void *context)
{
    (void)context;
    board_start_bench_pwm();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (board_spin_key()) {
        lease_ms = 5;
        running = true;
        HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
    } else {
        cut_output();
    }
    __set_PRIMASK(mask);
    return running;
}

bool board_refresh_spin(void)
{
    lease_ms = 5;
    return running;
}
#endif

void board_start_sampling(void)
{
    /* DWT gives the encoder estimator a monotonic microsecond time base while
       TIM6 remains the 1 kHz control scheduler. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    us_clock_cycles_per_us = SystemCoreClock / 1000000u;
    if (!us_clock_cycles_per_us) us_clock_cycles_per_us = 1u;
    us_clock_last_cycles = DWT->CYCCNT;
    us_clock_accum = 0;
    us_clock_remainder = 0;
    us_clock_ready = true;
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) Error_Handler();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer != &htim6) return;
    ++sample_tick;
#if POWERED_EXPERIMENT
    if (running && (!board_spin_key() || --lease_ms == 0)) cut_output();
#endif
}

uint32_t board_sample_tick_ms(void)
{
    return sample_tick;
}

static bool read_registers(void *bus, uint8_t address, uint8_t reg,
                           uint8_t *bytes, uint16_t length)
{
    if (HAL_I2C_Mem_Read(bus, address << 1, reg, I2C_MEMADD_SIZE_8BIT,
                         bytes, length, 2u) == HAL_OK) {
        return true;
    }
    /* 通信失败或 BUSY 锁死时自动解锁并重建 I2C1，仍返回 false 保持故障保护 */
    if (bus == &hi2c1) {
        HAL_I2C_DeInit(&hi2c1);
        I2C1_Bus_Recover();
        MX_I2C1_Init();
    }
    return false;
}

#if defined(FOC_LOW_LATENCY) || MOTOR_EXPERIMENT == EXP_HAPTIC_KNOB
static bool write_registers(void *bus, uint8_t address, uint8_t reg,
                            const uint8_t *bytes, uint16_t length)
{
    return HAL_I2C_Mem_Write(bus, address << 1, reg, I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)bytes, length, 2u) == HAL_OK;
}

bool board_fast_encoder(void)
{
    return as5600_set_slow_filter(read_registers, write_registers, &hi2c1,
                                  AS5600_SF_550_US);
}
#endif

static uint32_t board_time_us(void)
{
    if (!us_clock_ready) return HAL_GetTick() * 1000u;
    uint32_t cycles = DWT->CYCCNT;
    uint32_t delta = cycles - us_clock_last_cycles;
    us_clock_last_cycles = cycles;
    uint32_t total = us_clock_remainder + delta;
    us_clock_accum += total / us_clock_cycles_per_us;
    us_clock_remainder = total % us_clock_cycles_per_us;
    return us_clock_accum;
}

static bool sample_angle(void *context, float *rad, uint32_t *sample_us,
                         bool allow_weak)
{
    status = as5600_read(read_registers, context, &raw);
    if (status != AS5600_OK && !(allow_weak && status == AS5600_WEAK)) return false;
    *rad = raw * (6.283185307f / 4096.0f);
    *sample_us = board_time_us();
    return true;
}

static bool read_angle(void *context, float *rad, uint32_t *sample_us)
{
    return sample_angle(context, rad, sample_us, false);
}

bool board_read_hand_angle(float *rad, uint32_t *sample_us)
{
    return sample_angle(&hi2c1, rad, sample_us, true);
}

As5600Status board_encoder_status(void)
{
    return status;
}

EncoderDiagnostics board_encoder_diagnostics(void)
{
    EncoderDiagnostics result = {-1, -1, -1};
    if (status == AS5600_BUS_ERROR) return result;
    result.raw_count = raw;
    uint8_t agc;
    uint16_t magnitude;
    if (as5600_field(read_registers, &hi2c1, &agc, &magnitude)) {
        result.agc = agc;
        result.magnitude = magnitude;
    }
    return result;
}

bool board_send(const uint8_t *data, uint16_t size)
{
    /* USART1 TX is owned exclusively by foreground telemetry. */
    static uint8_t tx[64];
    if (huart1.gState != HAL_UART_STATE_READY || size > sizeof tx) return false;
    memcpy(tx, data, size);
    return HAL_UART_Transmit_DMA(&huart1, tx, size) == HAL_OK;
}

static void disable_bridge(void *context)
{
    (void)context;
#if POWERED_EXPERIMENT
    cut_output();
#else
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
#endif
}

static bool write_duty(void *context, MotorDutyABC duty)
{
    (void)context;
    if (!(duty.a >= 0 && duty.a <= 1 && duty.b >= 0 && duty.b <= 1 &&
          duty.c >= 0 && duty.c <= 1)) return false;
    TIM_TypeDef *tim = htim8.Instance;
    float period = tim->ARR;
    uint32_t a = (uint32_t)(period * duty.a + 0.5f);
    uint32_t b = (uint32_t)(period * duty.b + 0.5f);
    uint32_t c = (uint32_t)(period * duty.c + 0.5f);
    /* Suppress preload transfer until the whole triplet is ready. */
    SET_BIT(tim->CR1, TIM_CR1_UDIS);
    tim->CCR1 = a;
    tim->CCR2 = b;
    tim->CCR3 = c;
    CLEAR_BIT(tim->CR1, TIM_CR1_UDIS);
    return true;
}

void board_start_bench_pwm(void)
{
    TIM_TypeDef *tim = htim8.Instance;
    disable_bridge(NULL);
    SET_BIT(tim->CCMR1, TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
    SET_BIT(tim->CCMR2, TIM_CCMR2_OC3PE);
    write_duty(NULL, (MotorDutyABC){0.5f, 0.5f, 0.5f});
    tim->EGR = TIM_EGR_UG;
    SET_BIT(tim->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
    SET_BIT(tim->BDTR, TIM_BDTR_MOE);
    SET_BIT(tim->CR1, TIM_CR1_CEN);
}

void board_pwm_snapshot(float duty_percent[3])
{
    TIM_TypeDef *tim = htim8.Instance;
    float scale = 100.0f / tim->ARR;
    duty_percent[0] = tim->CCR1 * scale;
    duty_percent[1] = tim->CCR2 * scale;
    duty_percent[2] = tim->CCR3 * scale;
}

const MotorIO explorer_mini_io = {
    .context = &hi2c1,
    .disable = disable_bridge,
#if POWERED_EXPERIMENT
    .enable = start_spin,
#endif
    .write_duty = write_duty,
    .read_angle = read_angle,
};
