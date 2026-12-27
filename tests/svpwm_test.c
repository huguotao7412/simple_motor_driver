/* Link with App/app.c, Control/svpwm.c, board.c and justfloat.c.
   TIM8 is a RAM register model. This checks the control path, not silicon. */
#include "App/app.h"
#include "Control/svpwm.h"
#include "Targets/explorer_mini/board.h"
#include "tim.h"
#include "usart.h"
#include "i2c.h"
#include <math.h>
#include <string.h>

#define CHECK(test) do { if (!(test)) return __LINE__; } while (0)
static TIM_TypeDef timer;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;
UART_HandleTypeDef huart1;
I2C_HandleTypeDef hi2c1;
static unsigned frames;
static int fault;
static float channels[6];

void Error_Handler(void) { fault = 1; }
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t address,
    uint16_t reg, uint16_t width, uint8_t *data, uint16_t length, uint32_t timeout)
{
    fault = 1;
    return HAL_ERROR;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (state != GPIO_PIN_RESET) fault = 1;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart,
                                       const uint8_t *data, uint16_t length)
{
    if (length != 28 || memcmp(data + 24, "\0\0\200\177", 4)) return HAL_ERROR;
    memcpy(channels, data, sizeof channels);
    ++frames;
    return HAL_OK;
}

int main(void)
{
    MotorDutyABC duty;
    CHECK(!svpwm_compute((MotorVoltageDQ){0,1},0,0,&duty));
    CHECK(!svpwm_compute((MotorVoltageDQ){NAN,1},0,12,&duty));
    CHECK(duty.a == 0.5f && duty.b == 0.5f && duty.c == 0.5f);
    CHECK(svpwm_compute((MotorVoltageDQ){0,100},0,12,&duty));
    CHECK(duty.b > 0.99999f && duty.c < 0.00001f);
    CHECK(svpwm_compute((MotorVoltageDQ){3,0},0,12,&duty));
    CHECK(duty.a == 0.6875f && duty.b == 0.3125f && duty.c == duty.b);

    htim8.Instance = &timer;
    timer.ARR = 3360;
    huart1.gState = HAL_UART_STATE_READY;
    board_start_bench_pwm();
    CHECK(timer.CCR1 == 1680 && timer.CCR2 == 1680 && timer.CCR3 == 1680);
    CHECK((timer.CCER & 0x111) == 0x111 && (timer.BDTR & TIM_BDTR_MOE));
    CHECK(timer.CR1 & TIM_CR1_CEN);
    for (unsigned i = 1; i <= 2000; i++) {
        HAL_TIM_PeriodElapsedCallback(&htim6);
        motor_app_poll();
        CHECK(!fault && !(timer.CR1 & TIM_CR1_UDIS));
        CHECK(timer.CCR1 <= 3360 && timer.CCR2 <= 3360 && timer.CCR3 <= 3360);
        CHECK(frames == i / 10);
        if (i % 10 == 0) {
            CHECK(channels[5] == 0 && channels[4] == channels[0] - channels[1]);
            CHECK(fabsf(channels[3] - (i%1000)*0.36f) < 0.001f);
        }
        /* Independent line-voltage identities, tolerance one timer count. */
        float theta = (i % 1000) * 0.006283185307f;
        float ab = ((float)timer.CCR1 - timer.CCR2) / 3360;
        float bc = ((float)timer.CCR2 - timer.CCR3) / 3360;
        CHECK(fabsf(ab + 0.692820323f * sinf(theta + 0.523598776f)) < 0.0003f);
        CHECK(fabsf(bc - 0.692820323f * cosf(theta)) < 0.0003f);
        if (i % 1000 == 0)
            CHECK(timer.CCR1 == 1680 && timer.CCR2 == 2844 && timer.CCR3 == 516);
    }
    return 0;
}
