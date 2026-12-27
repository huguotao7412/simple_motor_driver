/* Exercise the unpowered application with synthetic I2C and TIM6 events. */
#include <string.h>
#include "App/app.h"
#include "Targets/explorer_mini/board.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"

#define CHECK(test) do { if (!(test)) return __LINE__; } while (0)
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;
UART_HandleTypeDef huart1;
static uint8_t flags = 0x30;
static unsigned count;
static float channels[12];

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t address,
    uint16_t reg, uint16_t width, uint8_t *data, uint16_t length, uint32_t timeout)
{
    if (address != 0x6c || length != 3 || flags == 0xff) return HAL_ERROR;
    data[0] = reg == 0x0b ? flags : 128;
    data[1] = count >> 8;
    data[2] = count;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart,
                                       const uint8_t *data, uint16_t length)
{
    if (length != sizeof channels + 4) return HAL_ERROR;
    memcpy(channels, data, sizeof channels);
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {}

static void tick(unsigned raw)
{
    count = raw & 4095;
    HAL_TIM_PeriodElapsedCallback(&htim6);
    motor_app_poll();
}

int main(void)
{
    huart1.gState = HAL_UART_STATE_READY;
    float rad;
    uint32_t us;
    CHECK(!explorer_mini_io.read_angle(&hi2c1, &rad, &us));
    for (int i = 0; i < 10; ++i) tick(0);
    CHECK(channels[3] == 3 && channels[11] == 1 && channels[10] == -1);
    for (int i = 1; i <= 3000; ++i) tick(i * 4096 / 1000);
    CHECK(channels[1] > 1079.9f && channels[1] < 1080.1f);
    CHECK(channels[2] > 6.2f && channels[2] < 6.4f);
    CHECK(channels[9] > 2.999f && channels[9] < 3.001f);
    flags = 0x20;
    for (int i = 2999; i >= 0; --i) tick(i * 4096 / 1000);
    CHECK(channels[1] > -0.1f && channels[1] < 0.1f && channels[2] < -6.2f);
    CHECK(channels[11] == 1 && channels[4] == 0);
    for (int i = 0; i < 1010; ++i) tick(i % 2 ? 4095 : 0);
    CHECK(channels[10] > 0.087f && channels[10] < 0.089f);
    const uint8_t faults[] = {0x00, 0x28, 0xff};
    for (unsigned j = 0; j < sizeof faults; ++j) {
        flags = faults[j];
        for (int i = 0; i < 10; ++i) tick(1200);
        CHECK(channels[1] == 0 && channels[2] == 0 && channels[10] == -1);
        flags = 0x30;
        for (int i = 0; i < 10; ++i) tick(3000);
        CHECK(channels[11] == j + 2 && channels[1] == 0 && channels[3] == 3);
    }
    return 0;
}
