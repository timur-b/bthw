#include "Stm32HeadlightsGpio.h"
#include "stm32f4xx_hal.h"

namespace Stm32HeadlightsGpio {

namespace {
constexpr uint16_t HEADLIGHTS_PIN = GPIO_PIN_12;
}

void init() {
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Keep headlights OFF during initialization.
    HAL_GPIO_WritePin(
        GPIOB,
        HEADLIGHTS_PIN,
        GPIO_PIN_RESET
    );

    GPIO_InitTypeDef gpio{};

    gpio.Pin = HEADLIGHTS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &gpio);
}

void set(bool enabled) {
    HAL_GPIO_WritePin(
        GPIOB,
        HEADLIGHTS_PIN,
        enabled ? GPIO_PIN_SET : GPIO_PIN_RESET
    );
}

}
