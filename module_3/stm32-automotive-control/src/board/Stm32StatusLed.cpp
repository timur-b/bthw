#include "Stm32StatusLed.h"
#include "stm32f4xx_hal.h"

namespace Stm32StatusLed {

void init() {
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // Set the initial output level before
    // switching the pin to output mode.
    HAL_GPIO_WritePin(
        GPIOC,
        GPIO_PIN_13,
        GPIO_PIN_SET
    );

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOC, &gpio);
}

void toggle() {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
}

}
