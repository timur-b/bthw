#include "Stm32Servo.h"
#include "../board/Stm32ErrorHandler.h"
#include "stm32f4xx_hal.h"

namespace Stm32Servo {

namespace {

TIM_HandleTypeDef htim3{};
constexpr uint32_t SERVO_PWM_PSC = 99U;
constexpr uint32_t SERVO_PWM_ARR = 19999U;
static_assert(MIN_PULSE_US < NEUTRAL_PULSE_US && NEUTRAL_PULSE_US < MAX_PULSE_US, "Invalid servo pulse range");

}

void init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM3;

    HAL_GPIO_Init(GPIOA, &gpio);

    htim3.Instance = TIM3;

    htim3.Init.Prescaler = SERVO_PWM_PSC;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = SERVO_PWM_ARR;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    TIM_OC_InitTypeDef oc{};

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = NEUTRAL_PULSE_US;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim3,
            &oc,
            TIM_CHANNEL_1) != HAL_OK) {

        Stm32ErrorHandler::handle();
    }

    // Transfer initial preload values before starting PWM.
    TIM3->EGR = TIM_EGR_UG;
}

void start() {
    if (HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_1) != HAL_OK) {

        Stm32ErrorHandler::handle();
    }
}

void setPulseWidthUs(uint16_t pulseUs) {
    if (pulseUs < MIN_PULSE_US) {
        pulseUs = MIN_PULSE_US;
    }

    if (pulseUs > MAX_PULSE_US) {
        pulseUs = MAX_PULSE_US;
    }

    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_1,
        pulseUs
    );
}

}
