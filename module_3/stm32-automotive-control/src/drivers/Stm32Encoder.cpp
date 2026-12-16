#include "Stm32Encoder.h"
#include "../board/Stm32ErrorHandler.h"
#include "stm32f4xx_hal.h"

namespace Stm32Encoder {
namespace {
TIM_HandleTypeDef htim2{};
uint32_t encoderPreviousCounter = 0;
int64_t encoderPositionCounts = 0;

int32_t calculateDelta(
    uint32_t current,
    uint32_t previous)
{
    const uint32_t difference = current - previous;

    if (difference <= 0x7FFFFFFFU) {
        return static_cast<int32_t>(difference);
    }

    return static_cast<int32_t>(
        static_cast<int64_t>(difference) -
        0x100000000LL
    );
}

}

void init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM2;

    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_3;

    HAL_GPIO_Init(GPIOB, &gpio);

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 0;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFFU;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_Encoder_InitTypeDef encoder{};

    encoder.EncoderMode = TIM_ENCODERMODE_TI12;

    encoder.IC1Polarity = TIM_ICPOLARITY_RISING;
    encoder.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    encoder.IC1Prescaler = TIM_ICPSC_DIV1;
    encoder.IC1Filter = 15U;

    encoder.IC2Polarity = TIM_ICPOLARITY_RISING;
    encoder.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    encoder.IC2Prescaler = TIM_ICPSC_DIV1;
    encoder.IC2Filter = 15U;

    if (HAL_TIM_Encoder_Init(&htim2, &encoder) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    __HAL_TIM_SET_COUNTER(&htim2, 1000U);
}

void start() {
    if (HAL_TIM_Encoder_Start(
        &htim2,
        TIM_CHANNEL_ALL) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }
}

void resetPosition() {
    encoderPreviousCounter =
        __HAL_TIM_GET_COUNTER(&htim2);

    encoderPositionCounts = 0;
}

int32_t update() {
    const uint32_t current =
        __HAL_TIM_GET_COUNTER(&htim2);

    const int32_t delta = calculateDelta(
        current,
        encoderPreviousCounter
    );

    encoderPreviousCounter = current;

    encoderPositionCounts += delta;

    return delta;
}

uint32_t counter() {
    return encoderPreviousCounter;
}

int64_t positionCounts() {
    return encoderPositionCounts;
}

}
