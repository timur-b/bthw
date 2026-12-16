#include "Stm32MotorPwm.h"
#include "../board/Stm32ErrorHandler.h"
#include "stm32f4xx_hal.h"

namespace Stm32MotorPwm {
namespace {
TIM_HandleTypeDef htim4{};
constexpr uint32_t MOTOR_PWM_PSC = 99U;
constexpr uint32_t MOTOR_PWM_ARR = 999U;
constexpr uint32_t MOTOR_PWM_PERIOD_TICKS = MOTOR_PWM_ARR + 1U;
static_assert(MOTOR_PWM_PERIOD_TICKS <= 0xFFFFU);
static_assert(MIN_COMPARE <= MAX_OPERATING_COMPARE &&
              MAX_OPERATING_COMPARE <= MOTOR_PWM_PERIOD_TICKS);
}

void init() {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM4;

    HAL_GPIO_Init(GPIOB, &gpio);

    htim4.Instance = TIM4;
    htim4.Init.Prescaler = MOTOR_PWM_PSC;
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = MOTOR_PWM_ARR;
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

    htim4.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    TIM_OC_InitTypeDef oc{};

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = MIN_COMPARE;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim4,
            &oc,
            TIM_CHANNEL_1) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    TIM4->EGR = TIM_EGR_UG;
}

void start() {
    if (HAL_TIM_PWM_Start(
            &htim4,
            TIM_CHANNEL_1) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }
}

void setCompare(uint32_t compare) {
    if (compare > MAX_OPERATING_COMPARE) {
        compare = MAX_OPERATING_COMPARE;
    }

    __HAL_TIM_SET_COMPARE(
        &htim4,
        TIM_CHANNEL_1,
        compare
    );
}

}
