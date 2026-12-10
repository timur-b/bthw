#include "stm32f4xx_hal.h"

#define TIMER_CLOCK_HZ       16000000U
#define TIMER_TICK_HZ           10000U

#define TIMER_PSC \
    (TIMER_CLOCK_HZ / TIMER_TICK_HZ - 1U)

#define FAN_PERIOD_SEC       4U // (60U * 60U)
#define FAN_ON_TIME_SEC      1U // (15U * 60U)
#define FAN_OFF_TIME_SEC     (FAN_PERIOD_SEC - FAN_ON_TIME_SEC)

#define FAN_ON_ARR \
    (FAN_ON_TIME_SEC * TIMER_TICK_HZ - 1U)

#define FAN_OFF_ARR \
    (FAN_OFF_TIME_SEC * TIMER_TICK_HZ - 1U)

#define FAN_GPIO_PORT        GPIOA
#define FAN_GPIO_PIN         GPIO_PIN_1

TIM_HandleTypeDef htim2;

typedef enum {
    FAN_OFF,
    FAN_ON
} FanState;

static FanState fanState = FAN_OFF;

void SysTick_Handler(void) {
    HAL_IncTick();
}

void Error_Handler(void) {
    __disable_irq();
    
    HAL_GPIO_WritePin(FAN_GPIO_PORT, FAN_GPIO_PIN, GPIO_PIN_RESET);

    while (1) {
    }
}

static void Fan_GPIO_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();

    HAL_GPIO_WritePin(FAN_GPIO_PORT, FAN_GPIO_PIN, GPIO_PIN_RESET);

    GPIO_InitTypeDef gpio = {};

    gpio.Pin = FAN_GPIO_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(FAN_GPIO_PORT, &gpio);
}

static void TIM2_Init(void) {
    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = TIMER_PSC;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = FAN_OFF_ARR;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

    HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

extern "C" void TIM2_IRQHandler(void) {
    HAL_TIM_IRQHandler(&htim2);
}

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance != TIM2) {
        return;
    }

    if (fanState == FAN_OFF) {
        HAL_GPIO_WritePin(
            FAN_GPIO_PORT,
            FAN_GPIO_PIN,
            GPIO_PIN_SET
        );

        __HAL_TIM_SET_AUTORELOAD(
            htim,
            FAN_ON_ARR
        );

        fanState = FAN_ON;
    } else {
        HAL_GPIO_WritePin(
            FAN_GPIO_PORT,
            FAN_GPIO_PIN,
            GPIO_PIN_RESET
        );

        __HAL_TIM_SET_AUTORELOAD(
            htim,
            FAN_OFF_ARR
        );

        fanState = FAN_OFF;
    }
}

int main() {
    HAL_Init();
    Fan_GPIO_Init();
    TIM2_Init();

    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK) {
        Error_Handler();
    }

    while (true) {

    }
}
