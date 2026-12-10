#include "stm32f4xx_hal.h"

#define TIMER_CLOCK_HZ       16000000U
#define TIMER_TICK_HZ           10000U

#define TIMER_PSC \
    (TIMER_CLOCK_HZ / TIMER_TICK_HZ - 1U)

#define FAN_PERIOD_SEC       4U // (60U * 60U)
#define FAN_ON_TIME_SEC      1U // (15U * 60U)
#define FAN_OFF_TIME_SEC     (FAN_PERIOD_SEC - FAN_ON_TIME_SEC)

#define FAN_PERIOD_ARR \
    (FAN_PERIOD_SEC * TIMER_TICK_HZ - 1U)

#define FAN_COMPARE_VALUE \
    (FAN_OFF_TIME_SEC * TIMER_TICK_HZ)

#define FAN_GPIO_PORT        GPIOA
#define FAN_GPIO_PIN         GPIO_PIN_1

TIM_HandleTypeDef htim2;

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

    // Timer base configuration

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = TIMER_PSC;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = FAN_PERIOD_ARR;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_OC_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }

    // Output Compare Channel 1 configuration

    TIM_OC_InitTypeDef oc = {};

    oc.OCMode = TIM_OCMODE_TIMING;
    oc.Pulse = FAN_COMPARE_VALUE;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_OC_ConfigChannel(&htim2, &oc, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    // Reset counter and clear pending flags

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1);

    // NVIC configuration

    HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

extern "C" void TIM2_IRQHandler(void) {
    HAL_TIM_IRQHandler(&htim2);
}

extern "C" void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim){
    if (htim->Instance == TIM2 &&
        htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {

        HAL_GPIO_WritePin(FAN_GPIO_PORT, FAN_GPIO_PIN, GPIO_PIN_SET);
    }
}

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2) {
        HAL_GPIO_WritePin(FAN_GPIO_PORT, FAN_GPIO_PIN, GPIO_PIN_RESET);
    }
}

int main() {
    HAL_Init();
    Fan_GPIO_Init();
    TIM2_Init();

    // Enable Update Interrupt
    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);

    // Enable Compare Interrupt and start counter
    if (HAL_TIM_OC_Start_IT(&htim2, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    while (true) {

    }
}
