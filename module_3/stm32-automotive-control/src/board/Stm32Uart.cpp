#include "Stm32Uart.h"
#include "stm32f4xx_hal.h"
#include "Stm32ErrorHandler.h"
#include <cstring>

namespace Stm32Uart {

namespace {
UART_HandleTypeDef huart2{};
}

void init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;

    HAL_GPIO_Init(GPIOA, &gpio);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }
}

void write(const char* text) {
    const auto length =
        static_cast<uint16_t>(std::strlen(text));

    if (HAL_UART_Transmit(
            &huart2,
            reinterpret_cast<const uint8_t*>(text),
            length,
            100) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }
}

}
