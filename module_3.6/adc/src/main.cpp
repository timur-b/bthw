#include "stm32f4xx_hal.h"
#include <cstdio>

static ADC_HandleTypeDef hadc1 = {};
static UART_HandleTypeDef huart2 = {};

constexpr uint16_t DARK_THRESHOLD  = 2200;
constexpr uint16_t LIGHT_THRESHOLD = 2800;

extern "C" void SysTick_Handler(void) {
    HAL_IncTick();
}

static void Error_Handler() {
    __disable_irq();

    while (true) {

    }
}

static void GPIO_Init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {};

    // PA7 — ADC1_IN7
    gpio.Pin = GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;

    HAL_GPIO_Init(GPIOA, &gpio);

    // PA2 / PA3 — USART2
    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;

    HAL_GPIO_Init(GPIOA, &gpio);    
}

static void UART2_Init() {
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

static void ADC1_Init() {
    __HAL_RCC_ADC1_CLK_ENABLE();

    hadc1.Instance = ADC1;

    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    ADC_ChannelConfTypeDef channel = {};

    channel.Channel = ADC_CHANNEL_7;
    channel.Rank = 1;
    channel.SamplingTime = ADC_SAMPLETIME_144CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) {
        Error_Handler();
    }
}

static bool ADC_Read(uint16_t& value) {
    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return false;
    }

    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return false;
    }

    value = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc1));

    return HAL_ADC_Stop(&hadc1) == HAL_OK;
}

int main() {
    HAL_Init();

    GPIO_Init();
    UART2_Init();
    ADC1_Init();

    char buffer[80];

    while (true) {
        uint16_t rawValue = 0;

        if (ADC_Read(rawValue)) {
            const uint32_t voltageMv =
                (static_cast<uint32_t>(rawValue)
                 * 3300U) / 4095U;

            const int length = snprintf(
                buffer,
                sizeof(buffer),
                "[ADC] Raw: %4u | Voltage: %lu mV\r\n",
                static_cast<unsigned>(rawValue),
                static_cast<unsigned long>(voltageMv)
            );

            if (length > 0 &&
                length < static_cast<int>(sizeof(buffer))) {

                HAL_UART_Transmit(
                    &huart2,
                    reinterpret_cast<uint8_t*>(buffer),
                    static_cast<uint16_t>(length),
                    100
                );
            }
        } else {
            const char message[] =
                "[ERROR] ADC conversion failed\r\n";

            HAL_UART_Transmit(
                &huart2,
                reinterpret_cast<const uint8_t*>(message),
                sizeof(message) - 1,
                100
            );
        }

        HAL_Delay(500);
    }
}
