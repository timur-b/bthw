#include "stm32f4xx_hal.h"
#include <cstdio>
#include <cstring>

static UART_HandleTypeDef huart2{};

static void SystemClock_Config();
static void UART2_Init();
static void UART_Write(const char* text);
static void StatusLED_Init();

static void SystemClock_Config();
static void Error_Handler();

extern "C" void SysTick_Handler() {
    HAL_IncTick();
}

int main() {
    if (HAL_Init() != HAL_OK) {
        Error_Handler();
    }

    SystemClock_Config();
    UART2_Init();
    StatusLED_Init();

    UART_Write("\r\n");
    UART_Write("================================\r\n");
    UART_Write("STM32 Automotive Control\r\n");
    UART_Write("AC-S01.4 - UART Bring-up\r\n");
    UART_Write("================================\r\n");

    char buffer[128];

    std::snprintf(
        buffer,
        sizeof(buffer),
        "SYSCLK = %lu Hz\r\n"
        "HCLK   = %lu Hz\r\n"
        "PCLK1  = %lu Hz\r\n"
        "PCLK2  = %lu Hz\r\n",
        static_cast<unsigned long>(
            HAL_RCC_GetSysClockFreq()),
        static_cast<unsigned long>(
            HAL_RCC_GetHCLKFreq()),
        static_cast<unsigned long>(
            HAL_RCC_GetPCLK1Freq()),
        static_cast<unsigned long>(
            HAL_RCC_GetPCLK2Freq())
    );

    UART_Write(buffer);

    uint32_t lastLogTick = HAL_GetTick();
    uint32_t lastLedTick = lastLogTick;

    while (true) {
        const uint32_t now = HAL_GetTick();

        // Heartbeat task
        if ((now - lastLedTick) >= 500U) {
            lastLedTick = now;

            HAL_GPIO_TogglePin(
                GPIOC,
                GPIO_PIN_13
            );
        }

        // Diagnostic logging task
        if ((now - lastLogTick) >= 1000U) {
            lastLogTick = now;

            std::snprintf(
                buffer,
                sizeof(buffer),
                "[INFO] Uptime = %lu ms\r\n",
                static_cast<unsigned long>(now)
            );

            UART_Write(buffer);
        }
    }
}

static void SystemClock_Config() {
    __HAL_RCC_PWR_CLK_ENABLE();

    __HAL_PWR_VOLTAGESCALING_CONFIG(
        PWR_REGULATOR_VOLTAGE_SCALE1
    );

    RCC_OscInitTypeDef osc{};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 100;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 5;

    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitTypeDef clk{};

    clk.ClockType =
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_HCLK   |
        RCC_CLOCKTYPE_PCLK1  |
        RCC_CLOCKTYPE_PCLK2;

    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &clk, FLASH_LATENCY_3) != HAL_OK) {
        Error_Handler();
    }
}

static void UART2_Init() {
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
        Error_Handler();
    }
}

static void UART_Write(const char* text) {
    const auto length =
        static_cast<uint16_t>(std::strlen(text));

    if (HAL_UART_Transmit(
            &huart2,
            reinterpret_cast<const uint8_t*>(text),
            length,
            100) != HAL_OK) {
        Error_Handler();
    }
}

static void StatusLED_Init() {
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

static void Error_Handler() {
    __disable_irq();

    while (true) {
        __NOP();
    }
}
