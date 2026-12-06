#include "stm32f4xx_hal.h"
#include <cstdio>
#include <cerrno>

static constexpr uint32_t BUTTON_DEBOUNCE_MS = 20U;


static UART_HandleTypeDef huart1;
static UART_HandleTypeDef huart2;

static uint8_t rxByteUart1 = 0;

static volatile uint32_t uart1ErrorFlags = 0;
static volatile uint32_t uart1ErrorCount = 0;

static volatile bool uart1RxRestartPending = false;

static volatile uint32_t buttonEdgeCount = 0;
static volatile uint32_t buttonLastEdgeTick = 0;
static volatile bool buttonPending = false;

static GPIO_PinState buttonStableState = GPIO_PIN_SET;

extern "C" void EXTI0_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_0) {
        buttonEdgeCount++;

        buttonLastEdgeTick = HAL_GetTick();
        buttonPending = true;
    }
}

static void Button_Process() {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (!buttonPending ||
        (HAL_GetTick() - buttonLastEdgeTick)
            < BUTTON_DEBOUNCE_MS) {
        __set_PRIMASK(primask);
        return;
    }

    const GPIO_PinState state =
        HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);

    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_0) != RESET) {
        __set_PRIMASK(primask);
        return;
    }

    buttonPending = false;

    __set_PRIMASK(primask);

    if (state == buttonStableState)
        return;

    buttonStableState = state;

    if (state == GPIO_PIN_RESET) {
        printf("BTN: PRESSED\r\n");

        uint8_t command = 't';

        if (HAL_UART_Transmit(&huart1, &command, 1, 10U) == HAL_OK) {
            printf("UART1 TX: LED_TOGGLE\r\n");
        }
        else {
            printf("UART1 TX: ERROR\r\n");
        }
    }
    else {
        printf("BTN: RELEASED\r\n");
    }
}

extern "C" void USART1_IRQHandler(void) {
    HAL_UART_IRQHandler(&huart1);
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance != USART1) {
        return;
    }

    if (HAL_UART_GetError(huart) != HAL_UART_ERROR_NONE) {
        uart1RxRestartPending = true;
        return;
    }

    if (rxByteUart1 == 't') {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }

    if (HAL_UART_Receive_IT(huart, &rxByteUart1, 1) != HAL_OK) {
        uart1RxRestartPending = true;
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance != USART1) {
        return;
    }

    const uint32_t error = HAL_UART_GetError(huart);

    uart1ErrorFlags |= error;
    uart1ErrorCount++;

    uart1RxRestartPending = true;
}

static void Error_Handler() {
    __disable_irq();

    while (true) {

    }
}

static void GPIO_Init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();

    // UART

    GPIO_InitTypeDef uart1{};
    uart1.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    uart1.Mode = GPIO_MODE_AF_PP;
    uart1.Pull = GPIO_PULLUP;
    uart1.Speed = GPIO_SPEED_FREQ_LOW;
    uart1.Alternate = GPIO_AF7_USART1;

    HAL_GPIO_Init(GPIOA, &uart1);

    GPIO_InitTypeDef uart2{};
    uart2.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    uart2.Mode = GPIO_MODE_AF_PP;
    uart2.Pull = GPIO_PULLUP;
    uart2.Speed = GPIO_SPEED_FREQ_LOW;
    uart2.Alternate = GPIO_AF7_USART2;

    HAL_GPIO_Init(GPIOA, &uart2);

    // Button

    GPIO_InitTypeDef btn{};
    btn.Pin = GPIO_PIN_0;
    btn.Mode = GPIO_MODE_IT_RISING_FALLING;
    btn.Pull = GPIO_PULLUP;

    HAL_GPIO_Init(GPIOA, &btn);

    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);

    HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);

    // LED

    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

    GPIO_InitTypeDef led{};
    led.Pin = GPIO_PIN_13;
    led.Mode = GPIO_MODE_OUTPUT_PP;
    led.Pull = GPIO_NOPULL;
    led.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOC, &led);
}

static void UART1_Init() {
    __HAL_RCC_USART1_CLK_ENABLE();

    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    if (HAL_UART_Receive_IT(&huart1, &rxByteUart1, 1) != HAL_OK) {
        Error_Handler();
    }
}

static void UART2_Init() {
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

static void UART1_Process()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t errors = uart1ErrorFlags;
    const uint32_t errorCount = uart1ErrorCount;
    const bool restart = uart1RxRestartPending;

    uart1ErrorFlags = 0;
    uart1RxRestartPending = false;

    __set_PRIMASK(primask);

    if (restart) {
        if (huart1.RxState == HAL_UART_STATE_READY) {
            if (HAL_UART_Receive_IT(
                    &huart1, &rxByteUart1, 1) == HAL_OK) {
                printf("UART1: RX restarted\r\n");
            }
            else {
                uart1RxRestartPending = true;
            }
        }
    }

    if (errors != HAL_UART_ERROR_NONE) {
        printf("UART1: error=0x%08lX, count=%lu\r\n",
               static_cast<unsigned long>(errors),
               static_cast<unsigned long>(errorCount));

        if (errors & HAL_UART_ERROR_PE) {
            printf("UART1: Parity Error\r\n");
        }

        if (errors & HAL_UART_ERROR_FE) {
            printf("UART1: Framing Error\r\n");
        }

        if (errors & HAL_UART_ERROR_NE) {
            printf("UART1: Noise Error\r\n");
        }

        if (errors & HAL_UART_ERROR_ORE) {
            printf("UART1: Overrun Error\r\n");
        }
    }
}

int main() {
    HAL_Init();
    GPIO_Init();
    UART1_Init();
    UART2_Init();

    printf("Type 't to send toggle command\n");

    while (true) {
        Button_Process();
        UART1_Process();
        // __WFI();
    }
}

extern "C" int _write(int fd, char* ptr, int len)
{
    if (fd != 1 && fd != 2) {
        errno = EBADF;
        return -1;
    }

    if (ptr == nullptr || len < 0) {
        errno = EINVAL;
        return -1;
    }

    if (len == 0) {
        return 0;
    }

    if (HAL_UART_Transmit(
            &huart2,
            reinterpret_cast<uint8_t*>(ptr),
            static_cast<uint16_t>(len),
            HAL_MAX_DELAY) != HAL_OK) {
        errno = EIO;
        return -1;
    }

    return len;
}
