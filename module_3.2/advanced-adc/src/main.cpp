#include "stm32f4xx_hal.h"
#include <cstdio>
#include <cstring>

static ADC_HandleTypeDef hadc1 = {};
static UART_HandleTypeDef huart2 = {};
static TIM_HandleTypeDef htim2 = {};

static constexpr uint16_t LIGHT_ON_THRESHOLD  = 2400;
static constexpr uint16_t LIGHT_OFF_THRESHOLD = 2600;

static_assert(
    LIGHT_ON_THRESHOLD < LIGHT_OFF_THRESHOLD,
    "Invalid hysteresis thresholds"
);

static bool lightEnabled = false;

static constexpr uint16_t LED_PIN = GPIO_PIN_0;
static GPIO_TypeDef* const LED_PORT = GPIOB;

static constexpr uint32_t SAMPLE_INTERVAL_MS = 100;

static constexpr uint16_t SMA_WINDOW_SIZE = 8;

static_assert(
    SMA_WINDOW_SIZE > 0,
    "SMA window must not be empty"
);

static uint16_t smaBuffer[SMA_WINDOW_SIZE] = {};
static uint32_t smaSum = 0;
static uint16_t smaIndex = 0;
static uint16_t smaCount = 0;

struct ADCMeasurement {
    uint16_t potentiometerRaw;
    uint16_t vrefintRaw;
    uint32_t sequence;
};

static volatile ADCMeasurement adcMailbox = {};

static volatile bool adcMeasurementReady = false;

static volatile uint16_t adcPendingRegularRaw = 0;
static volatile bool adcRegularPending = false;

static volatile uint32_t adcPublishedCount = 0;
static volatile uint32_t adcDroppedCount = 0;
static volatile uint32_t adcPairingErrorCount = 0;

// Diagnostic variables
static volatile uint16_t adcRegularRaw = 0;
static volatile uint16_t adcInjectedRaw = 0;

static volatile uint32_t adcRegularCount = 0;
static volatile uint32_t adcInjectedCount = 0;
static volatile uint32_t adcErrorCount = 0;
static volatile uint32_t adcLastError = 0;

extern "C" void SysTick_Handler(void) {
    HAL_IncTick();
}

static void Error_Handler() {
    __disable_irq();

    while (true) {

    }
}

extern "C" void ADC_IRQHandler(void) {
    HAL_ADC_IRQHandler(&hadc1);
}

extern "C" void HAL_ADC_ConvCpltCallback(
    ADC_HandleTypeDef* hadc
) {
    if (hadc->Instance != ADC1) {
        return;
    }

    const uint16_t raw = static_cast<uint16_t>(
        HAL_ADC_GetValue(hadc)
    );

    adcRegularRaw = raw;
    ++adcRegularCount;

    if (adcRegularPending) {
        ++adcPairingErrorCount;
    }

    adcPendingRegularRaw = raw;
    adcRegularPending = true;
}

extern "C" void HAL_ADCEx_InjectedConvCpltCallback(
    ADC_HandleTypeDef* hadc
) {
    if (hadc->Instance != ADC1) {
        return;
    }

    const uint16_t raw = static_cast<uint16_t>(
        HAL_ADCEx_InjectedGetValue(
            hadc,
            ADC_INJECTED_RANK_1
        )
    );

    adcInjectedRaw = raw;
    ++adcInjectedCount;

    if (!adcRegularPending) {
        ++adcPairingErrorCount;
        return;
    }

    adcRegularPending = false;

    if (adcMeasurementReady) {
        ++adcDroppedCount;
    }

    adcMailbox.potentiometerRaw =
        adcPendingRegularRaw;

    adcMailbox.vrefintRaw = raw;

    adcMailbox.sequence = ++adcPublishedCount;

    adcMeasurementReady = true;
}

extern "C" void HAL_ADC_ErrorCallback(
    ADC_HandleTypeDef* hadc
) {
    if (hadc->Instance != ADC1) {
        return;
    }

    adcLastError = HAL_ADC_GetError(hadc);
    ++adcErrorCount;

    adcRegularPending = false;
    adcMeasurementReady = false;
}

static bool ADC_TryReadMeasurement(
    ADCMeasurement& measurement
) {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (!adcMeasurementReady) {
        __set_PRIMASK(primask);
        return false;
    }

    measurement.potentiometerRaw =
        adcMailbox.potentiometerRaw;

    measurement.vrefintRaw =
        adcMailbox.vrefintRaw;

    measurement.sequence =
        adcMailbox.sequence;

    adcMeasurementReady = false;

    __set_PRIMASK(primask);

    return true;
}

static void GPIO_Init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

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

    // PB0 — External LED (Active High)
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    gpio.Pin = LED_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = 0;

    HAL_GPIO_Init(LED_PORT, &gpio);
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

static void UART_Log(const char* message) {
    HAL_UART_Transmit(
        &huart2,
        reinterpret_cast<const uint8_t*>(message),
        static_cast<uint16_t>(std::strlen(message)),
        100
    );
}

static void TIM2_Init() {
    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance = TIM2;

    htim2.Init.Prescaler = 15999;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 99;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }

    TIM_MasterConfigTypeDef master = {};

    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim2,
            &master
        ) != HAL_OK) {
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
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;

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

    // Injected Group — VREFINT
    ADC_InjectionConfTypeDef injected = {};

    injected.InjectedChannel = ADC_CHANNEL_VREFINT;
    injected.InjectedRank = ADC_INJECTED_RANK_1;
    injected.InjectedSamplingTime = ADC_SAMPLETIME_480CYCLES;

    injected.InjectedOffset = 0;
    injected.InjectedNbrOfConversion = 1;

    injected.InjectedDiscontinuousConvMode = DISABLE;
    injected.AutoInjectedConv = ENABLE;

    injected.ExternalTrigInjecConvEdge =
        ADC_EXTERNALTRIGINJECCONVEDGE_NONE;

    injected.ExternalTrigInjecConv =
        ADC_INJECTED_SOFTWARE_START;

    if (HAL_ADCEx_InjectedConfigChannel(
            &hadc1,
            &injected
        ) != HAL_OK) {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(ADC_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(ADC_IRQn);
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

static bool ADC_ReadInjected(uint16_t& value) {
    if (HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK) {
        return false;
    }

    if (HAL_ADCEx_InjectedPollForConversion(
            &hadc1,
            10
        ) != HAL_OK) {

        HAL_ADCEx_InjectedStop(&hadc1);
        return false;
    }

    value = static_cast<uint16_t>(
        HAL_ADCEx_InjectedGetValue(
            &hadc1,
            ADC_INJECTED_RANK_1
        )
    );

    return HAL_ADCEx_InjectedStop(&hadc1) == HAL_OK;
}

static void LED_Set(bool enabled) {
    HAL_GPIO_WritePin(
        LED_PORT,
        LED_PIN,
        enabled ? GPIO_PIN_SET : GPIO_PIN_RESET
    );
}

static uint16_t SMA_Update(uint16_t value) {
    smaSum -= smaBuffer[smaIndex];
    smaBuffer[smaIndex] = value;
    smaSum += value;
    smaIndex = (smaIndex + 1) % SMA_WINDOW_SIZE;

    if (smaCount < SMA_WINDOW_SIZE) {
        ++smaCount;
    }

    return static_cast<uint16_t>(smaSum / smaCount);
}

static bool Hysteresis_Update(uint16_t value) {
    if (lightEnabled) {
        if (value >= LIGHT_OFF_THRESHOLD) {
            lightEnabled = false;
        }
    } else {
        if (value <= LIGHT_ON_THRESHOLD) {
            lightEnabled = true;
        }
    }

    return lightEnabled;
}

static void Light_Process(uint16_t adcValue) {
    const uint16_t filteredValue = SMA_Update(adcValue);

    const bool enabled = Hysteresis_Update(filteredValue);

    LED_Set(enabled);

    char buffer[128];

    std::snprintf(
        buffer,
        sizeof(buffer),
        "Raw=%4u | SMA=%4u | ON=%4u | OFF=%4u | LED=%s\r\n",
        static_cast<unsigned>(adcValue),
        static_cast<unsigned>(filteredValue),
        static_cast<unsigned>(LIGHT_ON_THRESHOLD),
        static_cast<unsigned>(LIGHT_OFF_THRESHOLD),
        enabled ? "ON" : "OFF"
    );

    UART_Log(buffer);
}

static void ADC_Process(
    uint16_t potentiometerRaw,
    uint16_t vrefintRaw
) {
    char buffer[80];

    std::snprintf(
        buffer,
        sizeof(buffer),
        "Regular=%4u | Injected=%4u\r\n",
        static_cast<unsigned>(potentiometerRaw),
        static_cast<unsigned>(vrefintRaw)
    );

    UART_Log(buffer);
}

int main() {
    HAL_Init();

    GPIO_Init();
    UART2_Init();
    ADC1_Init();
    TIM2_Init();

    UART_Log("\r\nAdvanced ADC Application\r\n");
    UART_Log("D05.1 - Measurement Mailbox\r\n");

    // Arm injected conversion interrupt.
    if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    // Arm regular conversion and overrun interrupts.
    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    // Start periodic hardware trigger generation.
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK) {
        Error_Handler();
    }

    uint32_t previousTick = HAL_GetTick();

    while (true) {
        ADCMeasurement measurement = {};

        if (!ADC_TryReadMeasurement(measurement)) {
            continue;
        }

        char buffer[160];

        std::snprintf(
            buffer,
            sizeof(buffer),
            "Seq=%lu | Regular=%4u | Injected=%4u"
            " | Dropped=%lu | PairErrors=%lu"
            " | ADC Errors=%lu\r\n",
            static_cast<unsigned long>(
                measurement.sequence
            ),
            static_cast<unsigned>(
                measurement.potentiometerRaw
            ),
            static_cast<unsigned>(
                measurement.vrefintRaw
            ),
            static_cast<unsigned long>(
                adcDroppedCount
            ),
            static_cast<unsigned long>(
                adcPairingErrorCount
            ),
            static_cast<unsigned long>(
                adcErrorCount
            )
        );

        UART_Log(buffer);
    }
}
