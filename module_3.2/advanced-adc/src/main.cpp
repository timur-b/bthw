#include "stm32f4xx_hal.h"
#include <cstdio>
#include <cstring>

static constexpr bool DIAGNOSTIC_OUTPUT = false;

static ADC_HandleTypeDef hadc1 = {};
static UART_HandleTypeDef huart2 = {};
static TIM_HandleTypeDef htim2 = {};

static constexpr uint32_t ADC_MAX_RAW = 4095U;
static constexpr uint32_t VDDA_NOMINAL_MV = 3300U;
static constexpr uint32_t VDDA_CAL_MV = 3300U;

static constexpr uint32_t VOLTAGE_SCALE = 10U;

static constexpr uintptr_t VREFINT_CAL_ADDRESS =
    0x1FFF7A2AU;
    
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

static volatile uint32_t uartErrorCount = 0;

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

static uint16_t VREFINT_ReadCalibration() {
    return *reinterpret_cast<const volatile uint16_t*>(
        VREFINT_CAL_ADDRESS
    );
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

static void UART_Log(const char* message) {
    const HAL_StatusTypeDef status =
        HAL_UART_Transmit(
            &huart2,
            reinterpret_cast<const uint8_t*>(message),
            static_cast<uint16_t>(
                std::strlen(message)
            ),
            100
        );

    if (status != HAL_OK) {
        ++uartErrorCount;
    }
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

static uint32_t DivideRounded(
    uint64_t numerator,
    uint64_t denominator
) {
    return static_cast<uint32_t>(
        (numerator + denominator / 2U) /
        denominator
    );
}

static uint32_t ADC_RawToManualMvX10(
    uint16_t raw
) {
    return DivideRounded(
        static_cast<uint64_t>(raw) *
            VDDA_NOMINAL_MV *
            VOLTAGE_SCALE,
        ADC_MAX_RAW
    );
}

static uint32_t VDDA_CalculateMv(
    uint16_t calibration,
    uint16_t vrefintRaw
) {
    return DivideRounded(
        static_cast<uint64_t>(VDDA_CAL_MV) *
            calibration,
        vrefintRaw
    );
}

static uint32_t ADC_RawToCompensatedMvX10(
    uint16_t raw,
    uint16_t calibration,
    uint16_t vrefintRaw
) {
    const uint64_t numerator =
        static_cast<uint64_t>(raw) *
        VDDA_CAL_MV *
        calibration *
        VOLTAGE_SCALE;

    const uint64_t denominator =
        static_cast<uint64_t>(ADC_MAX_RAW) *
        vrefintRaw;

    return DivideRounded(
        numerator,
        denominator
    );
}

static uint32_t ADC_CalculateErrorX100(
    uint16_t calibration,
    uint16_t vrefintRaw
) {
    const uint32_t difference =
        vrefintRaw >= calibration
            ? vrefintRaw - calibration
            : calibration - vrefintRaw;

    return DivideRounded(
        static_cast<uint64_t>(difference) * 10000U,
        calibration
    );
}

static void ADC_ProcessMeasurement(
    const ADCMeasurement& measurement,
    uint16_t calibration
) {
    if (measurement.vrefintRaw == 0U) {
        UART_Log("[ERROR] Invalid VREFINT RAW\r\n");
        return;
    }

    const uint32_t manualMvX10 =
        ADC_RawToManualMvX10(
            measurement.potentiometerRaw
        );

    const uint32_t compensatedMvX10 =
        ADC_RawToCompensatedMvX10(
            measurement.potentiometerRaw,
            calibration,
            measurement.vrefintRaw
        );

    const uint32_t errorX100 =
        ADC_CalculateErrorX100(
            calibration,
            measurement.vrefintRaw
        );

    char errorText[24];

    if (measurement.potentiometerRaw == 0U) {
        std::snprintf(
            errorText,
            sizeof(errorText),
            "N/A"
        );
    } else {
        std::snprintf(
            errorText,
            sizeof(errorText),
            "%lu.%02lu",
            static_cast<unsigned long>(
                errorX100 / 100U
            ),
            static_cast<unsigned long>(
                errorX100 % 100U
            )
        );
    }

    char buffer[256];

    if constexpr (DIAGNOSTIC_OUTPUT) {
        const uint32_t vddaMv =
            VDDA_CalculateMv(
                calibration,
                measurement.vrefintRaw
            );

        std::snprintf(
            buffer,
            sizeof(buffer),
            "Seq=%lu | RAW=%4u | VREF=%4u"
            " | VDDA=%lu mV"
            " | Manual=%lu.%lu mV"
            " | Cali=%lu.%lu mV"
            " | Error=%s"
            " | Dropped=%lu"
            " | PairErrors=%lu"
            " | ADC Errors=%lu"
            " | UART Errors=%lu\r\n",
            static_cast<unsigned long>(
                measurement.sequence
            ),
            static_cast<unsigned>(
                measurement.potentiometerRaw
            ),
            static_cast<unsigned>(
                measurement.vrefintRaw
            ),
            static_cast<unsigned long>(vddaMv),
            static_cast<unsigned long>(
                manualMvX10 / 10U
            ),
            static_cast<unsigned long>(
                manualMvX10 % 10U
            ),
            static_cast<unsigned long>(
                compensatedMvX10 / 10U
            ),
            static_cast<unsigned long>(
                compensatedMvX10 % 10U
            ),
            errorText,
            static_cast<unsigned long>(
                adcDroppedCount
            ),
            static_cast<unsigned long>(
                adcPairingErrorCount
            ),
            static_cast<unsigned long>(
                adcErrorCount
            ),
            static_cast<unsigned long>(
                uartErrorCount
            )
        );
    } else {
        std::snprintf(
            buffer,
            sizeof(buffer),
            "%4u    %10lu.%lu    %10lu.%lu    %8s\r\n",
            static_cast<unsigned>(
                measurement.potentiometerRaw
            ),
            static_cast<unsigned long>(
                manualMvX10 / 10U
            ),
            static_cast<unsigned long>(
                manualMvX10 % 10U
            ),
            static_cast<unsigned long>(
                compensatedMvX10 / 10U
            ),
            static_cast<unsigned long>(
                compensatedMvX10 % 10U
            ),
            errorText
        );
    }

    UART_Log(buffer);
}

int main() {
    HAL_Init();

    GPIO_Init();
    UART2_Init();

    const uint16_t vrefintCalibration =
        VREFINT_ReadCalibration();

    if (vrefintCalibration == 0U ||
        vrefintCalibration > ADC_MAX_RAW) {
        UART_Log("[ERROR] Invalid VREFINT_CAL\r\n");
        Error_Handler();
    }

    char startupBuffer[80];

    std::snprintf(
        startupBuffer,
        sizeof(startupBuffer),
        "VREFINT_CAL=%u (0x%04X)\r\n",
        static_cast<unsigned>(vrefintCalibration),
        static_cast<unsigned>(vrefintCalibration)
    );

    UART_Log(startupBuffer);

    UART_Log("Advanced ADC Application\r\n");
    UART_Log("D07.2 - Final Application\r\n");

    UART_Log("ADC resolution: 12 bit\r\n");
    UART_Log("Nominal VDDA: 3300 mV\r\n");
    UART_Log("Sampling frequency: 10 Hz (nominal)\r\n");
    UART_Log("Trigger: TIM2 TRGO\r\n");
    UART_Log("Regular: Potentiometer (PA7)\r\n");
    UART_Log("Injected: VREFINT (JAUTO)\r\n");
    UART_Log("Acquisition: Interrupt-driven\r\n");
    UART_Log("Attenuation: N/A\r\n\r\n");

    if constexpr (!DIAGNOSTIC_OUTPUT) {
        UART_Log(
            " RAW    U_manual(mV)    U_cali(mV)    Error(%)\r\n"
            "---------------------------------------------\r\n"
        );
    }

    ADC1_Init();
    TIM2_Init();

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

    while (true) {
        ADCMeasurement measurement = {};

        if (ADC_TryReadMeasurement(measurement)) {
            ADC_ProcessMeasurement(
                measurement,
                vrefintCalibration
            );
        }
    }
}
