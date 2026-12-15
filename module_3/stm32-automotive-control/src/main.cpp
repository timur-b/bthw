#include "stm32f4xx_hal.h"
#include <cstdio>
#include <cstring>

static UART_HandleTypeDef huart2{};

static void SystemClock_Config();
static void UART2_Init();
static void UART_Write(const char* text);
static void StatusLED_Init();
static void Error_Handler();

static constexpr uint16_t HEADLIGHTS_PIN = GPIO_PIN_12;

static void Headlights_Init();
static void Headlights_Set(bool enabled);

static ADC_HandleTypeDef hadc1{};

static void ADC1_Init();

static TIM_HandleTypeDef htim5{};
static TIM_HandleTypeDef htim2{};
static TIM_HandleTypeDef htim3{};
static TIM_HandleTypeDef htim4{};

static void TIM5_Init();
static void TIM2_Encoder_Init();
static void TIM3_PWM_Init();
static void TIM4_PWM_Init();

extern "C" void SysTick_Handler() {
    HAL_IncTick();
}

// Diagnostic variables
static volatile uint32_t adcRaw = 0;
static volatile uint32_t adcSampleCount = 0;
static volatile uint32_t adcOverrunCount = 0;
static volatile uint32_t adcErrorCount = 0;

static constexpr uint32_t ADC_BUFFER_SIZE = 32U;

static constexpr uint32_t ADC_BUFFER_MASK =
    ADC_BUFFER_SIZE - 1U;

static_assert(
    ADC_BUFFER_SIZE >= 2U &&
    (ADC_BUFFER_SIZE & ADC_BUFFER_MASK) == 0U,
    "ADC buffer size must be a power of two"
);

static volatile uint16_t adcBuffer[ADC_BUFFER_SIZE]{};

static volatile uint32_t adcBufferHead = 0;
static volatile uint32_t adcBufferTail = 0;

static volatile uint32_t adcBufferDropCount = 0;

static uint32_t adcProcessedCount = 0;
static uint16_t adcProcessedRaw = 0;

static volatile uint32_t potRaw = 0;
static volatile uint32_t potSampleCount = 0;
static volatile uint16_t potBuffer[ADC_BUFFER_SIZE]{};
static volatile uint32_t potBufferHead = 0;
static volatile uint32_t potBufferTail = 0;
static volatile uint32_t potBufferDropCount = 0;
static uint32_t potProcessedCount = 0;
static uint32_t potLastProcessedTick = 0;
static bool potFault = false;

static constexpr uint32_t MOTOR_PWM_PSC = 99U;
static constexpr uint32_t MOTOR_PWM_ARR = 999U;

static constexpr uint32_t MOTOR_PWM_PERIOD_TICKS =
    MOTOR_PWM_ARR + 1U;

static constexpr uint32_t MOTOR_PWM_MIN_CCR = 0U;

static constexpr uint32_t MOTOR_PWM_MAX_CCR =
    MOTOR_PWM_PERIOD_TICKS;

static_assert(
    MOTOR_PWM_MAX_CCR <= 0xFFFFU,
    "Motor PWM compare value exceeds TIM4 range"
);

// LDR Simple Moving Average filter

static constexpr uint32_t SMA_WINDOW_SIZE = 8U;

static constexpr uint32_t SMA_WINDOW_MASK =
    SMA_WINDOW_SIZE - 1U;

static_assert(
    SMA_WINDOW_SIZE >= 2U &&
    (SMA_WINDOW_SIZE & SMA_WINDOW_MASK) == 0U,
    "SMA window size must be a power of two"
);

static uint16_t smaWindow[SMA_WINDOW_SIZE]{};

static uint32_t smaIndex = 0;
static uint32_t smaCount = 0;
static uint32_t smaSum = 0;

static uint16_t ldrFilteredRaw = 0;

static uint16_t SMA_Update(uint16_t sample) {
    // Remove the oldest sample from the sum.
    smaSum -= smaWindow[smaIndex];

    // Store the new sample.
    smaWindow[smaIndex] = sample;

    // Add the new sample to the sum.
    smaSum += sample;

    // Advance the circular write index.
    smaIndex =
        (smaIndex + 1U) & SMA_WINDOW_MASK;

    // Handle initial window filling.
    if (smaCount < SMA_WINDOW_SIZE) {
        ++smaCount;
    }

    // Calculate the current average.
    return static_cast<uint16_t>(
        smaSum / smaCount
    );
}

// Automatic headlights controller

static constexpr uint16_t HEADLIGHTS_ON_THRESHOLD =
    2400U;

static constexpr uint16_t HEADLIGHTS_OFF_THRESHOLD =
    2600U;

static_assert(
    HEADLIGHTS_ON_THRESHOLD <
        HEADLIGHTS_OFF_THRESHOLD,
    "Invalid headlights hysteresis thresholds"
);

static bool headlightsEnabled = false;

static uint32_t headlightsOnCount = 0;
static uint32_t headlightsOffCount = 0;

static void Headlights_Update(uint16_t filteredRaw) {
    if (!headlightsEnabled) {

        if (filteredRaw <= HEADLIGHTS_ON_THRESHOLD) {
            headlightsEnabled = true;

            Headlights_Set(true);

            ++headlightsOnCount;
        }

    } else {

        if (filteredRaw >= HEADLIGHTS_OFF_THRESHOLD) {
            headlightsEnabled = false;

            Headlights_Set(false);

            ++headlightsOffCount;
        }
    }
}

static void ADC_BufferPush(uint16_t sample) {
    const uint32_t head = adcBufferHead;

    const uint32_t nextHead =
        (head + 1U) & ADC_BUFFER_MASK;

    if (nextHead == adcBufferTail) {
        ++adcBufferDropCount;
        return;
    }

    adcBuffer[head] = sample;

    adcBufferHead = nextHead;
}

static bool ADC_BufferPop(uint16_t& sample) {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();

    const uint32_t tail = adcBufferTail;

    if (tail == adcBufferHead) {
        __set_PRIMASK(primask);
        return false;
    }

    sample = adcBuffer[tail];

    adcBufferTail =
        (tail + 1U) & ADC_BUFFER_MASK;

    __set_PRIMASK(primask);

    return true;
}

static void POT_BufferPush(uint16_t sample) {
    const uint32_t head = potBufferHead;

    const uint32_t nextHead =
        (head + 1U) & ADC_BUFFER_MASK;

    if (nextHead == potBufferTail) {
        ++potBufferDropCount;
        return;
    }

    potBuffer[head] = sample;

    potBufferHead = nextHead;
}

static bool POT_BufferPop(uint16_t& sample) {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();

    const uint32_t tail = potBufferTail;

    if (tail == potBufferHead) {
        __set_PRIMASK(primask);
        return false;
    }

    sample = potBuffer[tail];

    potBufferTail =
        (tail + 1U) & ADC_BUFFER_MASK;

    __set_PRIMASK(primask);

    return true;
}

struct ADCSnapshot {
    uint32_t raw;
    uint32_t samples;
    uint32_t overruns;
    uint32_t errors;
    uint32_t bufferDrops;
    uint32_t bufferPending;
    uint32_t potRaw;
    uint32_t potSamples;
    uint32_t potDrops;
    uint32_t potPending;
};

static ADCSnapshot ADC_GetSnapshot() {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();

    const ADCSnapshot snapshot{
        adcRaw,
        adcSampleCount,
        adcOverrunCount,
        adcErrorCount,
        adcBufferDropCount,

        (adcBufferHead - adcBufferTail)
            & ADC_BUFFER_MASK,

        potRaw,
        potSampleCount,
        potBufferDropCount,
        (potBufferHead - potBufferTail) & ADC_BUFFER_MASK
    };

    __set_PRIMASK(primask);

    return snapshot;
}

static int32_t Encoder_CalculateDelta(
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

static constexpr int32_t ENCODER_COUNTS_PER_DETENT = 4;

static uint32_t encoderPreviousCounter = 0;
static int64_t encoderPositionCounts = 0;

static void Encoder_PositionInit() {
    encoderPreviousCounter =
        __HAL_TIM_GET_COUNTER(&htim2);

    encoderPositionCounts = 0;
}

static int32_t Encoder_Update() {
    const uint32_t current =
        __HAL_TIM_GET_COUNTER(&htim2);

    const int32_t delta = Encoder_CalculateDelta(
        current,
        encoderPreviousCounter
    );

    encoderPreviousCounter = current;

    encoderPositionCounts += delta;

    return delta;
}

static constexpr uint32_t SERVO_PWM_PSC = 99U;
static constexpr uint32_t SERVO_PWM_ARR = 19999U;

static constexpr uint16_t SERVO_MIN_PULSE_US = 1000U;
static constexpr uint16_t SERVO_MAX_PULSE_US = 2000U;
static constexpr uint16_t SERVO_NEUTRAL_PULSE_US = 1500U;

static_assert(
    SERVO_MIN_PULSE_US < SERVO_NEUTRAL_PULSE_US &&
    SERVO_NEUTRAL_PULSE_US < SERVO_MAX_PULSE_US,
    "Invalid servo pulse range"
);

static constexpr uint16_t MIRROR_FOLDED_PULSE_US =
    SERVO_MAX_PULSE_US;

static constexpr uint16_t MIRROR_DEPLOYED_PULSE_US =
    SERVO_MIN_PULSE_US;

static constexpr int32_t MIRROR_STEP_US = 20;

static uint16_t mirrorTargetPulseUs =
    SERVO_NEUTRAL_PULSE_US;

static int32_t mirrorEncoderRemainder = 0;

static void Servo_SetPulseWidthUs(uint16_t pulseUs);

static int32_t Mirror_ExtractDetents(int32_t delta) {
    const int64_t accumulated =
        static_cast<int64_t>(mirrorEncoderRemainder) +
        delta;

    const int32_t detents = static_cast<int32_t>(
        accumulated / ENCODER_COUNTS_PER_DETENT
    );

    mirrorEncoderRemainder = static_cast<int32_t>(
        accumulated % ENCODER_COUNTS_PER_DETENT
    );

    return detents;
}

static bool Mirror_Update(int32_t encoderDelta) {
    const int32_t detents =
        Mirror_ExtractDetents(encoderDelta);

    if (detents == 0) {
        return false;
    }

    int64_t requestedPulseUs =
        static_cast<int64_t>(mirrorTargetPulseUs) +
        static_cast<int64_t>(detents) *
        MIRROR_STEP_US;

    if (requestedPulseUs < SERVO_MIN_PULSE_US) {
        requestedPulseUs = SERVO_MIN_PULSE_US;
    }

    if (requestedPulseUs > SERVO_MAX_PULSE_US) {
        requestedPulseUs = SERVO_MAX_PULSE_US;
    }

    const uint16_t newPulseUs =
        static_cast<uint16_t>(requestedPulseUs);

    if (newPulseUs == mirrorTargetPulseUs) {
        return false;
    }

    mirrorTargetPulseUs = newPulseUs;

    Servo_SetPulseWidthUs(mirrorTargetPulseUs);

    return true;
}

static void Motor_SetCompare(uint32_t compare);

// AC-S05.7: potentiometer filter and open-loop motor controller.
static constexpr uint16_t POT_STOP_RAW = 16U;
static constexpr uint16_t POT_START_RAW = 32U;
static constexpr uint16_t POT_MAX_RAW = 4080U;
static constexpr uint32_t MOTOR_MIN_RUNNING_CCR = 300U;
static constexpr uint32_t MOTOR_STARTUP_CCR = 400U;
static constexpr uint32_t MOTOR_MAX_OPERATING_CCR = 500U;
static constexpr uint32_t MOTOR_BOOST_MS = 500U;
static constexpr uint32_t POT_TIMEOUT_MS = 100U;
static_assert(POT_STOP_RAW < POT_START_RAW && POT_START_RAW < POT_MAX_RAW);
static_assert(MOTOR_MIN_RUNNING_CCR <= MOTOR_STARTUP_CCR &&
              MOTOR_STARTUP_CCR <= MOTOR_MAX_OPERATING_CCR &&
              MOTOR_MAX_OPERATING_CCR <= MOTOR_PWM_MAX_CCR);

static uint16_t potWindow[SMA_WINDOW_SIZE]{};
static uint32_t potIndex = 0, potCount = 0, potSum = 0;
static uint16_t potFilteredRaw = 0;

static void POT_FilterUpdate(uint16_t sample) {
    potSum -= potWindow[potIndex];
    potWindow[potIndex] = sample;
    potSum += sample;
    potIndex = (potIndex + 1U) & SMA_WINDOW_MASK;
    if (potCount < SMA_WINDOW_SIZE) ++potCount;
    potFilteredRaw = static_cast<uint16_t>(potSum / potCount);
}

enum class MotorState : uint8_t { Interlocked, Stopped, Starting, Running, Fault };
static MotorState motorState = MotorState::Interlocked;
static uint32_t motorStartTick = 0;
static uint32_t motorTargetCompare = 0;
static uint32_t motorAppliedCompare = 0;

static const char* Motor_StateName() {
    switch (motorState) {
        case MotorState::Interlocked: return "INTERLOCKED";
        case MotorState::Stopped: return "STOPPED";
        case MotorState::Starting: return "STARTING";
        case MotorState::Running: return "RUNNING";
        case MotorState::Fault: return "FAULT";
    }
    return "UNKNOWN";
}

static uint32_t Motor_Map(uint16_t raw) {
    if (raw <= POT_START_RAW) return MOTOR_MIN_RUNNING_CCR;
    if (raw >= POT_MAX_RAW) return MOTOR_MAX_OPERATING_CCR;
    return MOTOR_MIN_RUNNING_CCR +
        (static_cast<uint32_t>(raw - POT_START_RAW) *
         (MOTOR_MAX_OPERATING_CCR - MOTOR_MIN_RUNNING_CCR)) /
        (POT_MAX_RAW - POT_START_RAW);
}

static void Motor_Apply(uint32_t compare) {
    if (compare != motorAppliedCompare) {
        Motor_SetCompare(compare);
        motorAppliedCompare = compare;
    }
}

static void Motor_Update(uint32_t now) {
    if (potFault || (now - potLastProcessedTick >= POT_TIMEOUT_MS)) {
        potFault = true;
        motorState = MotorState::Fault;
        motorTargetCompare = 0;
        Motor_Apply(0);
        return;
    }
    if (potCount < SMA_WINDOW_SIZE) return;
    if (potFilteredRaw <= POT_STOP_RAW) {
        motorState = MotorState::Stopped;
        motorTargetCompare = 0;
        Motor_Apply(0);
        return;
    }
    if (motorState == MotorState::Interlocked) return;
    if (motorState == MotorState::Stopped) {
        if (potFilteredRaw < POT_START_RAW) return;
        motorState = MotorState::Starting;
        motorStartTick = now;
    }
    motorTargetCompare = Motor_Map(potFilteredRaw);
    if (motorState == MotorState::Starting) {
        if (now - motorStartTick >= MOTOR_BOOST_MS) {
            motorState = MotorState::Running;
        } else {
            Motor_Apply(motorTargetCompare > MOTOR_STARTUP_CCR ?
                        motorTargetCompare : MOTOR_STARTUP_CCR);
            return;
        }
    }
    Motor_Apply(motorTargetCompare);
}

int main() {
    if (HAL_Init() != HAL_OK) {
        Error_Handler();
    }

    SystemClock_Config();
    UART2_Init();
    StatusLED_Init();
    Headlights_Init();
    ADC1_Init();
    TIM5_Init();
    TIM2_Encoder_Init();
    TIM3_PWM_Init();
    TIM4_PWM_Init();

    UART_Write("\r\n");
    UART_Write("================================\r\n");
    UART_Write("STM32 Automotive Control\r\n");
    UART_Write("AC-S05.7 - Potentiometer Motor Control\r\n");
    UART_Write("================================\r\n");

    // Arm the injected group and enable JEOC interrupt.
    if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    // Arm the regular group for external triggering.
    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    // Start hardware compare events.
    if (HAL_TIM_OC_Start(
            &htim5,
            TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_Encoder_Start(
        &htim2,
        TIM_CHANNEL_ALL) != HAL_OK) {
        Error_Handler();
    }
    
    Encoder_PositionInit();

    if (HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_1) != HAL_OK) {

        Error_Handler();
    }

    Servo_SetPulseWidthUs(SERVO_NEUTRAL_PULSE_US);

    UART_Write(
        "[SERVO] TIM3 PWM started | "
        "Frequency=50 Hz | Pulse=1500 us\r\n"
    );

    if (HAL_TIM_PWM_Start(
            &htim4,
            TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    Motor_SetCompare(MOTOR_PWM_MIN_CCR);

    UART_Write(
        "[MOTOR] TIM4 PWM started | "
        "Frequency=1000 Hz | Duty=0%\r\n"
    );

    char buffer[256];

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
    uint32_t lastSampleCount = 0;

    potLastProcessedTick = HAL_GetTick();

    while (true) {
        const uint32_t now = HAL_GetTick();

        // ADC sample processing task
        uint16_t sample = 0;

        while (ADC_BufferPop(sample)) {
            adcProcessedRaw = sample;

            ldrFilteredRaw = SMA_Update(sample);

            // Wait until the SMA window is fully initialized.
            if (smaCount == SMA_WINDOW_SIZE) {
                Headlights_Update(ldrFilteredRaw);
            }

            ++adcProcessedCount;
        }

        // Check acquisition health before accepting motor commands.
        const ADCSnapshot health = ADC_GetSnapshot();
        const uint32_t motorNow = HAL_GetTick();
        if (health.errors != 0U || health.potDrops != 0U ||
            motorNow - potLastProcessedTick >= POT_TIMEOUT_MS) {
            potFault = true;
        }
        while (POT_BufferPop(sample)) {
            POT_FilterUpdate(sample);
            ++potProcessedCount;
            potLastProcessedTick = HAL_GetTick();
        }
        const MotorState previousState = motorState;
        Motor_Update(HAL_GetTick());
        if (previousState != motorState) {
            std::snprintf(buffer, sizeof(buffer),
                "[MOTOR STATE] %s | Target=%lu | Applied=%lu | Tick=%lu\r\n",
                Motor_StateName(),
                static_cast<unsigned long>(motorTargetCompare),
                static_cast<unsigned long>(motorAppliedCompare),
                static_cast<unsigned long>(HAL_GetTick()));
            UART_Write(buffer);
        }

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

            const ADCSnapshot snapshot =
                ADC_GetSnapshot();

            const uint32_t samplesPerInterval =
                snapshot.samples - lastSampleCount;

            lastSampleCount = snapshot.samples;

            std::snprintf(
                buffer,
                sizeof(buffer),

                "[ADC] Raw=%lu | SMA=%lu | "
                "LED=%s | ON=%lu | OFF=%lu | "
                "RX=%lu | Processed=%lu | Samples=%lu | "
                "Pending=%lu | Drop=%lu | "
                "OVR=%lu | ERR=%lu\r\n",

                static_cast<unsigned long>(
                    adcProcessedRaw
                ),
                static_cast<unsigned long>(
                    ldrFilteredRaw
                ),

                headlightsEnabled ? "ON" : "OFF",

                static_cast<unsigned long>(
                    headlightsOnCount
                ),
                static_cast<unsigned long>(
                    headlightsOffCount
                ),
                static_cast<unsigned long>(
                    snapshot.samples
                ),
                static_cast<unsigned long>(
                    adcProcessedCount
                ),
                static_cast<unsigned long>(
                    samplesPerInterval
                ),
                static_cast<unsigned long>(
                    snapshot.bufferPending
                ),
                static_cast<unsigned long>(
                    snapshot.bufferDrops
                ),
                static_cast<unsigned long>(
                    snapshot.overruns
                ),
                static_cast<unsigned long>(
                    snapshot.errors
                )
            );

            UART_Write(buffer);

            std::snprintf(
                buffer,
                sizeof(buffer),
                "[POT] Raw=%lu | Regular=%lu | Injected=%lu | "
                "SMA=%u | Processed=%lu | Pending=%lu | Drop=%lu\r\n",
                static_cast<unsigned long>(snapshot.potRaw),
                static_cast<unsigned long>(snapshot.samples),
                static_cast<unsigned long>(snapshot.potSamples),
                static_cast<unsigned int>(potFilteredRaw),
                static_cast<unsigned long>(potProcessedCount),
                static_cast<unsigned long>(snapshot.potPending),
                static_cast<unsigned long>(snapshot.potDrops)
            );

            UART_Write(buffer);
            std::snprintf(buffer, sizeof(buffer),
                "[MOTOR] State=%s | Target=%lu | Applied=%lu | Tick=%lu\r\n",
                Motor_StateName(),
                static_cast<unsigned long>(motorTargetCompare),
                static_cast<unsigned long>(motorAppliedCompare),
                static_cast<unsigned long>(HAL_GetTick()));
            UART_Write(buffer);
        }

        const int32_t encoderDelta = Encoder_Update();

        if (encoderDelta != 0) {
            if (Mirror_Update(encoderDelta)) {
                std::snprintf(
                    buffer,
                    sizeof(buffer),
                    "[MIRROR] CNT=%lu | Position=%ld | "
                    "Remainder=%ld | Target=%u us\r\n",
                    static_cast<unsigned long>(
                        encoderPreviousCounter
                    ),
                    static_cast<long>(
                        encoderPositionCounts
                    ),
                    static_cast<long>(
                        mirrorEncoderRemainder
                    ),
                    static_cast<unsigned int>(
                        mirrorTargetPulseUs
                    )
                );

                UART_Write(buffer);
            }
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

static void Headlights_Init() {
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Keep headlights OFF during initialization.
    HAL_GPIO_WritePin(
        GPIOB,
        HEADLIGHTS_PIN,
        GPIO_PIN_RESET
    );

    GPIO_InitTypeDef gpio{};

    gpio.Pin = HEADLIGHTS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &gpio);
}

static void Headlights_Set(bool enabled) {
    HAL_GPIO_WritePin(
        GPIOB,
        HEADLIGHTS_PIN,
        enabled ? GPIO_PIN_SET : GPIO_PIN_RESET
    );
}

static void ADC1_Init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;

    HAL_GPIO_Init(GPIOA, &gpio);

    hadc1.Instance = ADC1;

    hadc1.Init.ClockPrescaler =
        ADC_CLOCK_SYNC_PCLK_DIV4;

    hadc1.Init.Resolution =
        ADC_RESOLUTION_12B;

    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;

    hadc1.Init.ExternalTrigConvEdge =
        ADC_EXTERNALTRIGCONVEDGE_RISING;

    hadc1.Init.ExternalTrigConv =
        ADC_EXTERNALTRIGCONV_T5_CC1;

    hadc1.Init.DataAlign =
        ADC_DATAALIGN_RIGHT;

    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;

    hadc1.Init.EOCSelection =
        ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    ADC_ChannelConfTypeDef channel{};

    channel.Channel = ADC_CHANNEL_4;
    channel.Rank = 1;
    channel.SamplingTime =
        ADC_SAMPLETIME_84CYCLES;

    if (HAL_ADC_ConfigChannel(
            &hadc1,
            &channel) != HAL_OK) {
        Error_Handler();
    }

    ADC_InjectionConfTypeDef injected{};

    injected.InjectedChannel = ADC_CHANNEL_5;
    injected.InjectedRank = ADC_INJECTED_RANK_1;
    injected.InjectedSamplingTime = ADC_SAMPLETIME_84CYCLES;

    injected.InjectedOffset = 0;
    injected.InjectedNbrOfConversion = 1;

    injected.InjectedDiscontinuousConvMode = DISABLE;
    injected.AutoInjectedConv = ENABLE;

    injected.ExternalTrigInjecConv = ADC_INJECTED_SOFTWARE_START;
    injected.ExternalTrigInjecConvEdge =
        ADC_EXTERNALTRIGINJECCONVEDGE_NONE;

    if (HAL_ADCEx_InjectedConfigChannel(
            &hadc1, &injected) != HAL_OK) {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(ADC_IRQn, 5, 0);
    HAL_NVIC_ClearPendingIRQ(ADC_IRQn);
    HAL_NVIC_EnableIRQ(ADC_IRQn);
}

static void TIM5_Init() {
    __HAL_RCC_TIM5_CLK_ENABLE();

    htim5.Instance = TIM5;

    htim5.Init.Prescaler = 99;
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period = 9999;
    htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

    htim5.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_OC_Init(&htim5) != HAL_OK) {
        Error_Handler();
    }

    TIM_OC_InitTypeDef oc{};

    oc.OCMode = TIM_OCMODE_PWM2;
    oc.Pulse = 5000;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_OC_ConfigChannel(
            &htim5,
            &oc,
            TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
}

static void TIM2_Encoder_Init() {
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
        Error_Handler();
    }

    __HAL_TIM_SET_COUNTER(&htim2, 1000U);
}

extern "C" void ADC_IRQHandler() {
    HAL_ADC_IRQHandler(&hadc1);
}

extern "C" void HAL_ADC_ConvCpltCallback(
    ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance != ADC1) {
        return;
    }

    const uint16_t sample =
        static_cast<uint16_t>(
            HAL_ADC_GetValue(hadc)
        );

    adcRaw = sample;

    ++adcSampleCount;

    ADC_BufferPush(sample);
}

extern "C" void HAL_ADC_ErrorCallback(
    ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance != ADC1) {
        return;
    }

    const uint32_t error =
        HAL_ADC_GetError(hadc);

    ++adcErrorCount;

    if ((error & HAL_ADC_ERROR_OVR) != 0U) {
        ++adcOverrunCount;
    }
}

extern "C" void HAL_ADCEx_InjectedConvCpltCallback(
    ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance != ADC1) {
        return;
    }

    potRaw = HAL_ADCEx_InjectedGetValue(
        hadc,
        ADC_INJECTED_RANK_1
    );

    ++potSampleCount;
    POT_BufferPush(static_cast<uint16_t>(potRaw));
}

static void TIM3_PWM_Init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM3;

    HAL_GPIO_Init(GPIOA, &gpio);

    htim3.Instance = TIM3;

    htim3.Init.Prescaler = SERVO_PWM_PSC;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = SERVO_PWM_ARR;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }

    TIM_OC_InitTypeDef oc{};

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = SERVO_NEUTRAL_PULSE_US;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim3,
            &oc,
            TIM_CHANNEL_1) != HAL_OK) {

        Error_Handler();
    }

    // Transfer initial preload values before starting PWM.
    TIM3->EGR = TIM_EGR_UG;
}

static void TIM4_PWM_Init() {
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
        Error_Handler();
    }

    TIM_OC_InitTypeDef oc{};

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = MOTOR_PWM_MIN_CCR;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim4,
            &oc,
            TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    TIM4->EGR = TIM_EGR_UG;
}

static void Servo_SetPulseWidthUs(uint16_t pulseUs) {
    if (pulseUs < SERVO_MIN_PULSE_US) {
        pulseUs = SERVO_MIN_PULSE_US;
    }

    if (pulseUs > SERVO_MAX_PULSE_US) {
        pulseUs = SERVO_MAX_PULSE_US;
    }

    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_1,
        pulseUs
    );
}

static void Motor_SetCompare(uint32_t compare) {
    if (compare > MOTOR_MAX_OPERATING_CCR) {
        compare = MOTOR_MAX_OPERATING_CCR;
    }

    __HAL_TIM_SET_COMPARE(
        &htim4,
        TIM_CHANNEL_1,
        compare
    );
}

static void Error_Handler() {
    __disable_irq();

    // Force motor output inactive if TIM4 is clocked.
    if (__HAL_RCC_TIM4_IS_CLK_ENABLED()) {
        TIM4->CCR1 = 0U;
        TIM4->EGR = TIM_EGR_UG;
    }

    while (true) {
        __NOP();
    }
}
