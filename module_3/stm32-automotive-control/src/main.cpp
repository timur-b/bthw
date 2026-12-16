#include "stm32f4xx_hal.h"
#include <cstdio>
#include "board/Stm32Clock.h"
#include "board/Stm32Uart.h"
#include "board/Stm32StatusLed.h"
#include "board/Stm32ErrorHandler.h"
#include "drivers/Stm32HeadlightsGpio.h"
#include "drivers/Stm32Servo.h"
#include "drivers/Stm32MotorPwm.h"
#include "drivers/Stm32Encoder.h"
#include "drivers/Stm32Adc.h"


static uint32_t adcProcessedCount = 0;
static uint16_t adcProcessedRaw = 0;
static uint32_t potProcessedCount = 0;
static uint32_t potLastProcessedTick = 0;
static bool potFault = false;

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

            Stm32HeadlightsGpio::set(true);

            ++headlightsOnCount;
        }

    } else {

        if (filteredRaw >= HEADLIGHTS_OFF_THRESHOLD) {
            headlightsEnabled = false;

            Stm32HeadlightsGpio::set(false);

            ++headlightsOffCount;
        }
    }
}

static constexpr uint16_t MIRROR_FOLDED_PULSE_US =
    Stm32Servo::MAX_PULSE_US;

static constexpr uint16_t MIRROR_DEPLOYED_PULSE_US =
    Stm32Servo::MIN_PULSE_US;

static constexpr int32_t MIRROR_STEP_US = 20;

static uint16_t mirrorTargetPulseUs =
    Stm32Servo::NEUTRAL_PULSE_US;

static int32_t mirrorEncoderRemainder = 0;


static int32_t Mirror_ExtractDetents(int32_t delta) {
    const int64_t accumulated =
        static_cast<int64_t>(mirrorEncoderRemainder) +
        delta;

    const int32_t detents = static_cast<int32_t>(
        accumulated / Stm32Encoder::COUNTS_PER_DETENT
    );

    mirrorEncoderRemainder = static_cast<int32_t>(
        accumulated % Stm32Encoder::COUNTS_PER_DETENT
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

    if (requestedPulseUs < Stm32Servo::MIN_PULSE_US) {
        requestedPulseUs = Stm32Servo::MIN_PULSE_US;
    }

    if (requestedPulseUs > Stm32Servo::MAX_PULSE_US) {
        requestedPulseUs = Stm32Servo::MAX_PULSE_US;
    }

    const uint16_t newPulseUs =
        static_cast<uint16_t>(requestedPulseUs);

    if (newPulseUs == mirrorTargetPulseUs) {
        return false;
    }

    mirrorTargetPulseUs = newPulseUs;

    Stm32Servo::setPulseWidthUs(mirrorTargetPulseUs);

    return true;
}

// AC-S05.7: potentiometer filter and open-loop motor controller.
static constexpr uint16_t POT_STOP_RAW = 16U;
static constexpr uint16_t POT_START_RAW = 32U;
static constexpr uint16_t POT_MAX_RAW = 4080U;
static constexpr uint32_t MOTOR_MIN_RUNNING_CCR = 300U;
static constexpr uint32_t MOTOR_STARTUP_CCR = 400U;
static constexpr uint32_t MOTOR_BOOST_MS = 500U;
static constexpr uint32_t POT_TIMEOUT_MS = 100U;
static_assert(POT_STOP_RAW < POT_START_RAW && POT_START_RAW < POT_MAX_RAW);
static_assert(MOTOR_MIN_RUNNING_CCR <= MOTOR_STARTUP_CCR &&
              MOTOR_STARTUP_CCR <= Stm32MotorPwm::MAX_OPERATING_COMPARE);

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
    if (raw >= POT_MAX_RAW) return Stm32MotorPwm::MAX_OPERATING_COMPARE;
    return MOTOR_MIN_RUNNING_CCR +
        (static_cast<uint32_t>(raw - POT_START_RAW) *
         (Stm32MotorPwm::MAX_OPERATING_COMPARE - MOTOR_MIN_RUNNING_CCR)) /
        (POT_MAX_RAW - POT_START_RAW);
}

static void Motor_Apply(uint32_t compare) {
    if (compare != motorAppliedCompare) {
        Stm32MotorPwm::setCompare(compare);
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
        Stm32ErrorHandler::handle();
    }

    Stm32Clock::init();
    Stm32Uart::init();
    Stm32StatusLed::init();
    Stm32HeadlightsGpio::init();
    Stm32Adc::init();
    Stm32Encoder::init();
    Stm32Servo::init();
    Stm32MotorPwm::init();

    Stm32Uart::write("\r\n");
    Stm32Uart::write("================================\r\n");
    Stm32Uart::write("STM32 Automotive Control\r\n");
    Stm32Uart::write("AC-S05.7 - Potentiometer Motor Control\r\n");
    Stm32Uart::write("================================\r\n");

    Stm32Adc::start();

    Stm32Encoder::start();
    
    Stm32Encoder::resetPosition();

    Stm32Servo::start();

    Stm32Servo::setPulseWidthUs(Stm32Servo::NEUTRAL_PULSE_US);

    Stm32Uart::write(
        "[SERVO] TIM3 PWM started | "
        "Frequency=50 Hz | Pulse=1500 us\r\n"
    );

    Stm32MotorPwm::start();

    Stm32MotorPwm::setCompare(Stm32MotorPwm::MIN_COMPARE);

    Stm32Uart::write(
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

    Stm32Uart::write(buffer);

    uint32_t lastLogTick = HAL_GetTick();
    uint32_t lastLedTick = lastLogTick;
    uint32_t lastSampleCount = 0;

    potLastProcessedTick = HAL_GetTick();

    while (true) {
        const uint32_t now = HAL_GetTick();

        // ADC sample processing task
        uint16_t sample = 0;

        while (Stm32Adc::popLdr(sample)) {
            adcProcessedRaw = sample;

            ldrFilteredRaw = SMA_Update(sample);

            // Wait until the SMA window is fully initialized.
            if (smaCount == SMA_WINDOW_SIZE) {
                Headlights_Update(ldrFilteredRaw);
            }

            ++adcProcessedCount;
        }

        // Check acquisition health before accepting motor commands.
        const Stm32Adc::ADCSnapshot health = Stm32Adc::snapshot();
        const uint32_t motorNow = HAL_GetTick();
        if (health.errors != 0U || health.potDrops != 0U ||
            motorNow - potLastProcessedTick >= POT_TIMEOUT_MS) {
            potFault = true;
        }
        while (Stm32Adc::popPot(sample)) {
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
            Stm32Uart::write(buffer);
        }

        // Heartbeat task
        if ((now - lastLedTick) >= 500U) {
            lastLedTick = now;

            Stm32StatusLed::toggle();
        }

        // Diagnostic logging task
        if ((now - lastLogTick) >= 1000U) {
            lastLogTick = now;

            const Stm32Adc::ADCSnapshot snapshot =
                Stm32Adc::snapshot();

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

            Stm32Uart::write(buffer);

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

            Stm32Uart::write(buffer);
            std::snprintf(buffer, sizeof(buffer),
                "[MOTOR] State=%s | Target=%lu | Applied=%lu | Tick=%lu\r\n",
                Motor_StateName(),
                static_cast<unsigned long>(motorTargetCompare),
                static_cast<unsigned long>(motorAppliedCompare),
                static_cast<unsigned long>(HAL_GetTick()));
            Stm32Uart::write(buffer);
        }

        const int32_t encoderDelta = Stm32Encoder::update();

        if (encoderDelta != 0) {
            if (Mirror_Update(encoderDelta)) {
                std::snprintf(
                    buffer,
                    sizeof(buffer),
                    "[MIRROR] CNT=%lu | Position=%ld | "
                    "Remainder=%ld | Target=%u us\r\n",
                    static_cast<unsigned long>(
                        Stm32Encoder::counter()
                    ),
                    static_cast<long>(
                        Stm32Encoder::positionCounts()
                    ),
                    static_cast<long>(
                        mirrorEncoderRemainder
                    ),
                    static_cast<unsigned int>(
                        mirrorTargetPulseUs
                    )
                );

                Stm32Uart::write(buffer);
            }
        }
    }
}
