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
#include "application/HeadlightsController.h"
#include "application/MirrorController.h"
#include "application/MotorController.h"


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

    MotorController::init(HAL_GetTick());

    while (true) {
        const uint32_t now = HAL_GetTick();

        // ADC sample processing task
        uint16_t sample = 0;

        while (Stm32Adc::popLdr(sample)) {
            HeadlightsController::processSample(sample);
        }

        // Check acquisition health before accepting motor commands.
        const Stm32Adc::ADCSnapshot health = Stm32Adc::snapshot();
        const uint32_t motorNow = HAL_GetTick();
        MotorController::checkHealth(health.errors, health.potDrops, motorNow);
        while (Stm32Adc::popPot(sample)) {
            MotorController::processSample(sample);
        }
        const auto previousState = MotorController::snapshot().state;
        MotorController::update(HAL_GetTick());
        const auto motor = MotorController::snapshot();
        if (previousState != motor.state) {
            std::snprintf(buffer, sizeof(buffer),
                "[MOTOR STATE] %s | Target=%lu | Applied=%lu | Tick=%lu\r\n",
                MotorController::stateName(motor.state),
                static_cast<unsigned long>(motor.targetCompare),
                static_cast<unsigned long>(motor.appliedCompare),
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

            const HeadlightsController::Snapshot headlights =
                HeadlightsController::snapshot();

            const auto motor = MotorController::snapshot();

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
                    headlights.raw
                ),
                static_cast<unsigned long>(
                    headlights.filteredRaw
                ),

                headlights.enabled ? "ON" : "OFF",

                static_cast<unsigned long>(
                    headlights.onCount
                ),
                static_cast<unsigned long>(
                    headlights.offCount
                ),
                static_cast<unsigned long>(
                    snapshot.samples
                ),
                static_cast<unsigned long>(
                    headlights.processedCount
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
                static_cast<unsigned int>(motor.filteredRaw),
                static_cast<unsigned long>(motor.processedCount),
                static_cast<unsigned long>(snapshot.potPending),
                static_cast<unsigned long>(snapshot.potDrops)
            );

            Stm32Uart::write(buffer);
            std::snprintf(buffer, sizeof(buffer),
                "[MOTOR] State=%s | Target=%lu | Applied=%lu | Tick=%lu\r\n",
                MotorController::stateName(motor.state),
                static_cast<unsigned long>(motor.targetCompare),
                static_cast<unsigned long>(motor.appliedCompare),
                static_cast<unsigned long>(HAL_GetTick()));
            Stm32Uart::write(buffer);
        }

        const int32_t encoderDelta = Stm32Encoder::update();

        if (encoderDelta != 0) {
            if (MirrorController::update(encoderDelta)) {
                const auto mirror = MirrorController::snapshot();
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
                        mirror.encoderRemainder
                    ),
                    static_cast<unsigned int>(
                        mirror.targetPulseUs
                    )
                );

                Stm32Uart::write(buffer);
            }
        }
    }
}
