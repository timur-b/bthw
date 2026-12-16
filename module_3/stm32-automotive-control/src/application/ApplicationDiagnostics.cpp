#include "ApplicationDiagnostics.h"
#include "../config/FirmwareVersion.h"
#include "HeadlightsController.h"
#include "MirrorController.h"
#include "../drivers/Stm32Adc.h"
#include "../drivers/Stm32Encoder.h"
#include "../board/Stm32Uart.h"
#include "stm32f4xx_hal.h"
#include <cstdio>

namespace ApplicationDiagnostics {
namespace {
uint32_t lastLogTick = 0;
uint32_t lastSampleCount = 0;
}

void logBanner() {
    char buffer[256];

    std::snprintf(
        buffer,
        sizeof(buffer),
        "\r\n"
        "================================================\r\n"
        "%s\r\n"
        "Firmware Version: %u.%u.%u\r\n"
        "Target: %s\r\n"
        "================================================\r\n",
        FirmwareVersion::PRODUCT_NAME,
        static_cast<unsigned int>(FirmwareVersion::MAJOR),
        static_cast<unsigned int>(FirmwareVersion::MINOR),
        static_cast<unsigned int>(FirmwareVersion::PATCH),
        FirmwareVersion::TARGET_MCU
    );

    Stm32Uart::write(buffer);

    Stm32Uart::write(
        "Automatic Headlights\r\n"
        "Mirror Adjustment\r\n"
        "Motor Speed Control\r\n"
        "================================================\r\n"
    );
}

void logServoStarted() {
    Stm32Uart::write(
        "[SERVO] TIM3 PWM started | "
        "Frequency=50 Hz | Pulse=1500 us\r\n"
    );
}

void logMotorStarted() {
    Stm32Uart::write(
        "[MOTOR] TIM4 PWM started | "
        "Frequency=1000 Hz | Duty=0%\r\n"
    );
}

void logClocks() {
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
}

void init(uint32_t now) {
    lastLogTick = now;
    lastSampleCount = 0;
}

void logMotorTransition(MotorController::MotorState previousState,
                        const MotorController::Snapshot& motor) {
    char buffer[256];
    if (previousState != motor.state) {
        std::snprintf(buffer, sizeof(buffer),
            "[MOTOR STATE] %s | Target=%lu | Applied=%lu | Tick=%lu\r\n",
            MotorController::stateName(motor.state),
            static_cast<unsigned long>(motor.targetCompare),
            static_cast<unsigned long>(motor.appliedCompare),
            static_cast<unsigned long>(HAL_GetTick()));
        Stm32Uart::write(buffer);
    }
}

void update(uint32_t now) {
    char buffer[256];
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
}

void logMirror() {
    char buffer[256];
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
