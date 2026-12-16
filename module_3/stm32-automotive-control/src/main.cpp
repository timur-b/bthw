#include "stm32f4xx_hal.h"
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
#include "application/ApplicationDiagnostics.h"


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

    ApplicationDiagnostics::logBanner();

    Stm32Adc::start();

    Stm32Encoder::start();
    
    Stm32Encoder::resetPosition();

    Stm32Servo::start();

    Stm32Servo::setPulseWidthUs(Stm32Servo::NEUTRAL_PULSE_US);

    ApplicationDiagnostics::logServoStarted();

    Stm32MotorPwm::start();

    Stm32MotorPwm::setCompare(Stm32MotorPwm::MIN_COMPARE);

    ApplicationDiagnostics::logMotorStarted();

    ApplicationDiagnostics::logClocks();

    uint32_t lastLedTick = HAL_GetTick();
    ApplicationDiagnostics::init(lastLedTick);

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
        ApplicationDiagnostics::logMotorTransition(previousState, motor);

        // Heartbeat task
        if ((now - lastLedTick) >= 500U) {
            lastLedTick = now;

            Stm32StatusLed::toggle();
        }

        // Diagnostic logging task
        ApplicationDiagnostics::update(now);

        const int32_t encoderDelta = Stm32Encoder::update();

        if (encoderDelta != 0) {
            if (MirrorController::update(encoderDelta)) {
                ApplicationDiagnostics::logMirror();
            }
        }
    }
}
