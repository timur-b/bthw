#include "stm32f4xx_hal.h"
#include "../board/Stm32Clock.h"
#include "../board/Stm32Uart.h"
#include "../board/Stm32StatusLed.h"
#include "../board/Stm32ErrorHandler.h"
#include "../drivers/Stm32HeadlightsGpio.h"
#include "../drivers/Stm32Servo.h"
#include "../drivers/Stm32MotorPwm.h"
#include "../drivers/Stm32Encoder.h"
#include "../drivers/Stm32Adc.h"
#include "MotorController.h"
#include "ApplicationDiagnostics.h"
#include "ApplicationBootstrap.h"

uint32_t ApplicationBootstrap::init() {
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

    const uint32_t lastLedTick = HAL_GetTick();
    ApplicationDiagnostics::init(lastLedTick);

    MotorController::init(HAL_GetTick());

    return lastLedTick;
}
