#include "stm32f4xx_hal.h"
#include "board/Stm32StatusLed.h"
#include "drivers/Stm32Encoder.h"
#include "drivers/Stm32Adc.h"
#include "application/HeadlightsController.h"
#include "application/MirrorController.h"
#include "application/MotorController.h"
#include "application/ApplicationDiagnostics.h"
#include "application/ApplicationBootstrap.h"

int main() {
    uint32_t lastLedTick = ApplicationBootstrap::init();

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
