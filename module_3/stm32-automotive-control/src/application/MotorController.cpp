#include "MotorController.h"
#include "stm32f4xx_hal.h"
#include "../drivers/Stm32MotorPwm.h"
#include "../utils/SmaFilter.h"

namespace MotorController {
namespace {
static uint32_t potProcessedCount = 0;
static uint32_t potLastProcessedTick = 0;
static bool potFault = false;

// POT Simple Moving Average filter

static constexpr uint32_t SMA_WINDOW_SIZE = 8U;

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

static SmaFilter<SMA_WINDOW_SIZE> potFilter;
static uint16_t potFilteredRaw = 0;

static MotorState motorState = MotorState::Interlocked;
static uint32_t motorStartTick = 0;
static uint32_t motorTargetCompare = 0;
static uint32_t motorAppliedCompare = 0;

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

}

void init(uint32_t now) { potLastProcessedTick = now; }
void checkHealth(uint32_t errors, uint32_t drops, uint32_t now) {
    if (errors != 0U || drops != 0U ||
        now - potLastProcessedTick >= POT_TIMEOUT_MS) {
        potFault = true;
    }
}
void processSample(uint16_t sample) {
    potFilteredRaw = potFilter.update(sample);
    ++potProcessedCount;
    potLastProcessedTick = HAL_GetTick();
}
void update(uint32_t now) {
    if (potFault || (now - potLastProcessedTick >= POT_TIMEOUT_MS)) {
        potFault = true;
        motorState = MotorState::Fault;
        motorTargetCompare = 0;
        Motor_Apply(0);
        return;
    }
    if (!potFilter.ready()) return;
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

const char* stateName(MotorState state) {
    switch (state) {
        case MotorState::Interlocked: return "INTERLOCKED";
        case MotorState::Stopped: return "STOPPED";
        case MotorState::Starting: return "STARTING";
        case MotorState::Running: return "RUNNING";
        case MotorState::Fault: return "FAULT";
    }
    return "UNKNOWN";
}

Snapshot snapshot() {
    return {potFilteredRaw, potProcessedCount, motorState,
            motorTargetCompare, motorAppliedCompare, potFault};
}
}
