#pragma once
#include <cstdint>
#include "MotorController.h"

namespace ApplicationDiagnostics {
void logBanner();
void logServoStarted();
void logMotorStarted();
void logClocks();
void init(uint32_t now);
void logMotorTransition(MotorController::MotorState previousState,
                        const MotorController::Snapshot& motor);
void update(uint32_t now);
void logMirror();
}
