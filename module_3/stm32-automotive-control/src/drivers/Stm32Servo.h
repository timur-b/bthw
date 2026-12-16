#pragma once
#include <cstdint>

namespace Stm32Servo {

inline constexpr uint16_t MIN_PULSE_US = 1000U;
inline constexpr uint16_t MAX_PULSE_US = 2000U;
inline constexpr uint16_t NEUTRAL_PULSE_US = 1500U;

void init();
void start();
void setPulseWidthUs(uint16_t pulseUs);

}
