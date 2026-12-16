#pragma once

#include <cstdint>

namespace Stm32MotorPwm {
inline constexpr uint32_t MIN_COMPARE = 0U;
inline constexpr uint32_t MAX_OPERATING_COMPARE = 500U;

void init();
void start();
void setCompare(uint32_t compare);
}
