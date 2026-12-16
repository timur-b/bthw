#pragma once

#include <cstdint>

namespace Stm32Encoder {

inline constexpr int32_t COUNTS_PER_DETENT = 4;

void init();
void start();
void resetPosition();
int32_t update();
uint32_t counter();
int64_t positionCounts();

}
