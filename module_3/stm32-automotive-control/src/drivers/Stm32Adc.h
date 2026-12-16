#pragma once

#include <cstdint>

namespace Stm32Adc {

struct ADCSnapshot {
    uint32_t raw;
    uint32_t samples;
    uint32_t overruns;
    uint32_t errors;
    uint32_t bufferDrops;
    uint32_t bufferPending;
    uint32_t potRaw;
    uint32_t potSamples;
    uint32_t potDrops;
    uint32_t potPending;
};

void init();
void start();
bool popLdr(uint16_t& sample);
bool popPot(uint16_t& sample);
ADCSnapshot snapshot();

} // namespace Stm32Adc
