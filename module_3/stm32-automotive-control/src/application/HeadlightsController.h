#pragma once

#include <cstdint>

namespace HeadlightsController {

struct Snapshot {
    uint16_t raw;
    uint16_t filteredRaw;
    bool enabled;
    uint32_t processedCount;
    uint32_t onCount;
    uint32_t offCount;
};

void processSample(uint16_t sample);
Snapshot snapshot();

}
