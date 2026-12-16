#pragma once
#include <cstdint>
namespace MotorController {
enum class MotorState : uint8_t { Interlocked, Stopped, Starting, Running, Fault };
struct Snapshot {
    uint16_t filteredRaw;
    uint32_t processedCount;
    MotorState state;
    uint32_t targetCompare;
    uint32_t appliedCompare;
    bool fault;
};
void init(uint32_t now);
void checkHealth(uint32_t errors, uint32_t drops, uint32_t now);
void processSample(uint16_t sample);
void update(uint32_t now);
Snapshot snapshot();
const char* stateName(MotorState state);
}
