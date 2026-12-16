#pragma once
#include <cstdint>

namespace MirrorController {
struct Snapshot {
    uint16_t targetPulseUs;
    int32_t encoderRemainder;
};
bool update(int32_t encoderDelta);
Snapshot snapshot();
}
