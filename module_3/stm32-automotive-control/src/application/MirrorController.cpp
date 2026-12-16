#include "MirrorController.h"
#include "../drivers/Stm32Encoder.h"
#include "../drivers/Stm32Servo.h"

namespace MirrorController {
namespace {

static constexpr uint16_t MIRROR_FOLDED_PULSE_US =
    Stm32Servo::MAX_PULSE_US;

static constexpr uint16_t MIRROR_DEPLOYED_PULSE_US =
    Stm32Servo::MIN_PULSE_US;

static constexpr int32_t MIRROR_STEP_US = 20;

static uint16_t mirrorTargetPulseUs =
    Stm32Servo::NEUTRAL_PULSE_US;

static int32_t mirrorEncoderRemainder = 0;


static int32_t extractDetents(int32_t delta) {
    const int64_t accumulated =
        static_cast<int64_t>(mirrorEncoderRemainder) +
        delta;

    const int32_t detents = static_cast<int32_t>(
        accumulated / Stm32Encoder::COUNTS_PER_DETENT
    );

    mirrorEncoderRemainder = static_cast<int32_t>(
        accumulated % Stm32Encoder::COUNTS_PER_DETENT
    );

    return detents;
}

} // namespace

bool update(int32_t encoderDelta) {
    const int32_t detents =
        extractDetents(encoderDelta);

    if (detents == 0) {
        return false;
    }

    int64_t requestedPulseUs =
        static_cast<int64_t>(mirrorTargetPulseUs) +
        static_cast<int64_t>(detents) *
        MIRROR_STEP_US;

    if (requestedPulseUs < Stm32Servo::MIN_PULSE_US) {
        requestedPulseUs = Stm32Servo::MIN_PULSE_US;
    }

    if (requestedPulseUs > Stm32Servo::MAX_PULSE_US) {
        requestedPulseUs = Stm32Servo::MAX_PULSE_US;
    }

    const uint16_t newPulseUs =
        static_cast<uint16_t>(requestedPulseUs);

    if (newPulseUs == mirrorTargetPulseUs) {
        return false;
    }

    mirrorTargetPulseUs = newPulseUs;

    Stm32Servo::setPulseWidthUs(mirrorTargetPulseUs);

    return true;
}

Snapshot snapshot() {
    return {mirrorTargetPulseUs, mirrorEncoderRemainder};
}

} // namespace MirrorController
