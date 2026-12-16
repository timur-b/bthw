#include "HeadlightsController.h"
#include "../drivers/Stm32HeadlightsGpio.h"
#include "../utils/SmaFilter.h"

namespace HeadlightsController {
namespace {

static uint32_t processedCount = 0;
static uint16_t raw = 0;

static constexpr uint32_t SMA_WINDOW_SIZE = 8U;

static SmaFilter<SMA_WINDOW_SIZE> ldrFilter;
static uint16_t filteredRaw = 0;

// Automatic headlights controller

static constexpr uint16_t HEADLIGHTS_ON_THRESHOLD =
    2400U;

static constexpr uint16_t HEADLIGHTS_OFF_THRESHOLD =
    2600U;

static_assert(
    HEADLIGHTS_ON_THRESHOLD <
        HEADLIGHTS_OFF_THRESHOLD,
    "Invalid headlights hysteresis thresholds"
);

static bool enabled = false;

static uint32_t onCount = 0;
static uint32_t offCount = 0;

static void updateHeadlights(uint16_t value) {
    if (!enabled) {

        if (value <= HEADLIGHTS_ON_THRESHOLD) {
            enabled = true;

            Stm32HeadlightsGpio::set(true);

            ++onCount;
        }

    } else {

        if (value >= HEADLIGHTS_OFF_THRESHOLD) {
            enabled = false;

            Stm32HeadlightsGpio::set(false);

            ++offCount;
        }
    }
}

} // namespace

void processSample(uint16_t sample) {
    raw = sample;

    filteredRaw = ldrFilter.update(sample);

    // Wait until the SMA window is fully initialized.
    if (ldrFilter.ready()) {
        updateHeadlights(filteredRaw);
    }

    ++processedCount;
}

Snapshot snapshot() {
    return {raw, filteredRaw, enabled, processedCount, onCount, offCount};
}

} // namespace HeadlightsController
