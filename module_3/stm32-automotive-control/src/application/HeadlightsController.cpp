#include "HeadlightsController.h"
#include "../drivers/Stm32HeadlightsGpio.h"

namespace HeadlightsController {
namespace {

static uint32_t processedCount = 0;
static uint16_t raw = 0;

static constexpr uint32_t SMA_WINDOW_SIZE = 8U;

static constexpr uint32_t SMA_WINDOW_MASK =
    SMA_WINDOW_SIZE - 1U;

static_assert(
    SMA_WINDOW_SIZE >= 2U &&
    (SMA_WINDOW_SIZE & SMA_WINDOW_MASK) == 0U,
    "SMA window size must be a power of two"
);

static uint16_t smaWindow[SMA_WINDOW_SIZE]{};

static uint32_t smaIndex = 0;
static uint32_t smaCount = 0;
static uint32_t smaSum = 0;

static uint16_t filteredRaw = 0;

static uint16_t updateSma(uint16_t sample) {
    // Remove the oldest sample from the sum.
    smaSum -= smaWindow[smaIndex];

    // Store the new sample.
    smaWindow[smaIndex] = sample;

    // Add the new sample to the sum.
    smaSum += sample;

    // Advance the circular write index.
    smaIndex =
        (smaIndex + 1U) & SMA_WINDOW_MASK;

    // Handle initial window filling.
    if (smaCount < SMA_WINDOW_SIZE) {
        ++smaCount;
    }

    // Calculate the current average.
    return static_cast<uint16_t>(
        smaSum / smaCount
    );
}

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

    filteredRaw = updateSma(sample);

    // Wait until the SMA window is fully initialized.
    if (smaCount == SMA_WINDOW_SIZE) {
        updateHeadlights(filteredRaw);
    }

    ++processedCount;
}

Snapshot snapshot() {
    return {raw, filteredRaw, enabled, processedCount, onCount, offCount};
}

} // namespace HeadlightsController
