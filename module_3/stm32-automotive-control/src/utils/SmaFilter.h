#pragma once

#include <cstdint>

template<uint32_t WindowSize>
class SmaFilter final {
    static_assert(WindowSize >= 2U,
                  "SMA window must contain at least two samples");
    static_assert((WindowSize & (WindowSize - 1U)) == 0U,
                  "SMA window size must be a power of two");
    static_assert(WindowSize <= UINT32_MAX / UINT16_MAX,
                  "SMA accumulator overflow");

public:
    uint16_t update(uint16_t sample) {
        sum_ -= window_[index_];
        window_[index_] = sample;
        sum_ += sample;
        index_ = (index_ + 1U) & WINDOW_MASK;
        if (count_ < WindowSize) {
            ++count_;
        }
        return static_cast<uint16_t>(sum_ / count_);
    }

    bool ready() const {
        return count_ == WindowSize;
    }

private:
    static constexpr uint32_t WINDOW_MASK = WindowSize - 1U;
    uint16_t window_[WindowSize]{};
    uint32_t index_ = 0;
    uint32_t count_ = 0;
    uint32_t sum_ = 0;
};
