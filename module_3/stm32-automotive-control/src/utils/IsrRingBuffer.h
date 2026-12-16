#pragma once

#include <cstdint>
#include "Stm32CriticalSection.h"

// Single ISR producer, single main-context consumer.
template<uint32_t StorageSize>
class IsrRingBuffer final {
    static_assert(StorageSize >= 2U &&
                  (StorageSize & (StorageSize - 1U)) == 0U,
                  "Ring buffer size must be a power of two");
public:
    IsrRingBuffer() = default;
    IsrRingBuffer(const IsrRingBuffer&) = delete;
    IsrRingBuffer& operator=(const IsrRingBuffer&) = delete;

    void pushFromIsr(uint16_t sample) {
        const uint32_t head = head_;
        const uint32_t nextHead = (head + 1U) & MASK;
        if (nextHead == tail_) {
            ++drops_;
            return;
        }
        buffer_[head] = sample;
        head_ = nextHead;
    }

    bool pop(uint16_t& sample) {
        const Stm32CriticalSection criticalSection;
        const uint32_t tail = tail_;
        if (tail == head_) {
            return false;
        }
        sample = buffer_[tail];
        tail_ = (tail + 1U) & MASK;
        return true;
    }

    // Caller must hold a critical section for coherent diagnostics.
    uint32_t dropsUnsafe() const { return drops_; }
    uint32_t pendingUnsafe() const { return (head_ - tail_) & MASK; }

private:
    static constexpr uint32_t MASK = StorageSize - 1U;
    volatile uint16_t buffer_[StorageSize]{};
    volatile uint32_t head_ = 0;
    volatile uint32_t tail_ = 0;
    volatile uint32_t drops_ = 0;
};
