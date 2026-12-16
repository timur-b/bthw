#pragma once

#include "stm32f4xx.h"
#include <cstdint>

class Stm32CriticalSection final {
public:
    Stm32CriticalSection() noexcept
        : primask_(__get_PRIMASK()) {
        __disable_irq();
    }

    ~Stm32CriticalSection() noexcept {
        __set_PRIMASK(primask_);
    }

    Stm32CriticalSection(const Stm32CriticalSection&) = delete;
    Stm32CriticalSection& operator=(const Stm32CriticalSection&) = delete;
    Stm32CriticalSection(Stm32CriticalSection&&) = delete;
    Stm32CriticalSection& operator=(Stm32CriticalSection&&) = delete;

private:
    const uint32_t primask_;
};
