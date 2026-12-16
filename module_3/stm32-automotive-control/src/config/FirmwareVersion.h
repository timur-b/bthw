#pragma once

#include <cstdint>

namespace FirmwareVersion {

inline constexpr uint8_t MAJOR = 1U;
inline constexpr uint8_t MINOR = 0U;
inline constexpr uint8_t PATCH = 0U;

inline constexpr char PRODUCT_NAME[] =
    "STM32 Automotive Control";

inline constexpr char TARGET_MCU[] =
    "STM32F411CEU6";

}
