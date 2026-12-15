#include "Stm32ErrorHandler.h"
#include "stm32f4xx_hal.h"

namespace Stm32ErrorHandler {

[[noreturn]] void handle() {
    __disable_irq();

    // Force motor output inactive if TIM4 is clocked.
    if (__HAL_RCC_TIM4_IS_CLK_ENABLED()) {
        TIM4->CCR1 = 0U;
        TIM4->EGR = TIM_EGR_UG;
    }

    while (true) {
        __NOP();
    }
}

}
