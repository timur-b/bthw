#include "Stm32Adc.h"
#include "../board/Stm32ErrorHandler.h"
#include "stm32f4xx_hal.h"

namespace Stm32Adc {
namespace {

static ADC_HandleTypeDef hadc1{};


static TIM_HandleTypeDef htim5{};



// Diagnostic variables
static volatile uint32_t adcRaw = 0;
static volatile uint32_t adcSampleCount = 0;
static volatile uint32_t adcOverrunCount = 0;
static volatile uint32_t adcErrorCount = 0;

static constexpr uint32_t ADC_BUFFER_SIZE = 32U;

static constexpr uint32_t ADC_BUFFER_MASK =
    ADC_BUFFER_SIZE - 1U;

static_assert(
    ADC_BUFFER_SIZE >= 2U &&
    (ADC_BUFFER_SIZE & ADC_BUFFER_MASK) == 0U,
    "ADC buffer size must be a power of two"
);

static volatile uint16_t adcBuffer[ADC_BUFFER_SIZE]{};

static volatile uint32_t adcBufferHead = 0;
static volatile uint32_t adcBufferTail = 0;

static volatile uint32_t adcBufferDropCount = 0;


static volatile uint32_t potRaw = 0;
static volatile uint32_t potSampleCount = 0;
static volatile uint16_t potBuffer[ADC_BUFFER_SIZE]{};
static volatile uint32_t potBufferHead = 0;
static volatile uint32_t potBufferTail = 0;
static volatile uint32_t potBufferDropCount = 0;

static void ADC_BufferPush(uint16_t sample) {
    const uint32_t head = adcBufferHead;

    const uint32_t nextHead =
        (head + 1U) & ADC_BUFFER_MASK;

    if (nextHead == adcBufferTail) {
        ++adcBufferDropCount;
        return;
    }

    adcBuffer[head] = sample;

    adcBufferHead = nextHead;
}

static void POT_BufferPush(uint16_t sample) {
    const uint32_t head = potBufferHead;

    const uint32_t nextHead =
        (head + 1U) & ADC_BUFFER_MASK;

    if (nextHead == potBufferTail) {
        ++potBufferDropCount;
        return;
    }

    potBuffer[head] = sample;

    potBufferHead = nextHead;
}

static void ADC1_Init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};

    gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;

    HAL_GPIO_Init(GPIOA, &gpio);

    hadc1.Instance = ADC1;

    hadc1.Init.ClockPrescaler =
        ADC_CLOCK_SYNC_PCLK_DIV4;

    hadc1.Init.Resolution =
        ADC_RESOLUTION_12B;

    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;

    hadc1.Init.ExternalTrigConvEdge =
        ADC_EXTERNALTRIGCONVEDGE_RISING;

    hadc1.Init.ExternalTrigConv =
        ADC_EXTERNALTRIGCONV_T5_CC1;

    hadc1.Init.DataAlign =
        ADC_DATAALIGN_RIGHT;

    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;

    hadc1.Init.EOCSelection =
        ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    ADC_ChannelConfTypeDef channel{};

    channel.Channel = ADC_CHANNEL_4;
    channel.Rank = 1;
    channel.SamplingTime =
        ADC_SAMPLETIME_84CYCLES;

    if (HAL_ADC_ConfigChannel(
            &hadc1,
            &channel) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    ADC_InjectionConfTypeDef injected{};

    injected.InjectedChannel = ADC_CHANNEL_5;
    injected.InjectedRank = ADC_INJECTED_RANK_1;
    injected.InjectedSamplingTime = ADC_SAMPLETIME_84CYCLES;

    injected.InjectedOffset = 0;
    injected.InjectedNbrOfConversion = 1;

    injected.InjectedDiscontinuousConvMode = DISABLE;
    injected.AutoInjectedConv = ENABLE;

    injected.ExternalTrigInjecConv = ADC_INJECTED_SOFTWARE_START;
    injected.ExternalTrigInjecConvEdge =
        ADC_EXTERNALTRIGINJECCONVEDGE_NONE;

    if (HAL_ADCEx_InjectedConfigChannel(
            &hadc1, &injected) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    HAL_NVIC_SetPriority(ADC_IRQn, 5, 0);
    HAL_NVIC_ClearPendingIRQ(ADC_IRQn);
    HAL_NVIC_EnableIRQ(ADC_IRQn);
}

static void TIM5_Init() {
    __HAL_RCC_TIM5_CLK_ENABLE();

    htim5.Instance = TIM5;

    htim5.Init.Prescaler = 99;
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period = 9999;
    htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

    htim5.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_OC_Init(&htim5) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    TIM_OC_InitTypeDef oc{};

    oc.OCMode = TIM_OCMODE_PWM2;
    oc.Pulse = 5000;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_OC_ConfigChannel(
            &htim5,
            &oc,
            TIM_CHANNEL_1) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }
}

} // namespace

void init() {
    ADC1_Init();
    TIM5_Init();
}

void start() {
    // Arm the injected group and enable JEOC interrupt.
    if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    // Arm the regular group for external triggering.
    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }

    // Start hardware compare events.
    if (HAL_TIM_OC_Start(
            &htim5,
            TIM_CHANNEL_1) != HAL_OK) {
        Stm32ErrorHandler::handle();
    }
}

bool popLdr(uint16_t& sample) {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();

    const uint32_t tail = adcBufferTail;

    if (tail == adcBufferHead) {
        __set_PRIMASK(primask);
        return false;
    }

    sample = adcBuffer[tail];

    adcBufferTail =
        (tail + 1U) & ADC_BUFFER_MASK;

    __set_PRIMASK(primask);

    return true;
}

bool popPot(uint16_t& sample) {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();

    const uint32_t tail = potBufferTail;

    if (tail == potBufferHead) {
        __set_PRIMASK(primask);
        return false;
    }

    sample = potBuffer[tail];

    potBufferTail =
        (tail + 1U) & ADC_BUFFER_MASK;

    __set_PRIMASK(primask);

    return true;
}

ADCSnapshot snapshot() {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();

    const ADCSnapshot snapshot{
        adcRaw,
        adcSampleCount,
        adcOverrunCount,
        adcErrorCount,
        adcBufferDropCount,

        (adcBufferHead - adcBufferTail)
            & ADC_BUFFER_MASK,

        potRaw,
        potSampleCount,
        potBufferDropCount,
        (potBufferHead - potBufferTail) & ADC_BUFFER_MASK
    };

    __set_PRIMASK(primask);

    return snapshot;
}

} // namespace Stm32Adc

extern "C" void ADC_IRQHandler() {
    HAL_ADC_IRQHandler(&Stm32Adc::hadc1);
}

extern "C" void HAL_ADC_ConvCpltCallback(
    ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance != ADC1) {
        return;
    }

    const uint16_t sample =
        static_cast<uint16_t>(
            HAL_ADC_GetValue(hadc)
        );

    Stm32Adc::adcRaw = sample;

    ++Stm32Adc::adcSampleCount;

    Stm32Adc::ADC_BufferPush(sample);
}

extern "C" void HAL_ADC_ErrorCallback(
    ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance != ADC1) {
        return;
    }

    const uint32_t error =
        HAL_ADC_GetError(hadc);

    ++Stm32Adc::adcErrorCount;

    if ((error & HAL_ADC_ERROR_OVR) != 0U) {
        ++Stm32Adc::adcOverrunCount;
    }
}

extern "C" void HAL_ADCEx_InjectedConvCpltCallback(
    ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance != ADC1) {
        return;
    }

    Stm32Adc::potRaw = HAL_ADCEx_InjectedGetValue(
        hadc,
        ADC_INJECTED_RANK_1
    );

    ++Stm32Adc::potSampleCount;
    Stm32Adc::POT_BufferPush(static_cast<uint16_t>(Stm32Adc::potRaw));
}
