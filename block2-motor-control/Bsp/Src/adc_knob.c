#include "peripherals.h"
#include "app_config.h"

ADC_HandleTypeDef hadc1;
static volatile uint16_t raw_sample;
static volatile uint32_t sample_count;
static volatile uint32_t error_count;
static volatile uint32_t last_sample;
static volatile uint8_t busy;
static uint32_t last_request;

void Adc_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    ADC_ChannelConfTypeDef channel = {0};
    __HAL_RCC_ADC1_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4; /* PCLK2=84MHz -> 21MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1u;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Board_Fatal(20u);
    channel.Channel = ADC_CHANNEL_0;
    channel.Rank = 1u;
    channel.SamplingTime = ADC_SAMPLETIME_144CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) Board_Fatal(21u);
    HAL_NVIC_SetPriority(ADC_IRQn, 4u, 0u);
    HAL_NVIC_EnableIRQ(ADC_IRQn);
}

void Adc_Task(uint32_t now)
{
    if ((uint32_t)(now-last_request) < APP_ADC_INTERVAL_MS) return;
    last_request = now;
    if (busy) return;
    busy = 1u;
    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
        busy = 0u;
        error_count++;
    }
}

void Adc_OnComplete(void)
{
    raw_sample = (uint16_t)HAL_ADC_GetValue(&hadc1);
    last_sample = HAL_GetTick();
    sample_count++;
    busy = 0u;
}

void Adc_OnError(void)
{
    error_count++;
    busy = 0u;
    (void)HAL_ADC_Stop_IT(&hadc1);
}

uint8_t Adc_Snapshot(uint16_t *raw, uint32_t *samples, uint32_t *errors, uint32_t *last_ms)
{
    uint32_t lock = Board_Lock();
    *raw = raw_sample;
    *samples = sample_count;
    *errors = error_count;
    *last_ms = last_sample;
    Board_Unlock(lock);
    return (uint8_t)(*samples != 0u);
}
