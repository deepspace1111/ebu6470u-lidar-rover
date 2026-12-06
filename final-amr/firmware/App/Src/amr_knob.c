#include "amr_knob.h"

#include "stm32f4xx.h"

#define KNOB_INTERVAL_MS 20u
#define KNOB_DEADBAND 20u

static uint32_t filtered_q8;
static uint16_t raw_sample;
static uint16_t permille_value;
static volatile uint32_t sample_count;
static volatile uint32_t error_count;
static uint32_t last_sample;
static bool knob_enabled;

bool amr_knob_enabled(void) { return knob_enabled; }

void amr_knob_set_enabled(bool on) { knob_enabled = on; }

uint16_t amr_knob_raw(void) { return raw_sample; }

uint16_t amr_knob_permille(void) { return permille_value; }

uint32_t amr_knob_samples(void) { return sample_count; }

uint32_t amr_knob_errors(void) { return error_count; }

float amr_knob_scale(void)
{
    if (!knob_enabled || sample_count == 0u) return 1.0f;
    return (float)permille_value / 1000.0f;
}

void amr_knob_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    GPIOA->MODER |= 3u;
    GPIOA->PUPDR &= ~3u;

    ADC123_COMMON->CCR = (ADC123_COMMON->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;
    ADC1->CR1 = 0;
    ADC1->CR2 = 0;
    ADC1->SMPR2 = (ADC1->SMPR2 & ~ADC_SMPR2_SMP0) | ADC_SMPR2_SMP0;
    ADC1->SQR1 = 0;
    ADC1->SQR3 = 0;
    ADC1->CR2 = ADC_CR2_ADON;
    for (volatile uint32_t i = 0; i < 4000u; ++i) {
        __NOP();
    }

    filtered_q8 = 0;
    raw_sample = 0;
    permille_value = 0;
    sample_count = 0;
    error_count = 0;
    last_sample = 0;
    knob_enabled = false;
}

static bool adc_sample(uint16_t *out)
{
    uint32_t guard = 20000u;

    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC)) {
        if (!--guard) {
            ++error_count;
            return false;
        }
    }
    *out = (uint16_t)(ADC1->DR & 0x0FFFu);
    return true;
}

void amr_knob_step(uint32_t now)
{
    uint16_t raw;
    uint32_t scaled;

    if ((uint32_t)(now - last_sample) < KNOB_INTERVAL_MS) return;
    last_sample = now;
    if (!adc_sample(&raw)) return;

    raw_sample = raw;
    if (sample_count == 0u) {
        filtered_q8 = (uint32_t)raw << 8;
    } else {
        filtered_q8 = (filtered_q8 * 7u + ((uint32_t)raw << 8)) / 8u;
    }
    ++sample_count;

    scaled = (((filtered_q8 >> 8) * 1000u) + 2047u) / 4095u;
    if (scaled <= KNOB_DEADBAND) scaled = 0u;
    permille_value = (uint16_t)scaled;
}
