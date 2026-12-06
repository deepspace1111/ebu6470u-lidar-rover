#ifndef ENCODER_CORE_H
#define ENCODER_CORE_H
#include "app_config.h"

typedef struct {
    uint32_t rising_edges;
    uint32_t last_rise_us;
    uint32_t last_fall_us;
    uint32_t last_edge_ms;
    uint32_t period_us;
    uint32_t high_us;
    uint8_t have_rise;
    uint8_t have_fall;
    uint8_t period_valid;
    uint8_t duty_valid;
} EncoderCore;
typedef struct {
    uint32_t period_us;
    uint32_t high_us;
    uint32_t frequency_millihz;
    uint32_t rpm_milli;
    uint16_t duty_permille;
    uint8_t period_valid;
    uint8_t duty_valid;
} EncoderResult;

void EncoderCore_Init(EncoderCore *state);
void EncoderCore_Rising(EncoderCore *state, uint32_t time_us, uint32_t now_ms);
void EncoderCore_Falling(EncoderCore *state, uint32_t time_us);
EncoderResult EncoderCore_Calculate(const EncoderCore *snapshot, uint32_t now_ms);
uint32_t EncoderCore_MinimumRpmMicro(void);
uint32_t EncoderCore_ExtendCapture(uint32_t overflow_base, uint16_t capture, uint8_t update_pending);
#endif
