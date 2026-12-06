#include "encoder_core.h"
#include <string.h>

void EncoderCore_Init(EncoderCore *state)
{
    memset(state, 0, sizeof(*state));
}

void EncoderCore_Rising(EncoderCore *state, uint32_t time_us, uint32_t now_ms)
{
    uint32_t period;
    uint32_t high;
    state->rising_edges++;
    if (state->have_rise) {
        /* 无符号差值允许32位时间戳自然回绕；有效周期限制在10秒内。 */
        period = time_us - state->last_rise_us;
        state->period_valid = (uint8_t)(period >= 2u && period <= APP_ENCODER_MAX_PERIOD_US);
        state->period_us = state->period_valid ? period : 0u;
        high = state->last_fall_us - state->last_rise_us;
        state->duty_valid = (uint8_t)(state->period_valid && state->have_fall && high > 0u && high < period);
        state->high_us = state->duty_valid ? high : 0u;
    }
    state->last_rise_us = time_us;
    state->last_edge_ms = now_ms;
    state->have_rise = 1u;
    state->have_fall = 0u;
}

void EncoderCore_Falling(EncoderCore *state, uint32_t time_us)
{
    if (state->have_rise) {
        state->last_fall_us = time_us;
        state->have_fall = 1u;
    }
}

EncoderResult EncoderCore_Calculate(const EncoderCore *state, uint32_t now_ms)
{
    EncoderResult result = {0u,0u,0u,0u,0u,0u,0u};
    uint64_t denominator;
    if (!state->period_valid || !state->period_us ||
        (uint32_t)(now_ms - state->last_edge_ms) > APP_ENCODER_TIMEOUT_MS) return result;
    result.period_valid = 1u;
    result.period_us = state->period_us;
    result.frequency_millihz = (uint32_t)((1000000000ULL + state->period_us/2u) / state->period_us);
    denominator = (uint64_t)APP_ENCODER_EDGES_PER_REV * state->period_us;
    result.rpm_milli = (uint32_t)((60000000000ULL + denominator/2u) / denominator);
    if (state->duty_valid) {
        result.duty_valid = 1u;
        result.high_us = state->high_us;
        result.duty_permille = (uint16_t)(((uint64_t)state->high_us*1000u + state->period_us/2u) / state->period_us);
    }
    return result;
}

uint32_t EncoderCore_MinimumRpmMicro(void)
{
    uint64_t denominator = (uint64_t)APP_ENCODER_EDGES_PER_REV * APP_ENCODER_MAX_PERIOD_US;
    return (uint32_t)((60000000000000ULL + denominator/2u) / denominator);
}

uint32_t EncoderCore_ExtendCapture(uint32_t base, uint16_t capture, uint8_t update_pending)
{
    /* HAL先处理捕获、后处理更新：捕获发生在刚溢出后时补偿尚未计入的65536。
     * 要求IRQ服务延迟小于半个16位周期(32.768ms)，不能暂停调试器后继续相信旧测量。
     */
    if (update_pending && capture < 0x8000u) base += 0x10000u;
    return base + capture;
}
