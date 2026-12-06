#include "amr_board.h"
#include "amr_bt.h"

#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"
#include "wheel_inputs.h"

#include <stdarg.h>
#include <stddef.h>

enum {
    CORE_HZ = 16000000,
    VCP_BAUD = 115200,
    PWM_TICKS = 800,
    PWM_PIN = 6
};

static int left_sign, right_sign;
static uint16_t last_right;
static uint32_t last_left;
static float left_trim, right_trim;
static int left_prev_sign, right_prev_sign;

static char *put_text(char *out, char *end, const char *text)
{
    while (*text && out < end) *out++ = *text++;
    return out;
}

static char *put_unsigned(char *out, char *end, uint32_t value)
{
    char digits[11];
    int count = 0;
    do {
        digits[count++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value && count < 10);
    while (count && out < end) *out++ = digits[--count];
    return out;
}

static char *put_signed(char *out, char *end, int32_t value)
{
    if (value < 0) {
        if (out < end) *out++ = '-';
        return put_unsigned(out, end, (uint32_t)(-(value + 1)) + 1u);
    }
    return put_unsigned(out, end, (uint32_t)value);
}

static char *put_hex(char *out, char *end, uint32_t value, unsigned digits)
{
    static const char hex[] = "0123456789ABCDEF";
    for (int shift = (int)(digits ? digits - 1 : 7) * 4; shift >= 0; shift -= 4) {
        if (out < end) *out++ = hex[(value >> shift) & 0xFu];
    }
    return out;
}

static char *put_fixed(char *out, char *end, float value, unsigned decimals)
{
    int32_t scale = 1;
    for (unsigned i = 0; i < decimals; ++i) scale *= 10;
    float scaled = value * (float)scale;
    int32_t fixed = (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
    uint32_t magnitude = fixed < 0 ? (uint32_t)(-fixed) : (uint32_t)fixed;
    if (fixed < 0 && out < end) *out++ = '-';
    out = put_unsigned(out, end, magnitude / (uint32_t)scale);
    if (decimals) {
        if (out < end) *out++ = '.';
        uint32_t fraction = magnitude % (uint32_t)scale;
        for (int32_t divisor = scale / 10; divisor > 0; divisor /= 10) {
            if (out < end) *out++ = (char)('0' + fraction / (uint32_t)divisor);
            fraction %= (uint32_t)divisor;
        }
    }
    return out;
}

void amr_vcp_printf(const char *format, ...)
{
    char line[320];
    char *out = line;
    char *end = line + sizeof line - 1;
    va_list args;
    va_start(args, format);
    while (*format) {
        if (*format != '%') {
            if (out < end) *out++ = *format;
            ++format;
            continue;
        }
        ++format;
        unsigned width = 0;
        while (*format >= '0' && *format <= '9') {
            width = width * 10u + (unsigned)(*format - '0');
            ++format;
        }
        if (*format == '.') {
            ++format;
            while (*format >= '0' && *format <= '9') ++format;
        }
        bool wide = false;
        if (*format == 'l') { wide = true; ++format; }
        switch (*format) {
        case 'd':
            out = wide ? put_signed(out, end, va_arg(args, long))
                       : put_signed(out, end, va_arg(args, int));
            break;
        case 'u':
            out = wide ? put_unsigned(out, end, va_arg(args, unsigned long))
                       : put_unsigned(out, end, va_arg(args, unsigned));
            break;
        case 's':
            out = put_text(out, end, va_arg(args, const char *));
            break;
        case 'f': {
            double value = va_arg(args, double);
            out = put_fixed(out, end, (float)value, 2);
            break;
        }
        case 'x':
            out = put_hex(out, end, va_arg(args, unsigned), width ? width : 8u);
            break;
        case '%':
            if (out < end) *out++ = '%';
            break;
        default:
            if (out < end) *out++ = '%';
            if (out < end) *out++ = *format;
            break;
        }
        ++format;
    }
    va_end(args);
    *out = '\0';
    amr_vcp_write(line);
}

void amr_vcp_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15u << 8)) | (7u << 8);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 4)) | (2u << 4);
    USART2->BRR = (CORE_HZ + VCP_BAUD / 2u) / VCP_BAUD;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
}

void amr_vcp_write(const char *text)
{
    const char *start = text;

    while (*text) {
        while (!(USART2->SR & USART_SR_TXE)) { __NOP(); }
        USART2->DR = (uint8_t)*text++;
    }
    if (amr_bt_mirror()) amr_bt_write_async(start);
}

void amr_micros_init(void)
{
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->PSC = CORE_HZ / 1000000u - 1u;
    TIM7->ARR = 0xFFFFu;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->CR1 = TIM_CR1_CEN;
}

static void pwm_init(TIM_TypeDef *timer)
{
    timer->PSC = 0;
    timer->ARR = PWM_TICKS - 1;
    timer->CCR1 = 0;
    timer->CCMR1 = (6u << 4) | TIM_CCMR1_OC1PE;
    timer->CCER = TIM_CCER_CC1E;
    timer->EGR = TIM_EGR_UG;
    timer->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void amr_motor_init(void)
{
    wheel_inputs_init();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15u << 24)) | (2u << 24);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(15u << 24)) | (2u << 24);
    /* User button on PC13, active low, pulled up. */
    GPIOC->MODER &= ~(3u << 26);
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3u << 26)) | (1u << 26);
    pwm_init(TIM3);
    pwm_init(TIM4);
    last_right = (uint16_t)TIM8->CNT;
    last_left = TIM2->CNT;
}

static void apply_wheel(TIM_TypeDef *timer, GPIO_TypeDef *port, unsigned dir_pin,
                        int duty, int *previous_sign)
{
    const unsigned mode_shift = 2 * PWM_PIN;
    int sign = (duty > 0) - (duty < 0);
    if (sign == 0 || (*previous_sign && *previous_sign != sign)) {
        port->MODER = (port->MODER & ~(3u << mode_shift)) | (1u << mode_shift);
        GPIOB->BSRR = 1u << (dir_pin + 16u);
        timer->CCR1 = 0;
        *previous_sign = 0;
        return;
    }

    unsigned active = (unsigned)(duty * sign) * PWM_TICKS / 1000u;
    timer->CCR1 = sign > 0 ? active : PWM_TICKS - active;
    if (*previous_sign == 0) {
        timer->EGR = TIM_EGR_UG;
        GPIOB->BSRR = 1u << (sign > 0 ? dir_pin + 16u : dir_pin);
        port->MODER = (port->MODER & ~(3u << mode_shift)) | (2u << mode_shift);
    }
    *previous_sign = sign;
}

void amr_motor_set(float left_mps, float right_mps, float measured_left, float measured_right)
{
    float request[2] = { left_mps, right_mps };
    float measured[2] = { measured_left * 1000.0f, measured_right * 1000.0f };
    float *trim[2] = { &left_trim, &right_trim };
    int *prev[2] = { &left_prev_sign, &right_prev_sign };
    int duty[2];
    int i;

    for (i = 0; i < 2; ++i) {
        float target = request[i] * 1000.0f;
        int sign = (target > 0.0f) - (target < 0.0f);
        float speed_request = (target < 0.0f) ? -target : target;
        float error, candidate, output;

        if (speed_request < 7.0f) sign = 0;
        if (sign != *prev[i]) *trim[i] = 0.0f;
        *prev[i] = sign;
        if (sign == 0) {
            duty[i] = 0;
            continue;
        }
        error = speed_request - (float)sign * measured[i];
        candidate = *trim[i] + 0.12f * error;
        if (candidate > 220.0f) candidate = 220.0f;
        if (candidate < -220.0f) candidate = -220.0f;
        output = 300.0f + 2.0f * error + candidate;
        if (output < 0.0f) output = 0.0f;
        if (output > (float)AMR_MAX_DUTY_PERMILLE) output = (float)AMR_MAX_DUTY_PERMILLE;
        if (error < 0.0f || output < (float)AMR_MAX_DUTY_PERMILLE) *trim[i] = candidate;
        duty[i] = sign * (int)output;
    }
    apply_wheel(TIM3, GPIOA, 5, duty[0] * AMR_LEFT_MOTOR_SIGN, &left_sign);
    apply_wheel(TIM4, GPIOB, 7, duty[1] * AMR_RIGHT_MOTOR_SIGN, &right_sign);
}

void amr_motor_read(int32_t *left, int32_t *right)
{
    uint16_t right_now = (uint16_t)TIM8->CNT;
    uint32_t left_now = TIM2->CNT;
    uint16_t dr = (uint16_t)(right_now - last_right);
    uint32_t dl = left_now - last_left;
    last_right = right_now;
    last_left = left_now;
    *left = (dl <= 0x7fffffffu) ? (int32_t)dl : -1 - (int32_t)(UINT32_MAX - dl);
    *right = (dr <= 0x7fffu) ? (int32_t)dr : (int32_t)dr - 65536;
    *left *= AMR_LEFT_ENCODER_SIGN;
    *right *= AMR_RIGHT_ENCODER_SIGN;
}

void amr_motor_hold(void)
{
    apply_wheel(TIM3, GPIOA, 5, 0, &left_sign);
    apply_wheel(TIM4, GPIOB, 7, 0, &right_sign);
    left_trim = right_trim = 0.0f;
    left_prev_sign = right_prev_sign = 0;
}

void amr_motor_raw(int left_duty, int right_duty)
{
    if (left_duty > AMR_MAX_DUTY_PERMILLE) left_duty = AMR_MAX_DUTY_PERMILLE;
    if (left_duty < -AMR_MAX_DUTY_PERMILLE) left_duty = -AMR_MAX_DUTY_PERMILLE;
    if (right_duty > AMR_MAX_DUTY_PERMILLE) right_duty = AMR_MAX_DUTY_PERMILLE;
    if (right_duty < -AMR_MAX_DUTY_PERMILLE) right_duty = -AMR_MAX_DUTY_PERMILLE;
    apply_wheel(TIM3, GPIOA, 5, left_duty, &left_sign);
    apply_wheel(TIM4, GPIOB, 7, right_duty, &right_sign);
}

bool amr_button_down(void)
{
    return (GPIOC->IDR & (1u << 13)) == 0;
}
