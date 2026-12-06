#include "drive_control.h"
#include "../board_calibration.h"
#include "../wheel_inputs.h"

enum { PWM_TICKS = 800, PWM_PIN = 6 };
static uint16_t last_e1;
static uint32_t last_e2;
static int left_sign, right_sign;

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

void drive_hardware_init(void)
{
    wheel_inputs_init();
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    /* Select TIM3_CH1 for PA6 and TIM4_CH1 for PB6 while they remain GPIO low. */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15u << 24)) | (2u << 24);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(15u << 24)) | (2u << 24);
    GPIOC->MODER &= ~(3u << 26);
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3u << 26)) | (1u << 26);
    pwm_init(TIM3);
    pwm_init(TIM4);
}

bool drive_button_down(void)
{
    return (GPIOC->IDR & (1u << 13)) == 0;
}

void drive_read_wheels(int32_t *e1, int32_t *e2)
{
    uint16_t right = (uint16_t)TIM8->CNT;
    uint32_t left = TIM2->CNT;
    uint16_t diff1 = (uint16_t)(right - last_e1);
    uint32_t diff2 = left - last_e2;
    *e1 = diff1 <= 0x7fffu ? (int32_t)diff1 : (int32_t)diff1 - 65536;
    *e2 = diff2 <= INT32_MAX ? (int32_t)diff2 : -1 - (int32_t)(UINT32_MAX - diff2);
    last_e1 = right;
    last_e2 = left;
}

static void apply_wheel(TIM_TypeDef *timer, GPIO_TypeDef *pwm_port, unsigned dir_pin,
                        int duty, int *previous_sign)
{
    const unsigned mode_shift = 2 * PWM_PIN;
    int sign = (duty > 0) - (duty < 0);
    if (sign == 0 || (*previous_sign && *previous_sign != sign)) {
        pwm_port->MODER = (pwm_port->MODER & ~(3u << mode_shift)) | (1u << mode_shift);
        GPIOB->BSRR = 1u << (dir_pin + 16u);
        timer->CCR1 = 0;
        *previous_sign = 0;
        return;
    }

    /* With IN2 high, the low portion on IN1 supplies reverse torque. */
    unsigned active = (unsigned)(duty * sign) * PWM_TICKS / 1000u;
    timer->CCR1 = sign > 0 ? active : PWM_TICKS - active;
    if (*previous_sign == 0) {
        timer->EGR = TIM_EGR_UG;
        GPIOB->BSRR = 1u << (sign > 0 ? dir_pin + 16u : dir_pin);
        pwm_port->MODER = (pwm_port->MODER & ~(3u << mode_shift)) | (2u << mode_shift);
    }
    *previous_sign = sign;
}

void drive_outputs(DriveDuty duty)
{
    apply_wheel(TIM3, GPIOA, 5, duty.left * BLOCK4_LEFT_MOTOR_FORWARD_SIGN, &left_sign);
    apply_wheel(TIM4, GPIOB, 7, duty.right * BLOCK4_RIGHT_MOTOR_FORWARD_SIGN, &right_sign);
}
