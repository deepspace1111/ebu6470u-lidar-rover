#ifndef BLOCK4_WHEEL_INPUTS_H
#define BLOCK4_WHEEL_INPUTS_H

#include "stm32f4xx.h"

static inline void wheel_counter_init(TIM_TypeDef *tim, uint32_t reload)
{
    tim->CR1 = 0;
    tim->CCER = 0;
    tim->PSC = 0;
    tim->ARR = reload;
    tim->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (6u << 4) | (6u << 12);
    tim->SMCR = 3u;
    tim->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    tim->EGR = TIM_EGR_UG;
    tim->CNT = 0;
    tim->SR = 0;
    tim->CR1 = TIM_CR1_CEN;
}

static inline void wheel_inputs_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;

    GPIOC->PUPDR &= ~((3u << 12) | (3u << 14));
    GPIOC->AFR[0] = (GPIOC->AFR[0] & ~((15u << 24) | (15u << 28))) | (3u << 24) | (3u << 28);
    GPIOC->MODER = (GPIOC->MODER & ~((3u << 12) | (3u << 14))) | (2u << 12) | (2u << 14);
    GPIOA->PUPDR &= ~(3u << 30);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(15u << 28)) | (1u << 28);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 30)) | (2u << 30);
    GPIOB->PUPDR &= ~(3u << 6);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(15u << 12)) | (1u << 12);
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 6)) | (2u << 6);
    wheel_counter_init(TIM8, 0xffffu);
    wheel_counter_init(TIM2, 0xffffffffu);
}

#endif
