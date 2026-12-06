#include "motor_startup.h"
#include "stm32f4xx.h"

/* Also called before the C runtime. Use registers and constants only. */
void block4_motor_hold_low(void)
{
    enum {
        LEFT_PWM = 1u << 6,              /* D12/PA6, BIN1 */
        MOTOR_PINS_B = 0xf0u,            /* BIN2, AIN1, AIN2 and old BIN1 */
        LEFT_MODE = 3u << 12,
        MOTOR_MODES_B = 0xffu << 8
    };

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;

    /* Load both output latches before either port switches to output mode. */
    GPIOA->BSRR = LEFT_PWM << 16;
    GPIOB->BSRR = MOTOR_PINS_B << 16;
    GPIOA->OTYPER &= ~LEFT_PWM;
    GPIOB->OTYPER &= ~MOTOR_PINS_B;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~LEFT_MODE) | (2u << 12);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~MOTOR_MODES_B) | (0xaau << 8);

    GPIOA->MODER = (GPIOA->MODER & ~LEFT_MODE) | (1u << 12);
    GPIOB->MODER = (GPIOB->MODER & ~MOTOR_MODES_B) | (0x55u << 8);
}
