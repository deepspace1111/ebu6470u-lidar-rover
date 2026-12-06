#ifndef BOARD_H
#define BOARD_H
#include "stm32f4xx_hal.h"

void Board_EarlySafe(void);
void Board_ClockInit(void);
uint32_t Board_TimerClockHz(void);
void Board_Fatal(uint32_t code);
static __inline uint32_t Board_Lock(void)
{
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return previous;
}
static __inline void Board_Unlock(uint32_t previous)
{
    __DMB();
    __set_PRIMASK(previous);
}
#endif
