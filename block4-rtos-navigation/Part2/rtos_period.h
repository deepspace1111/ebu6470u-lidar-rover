#ifndef BLOCK4_RTOS_PERIOD_H
#define BLOCK4_RTOS_PERIOD_H

#include "cmsis_os2.h"

static inline void rtos_wait_period(uint32_t *deadline, uint32_t period)
{
    uint32_t now = osKernelGetTickCount();
    *deadline += period;
    if ((int32_t)(now - *deadline) >= 0)
        *deadline += ((now - *deadline) / period + 1u) * period;
    osDelayUntil(*deadline);
}

#endif
