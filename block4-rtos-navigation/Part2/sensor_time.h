#ifndef BLOCK4_SENSOR_TIME_H
#define BLOCK4_SENSOR_TIME_H

#include "stm32f4xx.h"

/* TIM7 counts microseconds modulo 65536. Instrumented operations are bounded
 * well below one wrap; longer deadlines use kernel or HAL millisecond ticks.
 */
static inline uint16_t sensor_time_us(void) { return (uint16_t)TIM7->CNT; }
static inline uint16_t sensor_elapsed_us(uint16_t start)
{
    return (uint16_t)(sensor_time_us() - start);
}

#endif
