#include <stdint.h>
/* LogicTests仅执行纯软件逻辑，不模拟RCC/ADC/TIM等物理外设。 */
uint32_t SystemCoreClock=16000000u;
void SystemInit(void) { }
void SystemCoreClockUpdate(void) { }
