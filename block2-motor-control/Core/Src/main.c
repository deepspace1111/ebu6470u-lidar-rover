#include "board.h"
#include "peripherals.h"
#include "app.h"
#include "telemetry.h"

int main(void)
{
    HAL_Init();
    Board_EarlySafe();
    Board_ClockInit();
    Buttons_Init();
    Adc_Init();
    Pwm_Init();
    Encoder_Init();
    Telemetry_Init();
    App_Init();


	while (1) {
        App_Task();
        __WFI(); /* SysTick每毫秒唤醒；EXTI、ADC、捕获中断也可唤醒。 */
    }
}

/*
 
*/
