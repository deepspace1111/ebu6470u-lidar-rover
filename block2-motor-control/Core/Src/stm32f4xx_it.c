#include "peripherals.h"

/* ES0298 2.1.3: complete buffered writes before exception return. */
void SysTick_Handler(void) { HAL_IncTick(); __DSB(); }
void EXTI1_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1); __DSB(); }
/*pa1*/
void EXTI15_10_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13); __DSB(); }
/*p13*/
void ADC_IRQHandler(void) { HAL_ADC_IRQHandler(&hadc1); __DSB(); }
void TIM3_IRQHandler(void)
{
    Encoder_CheckOvercapture();
    HAL_TIM_IRQHandler(&htim3);
    __DSB();
}
void HAL_GPIO_EXTI_Callback(uint16_t pin) { Buttons_OnExti(pin); }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc->Instance==ADC1) Adc_OnComplete();
}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    if (adc->Instance==ADC1) Adc_OnError();
}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance!=TIM3) return;
    if (timer->Channel==HAL_TIM_ACTIVE_CHANNEL_1) Encoder_OnCapture(TIM_CHANNEL_1);
    else if (timer->Channel==HAL_TIM_ACTIVE_CHANNEL_2) Encoder_OnCapture(TIM_CHANNEL_2);
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance==TIM3) Encoder_OnOverflow();
}
void NMI_Handler(void) { Board_Fatal(90u); }
void HardFault_Handler(void) { Board_Fatal(91u); }
void MemManage_Handler(void) { Board_Fatal(92u); }
void BusFault_Handler(void) { Board_Fatal(93u); }
void UsageFault_Handler(void) { Board_Fatal(94u); }
void SVC_Handler(void) { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void) { }
