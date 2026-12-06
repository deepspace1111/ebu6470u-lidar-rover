#ifndef PERIPHERALS_H
#define PERIPHERALS_H
#include "board.h"
#include "control_core.h"
#include "encoder_core.h"

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern ADC_HandleTypeDef hadc1;
void Pwm_Init(void);
uint32_t Pwm_PeriodTicks(void);
void Pwm_Apply(const DrivePlan *plan);
void Pwm_EmergencyStop(void);
void Buttons_Init(void);
uint8_t Buttons_Task(uint32_t now); /* bit0=前进，bit1=后退 */
void Buttons_OnExti(uint16_t pin);
uint8_t Buttons_ForwardIdle(void);
void Adc_Init(void);
void Adc_Task(uint32_t now);
void Adc_OnComplete(void);
void Adc_OnError(void);
uint8_t Adc_Snapshot(uint16_t *raw, uint32_t *samples, uint32_t *errors, uint32_t *last_sample_ms);
void Encoder_Init(void);
uint32_t Encoder_SelfTest(EncoderResult *result, uint32_t *edges);
void Encoder_OnCapture(uint32_t channel);
void Encoder_OnOverflow(void);
void Encoder_Snapshot(EncoderCore *snapshot, uint32_t *overflows, uint32_t *overruns);
void Encoder_CheckOvercapture(void);
uint8_t Oled_Init(void);
void Oled_Task(uint32_t now, uint32_t direction, uint32_t duty_permille,
               uint32_t rpm_milli, uint32_t encoder_valid, uint32_t fault_code);
#endif
