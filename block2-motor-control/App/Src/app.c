#include "app.h"
#include "peripherals.h"
#include "telemetry.h"
#include <string.h>

volatile AppMonitor g_monitor;
static MotorControl motor;
static uint32_t filtered_q8;
static uint32_t processed_samples;
static uint8_t zero_seen;

/*events=Buttons_Task 77*/

void App_Init(void)
{
    AppMonitor initial;
    EncoderResult selftest;
    uint32_t selftest_edges;
    memset(&initial,0,sizeof(initial));
    initial.system_clock_hz=SystemCoreClock;
    initial.timer_clock_hz=Board_TimerClockHz();
    initial.capture_tick_hz=APP_CAPTURE_TICK_HZ;
    initial.pwm_frequency_hz=APP_PWM_HZ;
    initial.pwm_period_ticks=Pwm_PeriodTicks();
    initial.minimum_rpm_micro=EncoderCore_MinimumRpmMicro();
    initial.button_forward_idle=Buttons_ForwardIdle();
    initial.startup_inhibit=1u;
    g_monitor=initial;
    MotorControl_Init(&motor);
    g_monitor.encoder_gpio_mode=(GPIOA->MODER >> 14u) & 3u;
    g_monitor.encoder_gpio_af=(GPIOA->AFR[0] >> 28u) & 15u;
    g_monitor.encoder_gpio_pull=(GPIOA->PUPDR >> 14u) & 3u;
    g_monitor.encoder_tim3_ccmr1=htim3.Instance->CCMR1;
    g_monitor.encoder_tim3_ccer=htim3.Instance->CCER;
    g_monitor.encoder_tim3_dier=htim3.Instance->DIER;
    g_monitor.encoder_tim3_psc=htim3.Instance->PSC;
    g_monitor.encoder_selftest_status=Encoder_SelfTest(&selftest,&selftest_edges);
    g_monitor.encoder_selftest_edges=selftest_edges;
    g_monitor.encoder_selftest_period_us=selftest.period_us;
    g_monitor.encoder_selftest_high_us=selftest.high_us;
    g_monitor.encoder_selftest_rpm_milli=selftest.rpm_milli;
    g_monitor.oled_status=Oled_Init() ? 1u : 2u;
}

void App_Task(void)
{
    uint32_t now=HAL_GetTick();
    uint32_t samples,errors,last_sample;
    uint32_t overflows,overruns;
    uint16_t raw;
    uint16_t duty;
    uint8_t ready;
    uint8_t events=Buttons_Task(now);
    uint8_t permit;
    EncoderCore snapshot;
    EncoderResult measured;
    MotorDirection applied;
    DrivePlan plan;

    Adc_Task(now);
    ready=Adc_Snapshot(&raw,&samples,&errors,&last_sample);
    /* ADC中断可能发生在本次任务开始之后，读取新的now避免无符号年龄下溢。 */
    now=HAL_GetTick();
    if (ready && samples!=processed_samples) {
        if (!processed_samples) filtered_q8=(uint32_t)raw*256u;
        else filtered_q8=(filtered_q8*7u+(uint32_t)raw*256u)/8u;
        processed_samples=samples;
    }
    g_monitor.adc_raw=raw;
    g_monitor.adc_filtered=filtered_q8/256u;
    g_monitor.adc_samples=samples;
    g_monitor.adc_errors=errors;
    duty=Control_AdcToPermille(g_monitor.adc_filtered);

    /* 上电先把旋钮归零，再按方向按钮。避免上电时旋钮高位意外启动。 */
    if (ready && duty==0u) zero_seen=1u;
    if (!zero_seen) MotorControl_Request(&motor,MOTOR_STOP);
    else if (events==3u) MotorControl_Request(&motor,MOTOR_STOP);
    else if (events==1u) { MotorControl_Request(&motor,MOTOR_FORWARD); g_monitor.button_forward_events++; }
    else if (events==2u) { MotorControl_Request(&motor,MOTOR_REVERSE); g_monitor.button_reverse_events++; }
    if (errors || (ready && (uint32_t)(now-last_sample)>100u) || (!ready && now>1000u)) {
        g_monitor.fault_code=40u; /* ADC错误/超时锁定停机，检查后复位。 */
    }
    permit=(uint8_t)(ready && zero_seen && g_monitor.fault_code==0u);
    applied=MotorControl_Update(&motor,now,duty,permit);
    plan=Control_MakeDrivePlan(applied,duty,Pwm_PeriodTicks());
    Pwm_Apply(&plan);
    g_monitor.direction_requested=(uint32_t)motor.requested;
    g_monitor.direction_applied=(uint32_t)plan.direction;
    g_monitor.duty_command_permille=duty;
    g_monitor.pwm_compare_ticks=plan.compare_ticks;
    g_monitor.pwm_high_permille=plan.compare_ticks*1000u/Pwm_PeriodTicks();
    g_monitor.startup_inhibit=(uint32_t)!zero_seen;

    /* Raw GPIO samples bypass capture filtering; sample counts are not pulse counts. */
    g_monitor.encoder_pin_level=(uint32_t)(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_7)==GPIO_PIN_SET);
    if (g_monitor.encoder_pin_level) g_monitor.encoder_pin_high_samples++;
    else g_monitor.encoder_pin_low_samples++;

    Encoder_Snapshot(&snapshot,&overflows,&overruns);
    measured=EncoderCore_Calculate(&snapshot,HAL_GetTick());
    g_monitor.encoder_rising_edges=snapshot.rising_edges;
    g_monitor.tim3_overflows=overflows;
    g_monitor.capture_overruns=overruns;
    g_monitor.encoder_period_us=measured.period_us;
    g_monitor.encoder_high_us=measured.high_us;
    g_monitor.encoder_frequency_millihz=measured.frequency_millihz;
    g_monitor.encoder_duty_permille=measured.duty_permille;
    g_monitor.encoder_period_valid=measured.period_valid;
    g_monitor.encoder_duty_valid=measured.duty_valid;
    g_monitor.output_rpm_milli=measured.rpm_milli;
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,applied==MOTOR_STOP ? GPIO_PIN_RESET : GPIO_PIN_SET);
    Oled_Task(now,g_monitor.direction_applied,g_monitor.duty_command_permille,
              g_monitor.output_rpm_milli,g_monitor.encoder_period_valid,g_monitor.fault_code);
    Telemetry_Task(now);
}
