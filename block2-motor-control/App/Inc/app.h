#ifndef APP_H
#define APP_H
#include "control_core.h"

/* Watch中添加g_monitor；所有单位在字段名中写明，避免把缩放整数当成真实RPM。 */
typedef struct {
    uint32_t system_clock_hz;
    uint32_t timer_clock_hz;
    uint32_t capture_tick_hz;
    uint32_t pwm_frequency_hz;
    uint32_t pwm_period_ticks;
    uint32_t pwm_compare_ticks;
    uint32_t direction_requested;
    uint32_t direction_applied;
    uint32_t adc_raw;
    uint32_t adc_filtered;
    uint32_t duty_command_permille;
    uint32_t pwm_high_permille;
    uint32_t startup_inhibit;
    uint32_t adc_samples;
    uint32_t adc_errors;
    uint32_t button_forward_events;
    uint32_t button_reverse_events;
    uint32_t button_forward_idle;
    uint32_t encoder_rising_edges;
    uint32_t encoder_period_us;
    uint32_t encoder_high_us;
    uint32_t encoder_frequency_millihz;
    uint32_t encoder_duty_permille;
    uint32_t encoder_period_valid;
    uint32_t encoder_duty_valid;
    uint32_t output_rpm_milli;
    uint32_t minimum_rpm_micro;
    uint32_t tim3_overflows;
    uint32_t capture_overruns;
    uint32_t swv_dropped_frames;
    uint32_t fault_code;
    uint32_t encoder_pin_level;
    uint32_t encoder_pin_high_samples;
    uint32_t encoder_pin_low_samples;
    uint32_t encoder_selftest_status; /* 0=not run, 1=pass, 2=fail; bypasses GPIO/filter. */
    uint32_t encoder_selftest_edges;
    uint32_t encoder_selftest_period_us;
    uint32_t encoder_selftest_high_us;
    uint32_t encoder_selftest_rpm_milli;
    uint32_t encoder_gpio_mode;
    uint32_t encoder_gpio_af;
    uint32_t encoder_gpio_pull;
    uint32_t encoder_tim3_ccmr1;
    uint32_t encoder_tim3_ccer;
    uint32_t encoder_tim3_dier;
    uint32_t encoder_tim3_psc;
    uint32_t oled_status; /* 0=not initialized, 1=ready, 2=no response. */
} AppMonitor;
extern volatile AppMonitor g_monitor;
void App_Init(void);
void App_Task(void);
#endif
