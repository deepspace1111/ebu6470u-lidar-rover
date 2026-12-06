#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* 本工程固定使用 HSI -> PLL -> 84 MHz，不依赖板上外部晶振。 */
#define APP_SYSCLK_HZ             84000000u
#define APP_PWM_HZ                20000u
#define APP_CAPTURE_TICK_HZ       1000000u
#define APP_ENCODER_EDGES_PER_REV 330u
#define APP_ENCODER_MAX_PERIOD_US 10000000u
#define APP_ENCODER_TIMEOUT_MS    10000u
#define APP_ADC_INTERVAL_MS       10u
#define APP_TELEMETRY_INTERVAL_MS 500u
#define APP_BUTTON_DEBOUNCE_MS    25u
#define APP_REVERSAL_COAST_MS     200u
#define APP_ZERO_DEADBAND         20u  /* 0..1000，最低2%视为停止 */

#endif
