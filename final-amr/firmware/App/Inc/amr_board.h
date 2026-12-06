#ifndef AMR_BOARD_H
#define AMR_BOARD_H

#include <stdbool.h>
#include <stdint.h>

/* Bench-confirmed wiring, see block4-rtos-navigation/wiring.md. */
#define AMR_LEFT_COUNTS_PER_M 6186.0f
#define AMR_RIGHT_COUNTS_PER_M 6880.0f
#define AMR_LEFT_ENCODER_SIGN (+1)
#define AMR_RIGHT_ENCODER_SIGN (-1)
#define AMR_LEFT_MOTOR_SIGN (+1)
#define AMR_RIGHT_MOTOR_SIGN (-1)
#define AMR_WHEEL_BASE_M 0.160f
#define AMR_MAX_WHEEL_MPS 0.60f
#define AMR_MAX_DUTY_PERMILLE 700
#define AMR_BENCH_HEADING_GAIN 1.8f
#define AMR_BENCH_HEADING_I 1.0f
#define AMR_BENCH_TRIM_RATE (-0.6f)
#define AMR_BENCH_SPEED_MPS 0.25f
#define AMR_BENCH_TURN_RADIUS_M 0.25f
#define AMR_BENCH_TURN_SCALE 1.0f
#define AMR_BENCH_TURN_SPEED_MPS 0.18f
#define AMR_BENCH_TURN_BIAS 0.10f
#define AMR_BENCH_TURN_RATE_GAIN 6.0f
#define AMR_BENCH_TURN_TOL 0.0175f

void amr_vcp_init(void);
void amr_vcp_write(const char *text);
void amr_vcp_printf(const char *format, ...);

/* TIM7 free-running microsecond counter used by the I2C and UART drivers. */
void amr_micros_init(void);

void amr_motor_init(void);
void amr_motor_hold(void);
void amr_motor_raw(int left_duty, int right_duty);
void amr_motor_read(int32_t *left, int32_t *right);
void amr_motor_set(float left_mps, float right_mps, float measured_left, float measured_right);
bool amr_button_down(void);

#endif
