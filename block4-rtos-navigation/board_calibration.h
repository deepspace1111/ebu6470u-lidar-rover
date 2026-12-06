#ifndef BLOCK4_BOARD_CALIBRATION_H
#define BLOCK4_BOARD_CALIBRATION_H

/* Confirmed by bench commands: a/A moves the right wheel, b/B moves the left. */
#define BLOCK4_LEFT_MOTOR_CHANNEL_A 0 /* B */
#define BLOCK4_LEFT_MOTOR_FORWARD_SIGN (+1)  /* Bench b */
#define BLOCK4_RIGHT_MOTOR_FORWARD_SIGN (-1) /* Bench A */

/* Confirmed harness assignment: left wheel (motor B) on E2, right (motor A) on E1. */
#define BLOCK4_LEFT_ENCODER_CHANNEL  2 /* E2A/E2B, TIM2 */
#define BLOCK4_RIGHT_ENCODER_CHANNEL 1 /* E1A/E1B, TIM8 */

/* Scale the initial counts by 1309/1270 from the first measured T1 run. */
#define BLOCK4_E1_COUNTS_PER_M 6330
#define BLOCK4_E2_COUNTS_PER_M 6310
#define BLOCK4_E1_FORWARD_SIGN (-1)
#define BLOCK4_E2_FORWARD_SIGN (+1)

#endif
