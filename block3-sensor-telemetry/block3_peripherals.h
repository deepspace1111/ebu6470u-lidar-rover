#ifndef BLOCK3_PERIPHERALS_H
#define BLOCK3_PERIPHERALS_H
#include <stdint.h>
#include "telemetry_frame.h"

extern uint32_t imu_samples, imu_faults, imu_missed;
extern volatile uint32_t bt_frames, bt_errors;
extern volatile uint32_t bt_dma_flags, bt_dma_left;
extern uint32_t bt_busy_slots;
void block3_peripherals_init(void);
#ifdef BLOCK3_HAL
void block3_bt_uart_error(void *uart);
extern uint32_t imu_nacks, imu_bus_errors, imu_timeouts, imu_bus_busy;
extern volatile uint32_t bt_dma_errors;
#ifdef BLOCK3_FAULT_TEST
void block3_test_next_imu_fault(unsigned fault);
void block3_test_next_bt_dma_fault(void);
#endif
#endif
void block3_imu_poll(uint32_t now);
int block3_heading(uint32_t now, int16_t *centidegrees);
void block3_bt_send(int16_t heading, int heading_valid,
                    const TelemetryPoint *points, uint8_t count);
#endif
