#ifndef AMR_SAFETY_H
#define AMR_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#define AMR_FAULT_ESTOP 0x0001u
#define AMR_FAULT_IMU 0x0002u
#define AMR_FAULT_LIDAR 0x0004u
#define AMR_FAULT_MISSION 0x0008u
#define AMR_FAULT_KNOB 0x0010u

void amr_safety_init(void);
void amr_safety_step(uint32_t now);
void amr_safety_health(bool imu_ok, bool lidar_ok, bool mission_fault, bool knob_ok);
uint16_t amr_fault_bits(void);

bool amr_estop_latched(void);
void amr_estop_clear(void);
const char *amr_estop_source(void);
bool amr_estop_ext_present(void);

const char *amr_reset_cause(void);

void amr_wdg_start(void);
void amr_wdg_kick(void);

#endif
