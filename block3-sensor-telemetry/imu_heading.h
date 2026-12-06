#ifndef IMU_HEADING_H
#define IMU_HEADING_H
#include <stdint.h>

typedef struct {
    float accel_ms2[3], gyro_dps[3];
    float bias_sum, bias_dps, degrees;
    uint32_t previous_ms;
    unsigned calibration_samples;
} ImuHeading;

/* Returns 1 once calibrated and receiving fresh samples. */
int imu_heading_update(ImuHeading *imu, const uint8_t data[14], uint32_t now);
#endif
