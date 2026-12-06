#include "imu_heading.h"

static int signed_be(const uint8_t *data)
{
    unsigned value = ((unsigned)data[0] << 8) | data[1];
    return value < 32768u ? (int)value : (int)value - 65536;
}

int imu_heading_update(ImuHeading *imu, const uint8_t data[14], uint32_t now)
{
    for (unsigned i = 0; i < 3; ++i) {
        imu->accel_ms2[i] = signed_be(data + 2 * i) * (9.80665f / 16384.0f);
        imu->gyro_dps[i] = signed_be(data + 8 + 2 * i) / 131.0f;
    }
    uint32_t elapsed = now - imu->previous_ms;
    imu->previous_ms = now;
    if (imu->calibration_samples < 100) {
        imu->bias_sum += imu->gyro_dps[2];
        if (++imu->calibration_samples == 100) imu->bias_dps = imu->bias_sum / 100;
        return 0;
    }
    if (elapsed > 100) return 0;
    imu->degrees += (imu->gyro_dps[2] - imu->bias_dps) * (elapsed / 1000.0f);
    if (imu->degrees >= 180.0f) imu->degrees -= 360.0f;
    if (imu->degrees < -180.0f) imu->degrees += 360.0f;
    return 1;
}
