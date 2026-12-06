#include "imu_heading.h"
#include "telemetry_frame.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    ImuHeading imu = {0};
    uint8_t sample[14] = {0};
    sample[4] = 0x40;
    sample[13] = 131;
    for (unsigned i = 0; i < 100; ++i)
        assert(!imu_heading_update(&imu, sample, i * 10));
    assert(imu.bias_dps == 1.0f && imu.accel_ms2[2] > 9.80f);
    sample[12] = 5;
    sample[13] = 161; /* 1441 raw = 11 deg/s, minus 1 deg/s bias. */
    for (unsigned i = 100; i < 200; ++i)
        assert(imu_heading_update(&imu, sample, i * 10));
    assert(imu.degrees > 9.99f && imu.degrees < 10.01f);
    sample[8] = 0xff;
    sample[9] = 0x7d;
    assert(!imu_heading_update(&imu, sample, 2200));
    assert(imu.gyro_dps[0] == -1.0f);

    const TelemetryPoint point = {2880, 1200};
    uint8_t frame[TELEMETRY_SIZE];
    telemetry_encode(frame, 65535, -1234, 1, &point, 1);
    for (unsigned i = 0; i < sizeof(frame); ++i) printf("%02x", frame[i]);
    puts("");
    return 0;
}
