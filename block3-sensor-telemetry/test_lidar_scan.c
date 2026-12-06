#include "lidar_scan.h"
#include <assert.h>
#include <stdio.h>

static const uint8_t example[] = {
    0xA5,0x5A,5,0,0,0x40,0x81, 0x49,0x81,0x16,0xB0,4,
    0x52,0x41,0x17,0xE0,4, 0x5A,1,0x18,0x14,5
};
static void verify_point(const LidarPoint *p, void *context)
{
    static const unsigned angles[] = {2880, 2976, 3072};
    static const unsigned distances[] = {1200, 1248, 1300};
    unsigned *count = context;
    unsigned i = (*count)++ % 3;
    assert(p->angle_q6 == angles[i] && p->distance_q2 == distances[i]);
    assert(p->quality == 18 + 2 * i && p->start == (i == 0));
}

int main(void)
{
    LidarScan s;
    unsigned count;
    for (size_t i = 0; i <= sizeof(example); ++i) {
        lidar_scan_reset(&s);
        count = 0;
        lidar_scan_feed(&s, example, i, verify_point, &count);
        lidar_scan_feed(&s, example + i, sizeof(example) - i, verify_point, &count);
        assert(count == 3 && s.scans == 1 && s.bad == 0);
    }
    lidar_scan_reset(&s);
    count = 0;
    for (size_t i = 0; i < sizeof(example); ++i)
        lidar_scan_feed(&s, example + i, 1, verify_point, &count);
    assert(count == 3);
    lidar_scan_reset(&s);
    count = 0;
    lidar_scan_feed(&s, example, 7, NULL, NULL);
    for (unsigned i = 0; i < 10000; ++i)
        lidar_scan_feed(&s, example + 7, 15, verify_point, &count);
    assert(count == 30000 && s.nodes == 30000 && s.scans == 10000);

    lidar_scan_reset(&s);
    count = 0;
    lidar_scan_feed(&s, example, 9, NULL, NULL);
    lidar_scan_gap(&s);
    const uint8_t noise[] = {0, 0};
    lidar_scan_feed(&s, noise, sizeof(noise), NULL, NULL);
    lidar_scan_feed(&s, example + 7, 10, verify_point, &count);
    assert(count == 0);
    lidar_scan_feed(&s, example + 17, 5, verify_point, &count);
    assert(count == 3);

    lidar_scan_reset(&s);
    lidar_scan_feed(&s, example, 7, NULL, NULL);
    const uint8_t zero[] = {0x49, 0x81, 0x16, 0, 0};
    lidar_scan_feed(&s, zero, 5, NULL, NULL);
    assert(s.nodes == 1 && s.valid == 0);
    const uint8_t invalid[] = {0, 0, 0, 0, 0};
    lidar_scan_feed(&s, invalid, 5, NULL, NULL);
    count = 0;
    lidar_scan_feed(&s, example + 7, 15, verify_point, &count);
    assert(count == 3 && s.bad == 1);
    puts("PASS: all split points, byte-by-byte, 30000 points, gap recovery, invalid and zero-distance records");
    return 0;
}
