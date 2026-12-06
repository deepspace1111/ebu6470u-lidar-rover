#ifndef LIDAR_SCAN_H
#define LIDAR_SCAN_H
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint16_t angle_q6, distance_q2;
    uint8_t quality, start;
} LidarPoint;

typedef struct {
    uint8_t header, locked, used, window[15];
    uint32_t nodes, valid, scans, bad;
} LidarScan;

typedef void (*LidarSink)(const LidarPoint *, void *);
void lidar_scan_reset(LidarScan *s);
void lidar_scan_gap(LidarScan *s);
void lidar_scan_feed(LidarScan *s, const uint8_t *bytes, size_t size,
                     LidarSink sink, void *context);
#endif
