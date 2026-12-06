#ifndef AMR_LIDAR_H
#define AMR_LIDAR_H

#include "lidar_scan.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t half, full, bytes, valid, scans, bad, gaps, faults, queue_drops, restarts;
    uint32_t max_parse_us;
} AmrLidarStats;

extern volatile AmrLidarStats amr_lidar_stats;

bool amr_lidar_init(void);
bool amr_lidar_start(void);
void amr_lidar_stop(void);

/* Cooperative, never blocks: drains the DMA ring and feeds every parsed point.
 * Restarts the stream automatically when it goes quiet for 1.5 s. */
void amr_lidar_poll(LidarSink sink, void *context);

#endif
