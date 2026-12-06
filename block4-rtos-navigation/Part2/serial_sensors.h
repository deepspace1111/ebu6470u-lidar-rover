#ifndef BLOCK4_SERIAL_SENSORS_H
#define BLOCK4_SERIAL_SENSORS_H

#include "lidar_scan.h"
#include "telemetry_frame.h"
#include <stdbool.h>

typedef struct {
    uint32_t half, full, queue_drops, gaps, faults;
    uint32_t bytes, scans, valid, bad;
    uint32_t max_latency_us, max_parse_us;
} LidarStats;

typedef struct { uint32_t frames, busy, faults; } BluetoothStats;

extern volatile LidarStats lidar_stats;
extern volatile BluetoothStats bluetooth_stats;

bool serial_sensors_init(void);
void bluetooth_rx_enable(void);
void lidar_receive(LidarSink sink, void (*publish)(void), void (*clear)(void));
enum { BT_NAV_SIM = 0x10, BT_HEALTH = 0x20, BT_NAV_REAL = 0x30 };
void bluetooth_send(int16_t heading, int valid, const TelemetryPoint *points, uint8_t count,
                    uint8_t tag, const uint16_t *words);

#endif
