#ifndef TELEMETRY_FRAME_H
#define TELEMETRY_FRAME_H
#include <stdint.h>

#define TELEMETRY_SIZE 30u
#define TELEMETRY_POINTS 5u
#define TELEMETRY_AUX_WORDS 6u

/* Auxiliary words occupy the last three point slots when a tag is present. */

typedef struct { uint16_t angle_q6, distance_q2; } TelemetryPoint;
void telemetry_encode(uint8_t *frame, uint16_t seq, int16_t heading_cdeg,
                      int heading_valid, const TelemetryPoint *points, uint8_t count);
void telemetry_encode_aux(uint8_t *frame, uint16_t seq, int16_t heading_cdeg,
                          int heading_valid, const TelemetryPoint *points, uint8_t count,
                          uint8_t tag, const uint16_t *words);
#endif
