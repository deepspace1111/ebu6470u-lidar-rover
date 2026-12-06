#include "telemetry_frame.h"
#include <string.h>

static void put16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
}

void telemetry_encode_aux(uint8_t *frame, uint16_t seq, int16_t heading_cdeg,
                          int heading_valid, const TelemetryPoint *points, uint8_t count,
                          uint8_t tag, const uint16_t *words)
{
    const uint8_t limit = tag ? 2u : TELEMETRY_POINTS;
    memset(frame, 0, TELEMETRY_SIZE);
    frame[0] = 0xB3;
    frame[1] = 0x5A;
    put16(frame + 2, seq);
    put16(frame + 4, (uint16_t)heading_cdeg);
    frame[6] = (heading_valid ? 1u : 0u) | tag;
    frame[7] = count > limit ? limit : count;
    for (unsigned i = 0; i < frame[7]; ++i) {
        put16(frame + 8 + 4 * i, points[i].angle_q6);
        put16(frame + 10 + 4 * i, points[i].distance_q2);
    }
    if (tag) {
        for (unsigned i = 0; i < TELEMETRY_AUX_WORDS; ++i)
            put16(frame + 16 + 2 * i, words[i]);
    }
    uint16_t crc = 0xffffu;
    for (unsigned i = 0; i < TELEMETRY_SIZE - 2; ++i) {
        crc ^= (uint16_t)frame[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    put16(frame + TELEMETRY_SIZE - 2, crc);
}

void telemetry_encode(uint8_t *frame, uint16_t seq, int16_t heading_cdeg,
                      int heading_valid, const TelemetryPoint *points, uint8_t count)
{
    telemetry_encode_aux(frame, seq, heading_cdeg, heading_valid, points, count, 0, NULL);
}
