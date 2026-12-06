#include "lidar_scan.h"
#include <string.h>

static const uint8_t descriptor[] = {0xA5, 0x5A, 5, 0, 0, 0x40, 0x81};

void lidar_scan_reset(LidarScan *s)
{
    memset(s, 0, sizeof(*s));
}

void lidar_scan_gap(LidarScan *s)
{
    if (s->header < sizeof(descriptor)) s->header = 0;
    s->locked = 0;
    s->used = 0;
}

static int decode(const uint8_t *b, LidarPoint *p)
{
    p->angle_q6 = (uint16_t)((uint16_t)b[2] << 7) | (b[1] >> 1);
    p->distance_q2 = (uint16_t)((uint16_t)b[4] << 8) | b[3];
    p->quality = b[0] >> 2;
    p->start = b[0] & 1;
    return ((b[0] & 3) == 1 || (b[0] & 3) == 2)
        && (b[1] & 1) && p->angle_q6 < 23040;
}

static void publish(LidarScan *s, const LidarPoint *p, LidarSink sink, void *context)
{
    ++s->nodes;
    s->scans += p->start;
    if (p->distance_q2 && p->quality) {
        ++s->valid;
        if (sink) sink(p, context);
    }
}

void lidar_scan_feed(LidarScan *s, const uint8_t *bytes, size_t size,
                     LidarSink sink, void *context)
{
    while (size--) {
        uint8_t b = *bytes++;
        LidarPoint candidate[3];
        if (s->header < sizeof(descriptor)) {
            if (b == descriptor[s->header]) ++s->header;
            else s->header = b == descriptor[0];
            if (s->header == sizeof(descriptor)) s->locked = 1;
            continue;
        }
        s->window[s->used++] = b;
        if (s->locked && s->used == 5) {
            if (decode(s->window, candidate)) {
                s->used = 0;
                publish(s, candidate, sink, context);
            } else {
                ++s->bad;
                s->locked = 0;
                memmove(s->window, s->window + 1, --s->used);
            }
        } else if (!s->locked && s->used == sizeof(s->window)) {
            if (decode(s->window, candidate) && decode(s->window + 5, candidate + 1)
                && decode(s->window + 10, candidate + 2)) {
                s->locked = 1;
                s->used = 0;
                for (size_t i = 0; i < 3; ++i) publish(s, candidate + i, sink, context);
            } else {
                memmove(s->window, s->window + 1, --s->used);
            }
        }
    }
}
