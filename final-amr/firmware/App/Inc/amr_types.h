#ifndef AMR_TYPES_H
#define AMR_TYPES_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "amr_config.h"

typedef struct {
    float x;
    float y;
    float theta;
} AmrPose;

typedef struct {
    float angle_rad; /* 0 = robot +x, counter-clockwise positive */
    float range_m;
} AmrScanPoint;

typedef struct {
    float x[AMR_PATH_MAX];
    float y[AMR_PATH_MAX];
    uint16_t count;
} AmrPath;

typedef struct {
    float v;
    float w;
} AmrCmd;

typedef struct {
    float x;
    float y;
    float theta;
} AmrDelta;

static inline float amr_clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float amr_wrap_pi(float a)
{
    while (a > 3.14159265f) {
        a -= 6.28318531f;
    }
    while (a < -3.14159265f) {
        a += 6.28318531f;
    }
    return a;
}

static inline float amr_absf(float v)
{
    return v < 0.0f ? -v : v;
}

static inline float amr_hypotf(float x, float y)
{
    return sqrtf(x * x + y * y);
}

#endif
