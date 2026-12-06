#include "dwa.h"

#include <math.h>

#define DWA_STEPS 22
#define DWA_DT 0.05f
#define DWA_V_COUNT 4
#define DWA_W_COUNT 7
#define DWA_MIN_CLEAR_CM 14

static const float v_table[DWA_V_COUNT] = { 0.0f, 0.16f, 0.32f, 0.48f };
static const float w_table[DWA_W_COUNT] = { -2.0f, -1.3f, -0.65f, 0.0f, 0.65f, 1.3f, 2.0f };

static float wrap_to(float a)
{
    return amr_wrap_pi(a);
}

AmrDwaResult amr_dwa_compute(const AmrMap *map, const AmrPose *pose,
                             float v_current, float w_current,
                             float target_x, float target_y)
{
    AmrDwaResult best;
    best.valid = false;
    best.cmd.v = 0.0f;
    best.cmd.w = 0.0f;
    best.clearance_m = 0.0f;

    float dx = target_x - pose->x;
    float dy = target_y - pose->y;
    float dist0 = amr_hypotf(dx, dy);
    float target_bearing = atan2f(dy, dx);

    float score_best = -1.0f;

    for (int vi = 0; vi < DWA_V_COUNT; ++vi) {
        float v = v_table[vi];
        if (v > AMR_V_MAX) {
            v = AMR_V_MAX;
        }
        if (v > v_current + AMR_A_MAX * 0.20f) {
            continue;
        }
        if (v < v_current - AMR_A_MAX * 0.20f) {
            continue;
        }

        for (int wi = 0; wi < DWA_W_COUNT; ++wi) {
            float w = w_table[wi];
            if (w > AMR_W_MAX || w < -AMR_W_MAX) {
                continue;
            }
            if (w > w_current + AMR_ALPHA_MAX * 0.20f) {
                continue;
            }
            if (w < w_current - AMR_ALPHA_MAX * 0.20f) {
                continue;
            }

            float x = pose->x;
            float y = pose->y;
            float th = pose->theta;
            float min_clear = 200.0f;
            bool hit = false;

            for (int s = 0; s < DWA_STEPS; ++s) {
                x += v * cosf(th) * DWA_DT;
                y += v * sinf(th) * DWA_DT;
                th = wrap_to(th + w * DWA_DT);

                uint8_t d = amr_map_xy_dist(map, x, y);
                if (v > 0.0f && d < DWA_MIN_CLEAR_CM) {
                    hit = true;
                    break;
                }
                if ((float)d < min_clear) {
                    min_clear = (float)d;
                }
            }

            if (hit) {
                continue;
            }

            float dxe = target_x - x;
            float dye = target_y - y;
            float dist1 = amr_hypotf(dxe, dye);
            float progress = dist0 - dist1;

            float err = amr_absf(wrap_to(target_bearing - th));
            float heading = 1.0f - err / 3.14159265f;

            float clearance = min_clear / 60.0f;
            if (clearance > 1.0f) {
                clearance = 1.0f;
            }

            float speed = v / AMR_V_MAX;

            float score = 3.0f * progress + 2.2f * heading + 1.4f * clearance + 0.6f * speed;
            if (v == 0.0f && progress <= 0.01f) {
                score -= 0.8f;
            }

            if (score > score_best) {
                score_best = score;
                best.cmd.v = v;
                best.cmd.w = w;
                best.clearance_m = min_clear / 100.0f;
                best.valid = true;
            }
        }
    }

    if (best.valid && best.cmd.v < 0.01f && amr_absf(best.cmd.w) < 0.10f && dist0 > 0.15f) {
        float err = wrap_to(target_bearing - pose->theta);
        best.cmd.v = 0.0f;
        best.cmd.w = amr_clampf(1.5f * err, -1.2f, 1.2f);
    }

    if (!best.valid) {
        /* Nothing is safe: rotate in place towards the target, do not translate. */
        float err = wrap_to(target_bearing - pose->theta);
        best.cmd.v = 0.0f;
        best.cmd.w = amr_clampf(2.0f * err, -1.4f, 1.4f);
        best.valid = true;
        best.clearance_m = 0.0f;
    }
    return best;
}
