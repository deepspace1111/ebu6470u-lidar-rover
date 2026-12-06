#include "ogm.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MAP_N (AMR_MAP_W * AMR_MAP_H)
#define FAR_CM 254
#define OCC_CM 255

static int idx_of(int cx, int cy)
{
    return cy * AMR_MAP_W + cx;
}

bool amr_map_inside(int cx, int cy)
{
    return cx >= 0 && cx < AMR_MAP_W && cy >= 0 && cy < AMR_MAP_H;
}

bool amr_map_xy_to_cell(float x, float y, int *cx, int *cy)
{
    int ix = (int)floorf((x - AMR_MAP_OX) / AMR_MAP_RES);
    int iy = (int)floorf((y - AMR_MAP_OY) / AMR_MAP_RES);
    if (!amr_map_inside(ix, iy)) {
        return false;
    }
    *cx = ix;
    *cy = iy;
    return true;
}

void amr_map_cell_to_xy(int cx, int cy, float *x, float *y)
{
    *x = AMR_MAP_OX + ((float)cx + 0.5f) * AMR_MAP_RES;
    *y = AMR_MAP_OY + ((float)cy + 0.5f) * AMR_MAP_RES;
}

void amr_map_reset(AmrMap *map)
{
    memset(map->lo, 0, sizeof(map->lo));
    memset(map->dist, FAR_CM, sizeof(map->dist));
    map->revision = 1;
}

static void log_odds_add(int8_t *cell, int delta)
{
    int v = (int)*cell + delta;
    if (v > AMR_LO_MAX) {
        v = AMR_LO_MAX;
    }
    if (v < AMR_LO_MIN) {
        v = AMR_LO_MIN;
    }
    *cell = (int8_t)v;
}

static void mark_free(AmrMap *map, int cx, int cy)
{
    if (amr_map_inside(cx, cy)) {
        log_odds_add(&map->lo[idx_of(cx, cy)], AMR_LO_MISS);
    }
}

static void mark_hit(AmrMap *map, int cx, int cy)
{
    if (amr_map_inside(cx, cy)) {
        log_odds_add(&map->lo[idx_of(cx, cy)], AMR_LO_HIT);
    }
}

void amr_map_integrate_scan(AmrMap *map, float px, float py, float pth,
                            const AmrScanPoint *points, int count)
{
    int sx;
    int sy;

    if (!amr_map_xy_to_cell(px, py, &sx, &sy)) {
        return;
    }

    for (int i = 0; i < count; ++i) {
        float range = points[i].range_m;
        if (range < AMR_LIDAR_MIN_M || range > AMR_LIDAR_MAX_M) {
            continue;
        }
        float a = pth + points[i].angle_rad;
        float ca = cosf(a);
        float sa = sinf(a);
        float ex = px + ca * range;
        float ey = py + sa * range;
        int x1 = sx;
        int y1 = sy;
        bool clamped = false;
        if (!amr_map_xy_to_cell(ex, ey, &x1, &y1)) {
            /* Endpoint lies outside the map: keep the last cell that is inside.
             * That cell is not a real return, so it must not be marked as a hit
             * or the map border turns into a phantom wall. */
            int last_x = sx;
            int last_y = sy;
            for (float t = 0.0f; t <= range; t += AMR_MAP_RES) {
                int cx_t;
                int cy_t;
                if (!amr_map_xy_to_cell(px + ca * t, py + sa * t, &cx_t, &cy_t)) {
                    break;
                }
                last_x = cx_t;
                last_y = cy_t;
            }
            x1 = last_x;
            y1 = last_y;
            clamped = true;
        }

        int x = sx;
        int y = sy;
        int dx = abs(x1 - x);
        int dy = -abs(y1 - y);
        int step_x = x < x1 ? 1 : -1;
        int step_y = y < y1 ? 1 : -1;
        int err = dx + dy;

        for (int guard = 0; guard < AMR_MAP_W + AMR_MAP_H; ++guard) {
            if (x == x1 && y == y1) {
                break;
            }
            mark_free(map, x, y);
            int e2 = 2 * err;
            if (e2 >= dy) {
                err += dy;
                x += step_x;
            }
            if (e2 <= dx) {
                err += dx;
                y += step_y;
            }
        }

        if (!clamped && range < AMR_LIDAR_MAX_M - 0.10f) {
            mark_hit(map, x1, y1);
        } else {
            mark_free(map, x1, y1);
        }
    }

    map->revision++;
}

bool amr_map_cell_occupied(const AmrMap *map, int cx, int cy)
{
    return amr_map_inside(cx, cy) && map->lo[idx_of(cx, cy)] > AMR_LO_OCCUPIED;
}

bool amr_map_cell_known_free(const AmrMap *map, int cx, int cy)
{
    return amr_map_inside(cx, cy) && map->lo[idx_of(cx, cy)] < -5;
}

uint8_t amr_map_cell_dist(const AmrMap *map, int cx, int cy)
{
    if (!amr_map_inside(cx, cy)) {
        return OCC_CM;
    }
    return map->dist[idx_of(cx, cy)];
}

uint8_t amr_map_xy_dist(const AmrMap *map, float x, float y)
{
    int cx;
    int cy;
    if (!amr_map_xy_to_cell(x, y, &cx, &cy)) {
        return OCC_CM;
    }
    return map->dist[idx_of(cx, cy)];
}

void amr_map_rebuild_distance(AmrMap *map)
{
    for (int i = 0; i < MAP_N; ++i) {
        map->dist[i] = (map->lo[i] > AMR_LO_OCCUPIED) ? 0 : FAR_CM;
    }

    for (int y = 0; y < AMR_MAP_H; ++y) {
        for (int x = 0; x < AMR_MAP_W; ++x) {
            int i = idx_of(x, y);
            int d = map->dist[i];
            if (x > 0) {
                int v = (int)map->dist[i - 1] + 5;
                if (v < d) {
                    d = v;
                }
            }
            if (y > 0) {
                int v = (int)map->dist[i - AMR_MAP_W] + 5;
                if (v < d) {
                    d = v;
                }
                if (x > 0) {
                    v = (int)map->dist[i - AMR_MAP_W - 1] + 7;
                    if (v < d) {
                        d = v;
                    }
                }
                if (x + 1 < AMR_MAP_W) {
                    v = (int)map->dist[i - AMR_MAP_W + 1] + 7;
                    if (v < d) {
                        d = v;
                    }
                }
            }
            map->dist[i] = (uint8_t)(d > FAR_CM ? FAR_CM : d);
        }
    }

    for (int y = AMR_MAP_H - 1; y >= 0; --y) {
        for (int x = AMR_MAP_W - 1; x >= 0; --x) {
            int i = idx_of(x, y);
            int d = map->dist[i];
            if (x + 1 < AMR_MAP_W) {
                int v = (int)map->dist[i + 1] + 5;
                if (v < d) {
                    d = v;
                }
            }
            if (y + 1 < AMR_MAP_H) {
                int v = (int)map->dist[i + AMR_MAP_W] + 5;
                if (v < d) {
                    d = v;
                }
                if (x + 1 < AMR_MAP_W) {
                    v = (int)map->dist[i + AMR_MAP_W + 1] + 7;
                    if (v < d) {
                        d = v;
                    }
                }
                if (x > 0) {
                    v = (int)map->dist[i + AMR_MAP_W - 1] + 7;
                    if (v < d) {
                        d = v;
                    }
                }
            }
            map->dist[i] = (uint8_t)(d > FAR_CM ? FAR_CM : d);
        }
    }

    for (int i = 0; i < MAP_N; ++i) {
        if (map->lo[i] > AMR_LO_OCCUPIED) {
            map->dist[i] = OCC_CM;
        }
    }
}

static bool segment_cell_ok(const AmrMap *map, int cx, int cy, int min_cm)
{
    if (!amr_map_inside(cx, cy)) {
        return false;
    }
    int i = idx_of(cx, cy);
    return map->lo[i] < -5 && map->dist[i] > min_cm && map->dist[i] != OCC_CM;
}

bool amr_map_segment_free(const AmrMap *map, float x0, float y0, float x1, float y1)
{
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = amr_hypotf(dx, dy);
    int steps = (int)(len / (AMR_MAP_RES * 0.5f)) + 1;
    int min_cm = 22;

    for (int i = 0; i <= steps; ++i) {
        float t = (float)i / (float)steps;
        int cx;
        int cy;
        if (!amr_map_xy_to_cell(x0 + dx * t, y0 + dy * t, &cx, &cy)) {
            return false;
        }
        if (!segment_cell_ok(map, cx, cy, min_cm)) {
            return false;
        }
    }
    return true;
}

uint16_t amr_map_occupied_count(const AmrMap *map)
{
    uint16_t n = 0;
    for (int i = 0; i < MAP_N; ++i) {
        if (map->lo[i] > AMR_LO_OCCUPIED) {
            ++n;
        }
    }
    return n;
}

static bool cell_frontier(const AmrMap *map, int cx, int cy)
{
    if (!amr_map_cell_known_free(map, cx, cy)) {
        return false;
    }
    const int nx[4] = { 1, -1, 0, 0 };
    const int ny[4] = { 0, 0, 1, -1 };
    for (int k = 0; k < 4; ++k) {
        int x = cx + nx[k];
        int y = cy + ny[k];
        if (!amr_map_inside(x, y)) {
            continue;
        }
        int8_t v = map->lo[idx_of(x, y)];
        if (v > -6 && v < 8) {
            return true;
        }
    }
    return false;
}

#define FRONTIER_QUEUE 768

bool amr_map_frontier(const AmrMap *map, float from_x, float from_y,
                      float goal_x, float goal_y, float *out_x, float *out_y)
{
    static uint16_t queue[FRONTIER_QUEUE];
    static uint8_t visited[MAP_N / 8];

    memset(visited, 0, sizeof(visited));

    float best_score = -1.0f;
    bool found = false;

    for (int start = 0; start < MAP_N; ++start) {
        if (visited[start >> 3] & (uint8_t)(1u << (start & 7))) {
            continue;
        }
        int sx = start % AMR_MAP_W;
        int sy = start / AMR_MAP_W;
        if (!cell_frontier(map, sx, sy)) {
            continue;
        }

        int head = 0;
        int tail = 0;
        queue[tail++] = (uint16_t)start;
        visited[start >> 3] |= (uint8_t)(1u << (start & 7));

        int count = 0;
        float sum_x = 0.0f;
        float sum_y = 0.0f;

        while (head < tail && tail < FRONTIER_QUEUE) {
            int idx = queue[head++];
            int cx = idx % AMR_MAP_W;
            int cy = idx / AMR_MAP_W;
            ++count;
            sum_x += AMR_MAP_OX + ((float)cx + 0.5f) * AMR_MAP_RES;
            sum_y += AMR_MAP_OY + ((float)cy + 0.5f) * AMR_MAP_RES;

            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    int nx = cx + dx;
                    int ny = cy + dy;
                    if ((dx == 0 && dy == 0) || !amr_map_inside(nx, ny)) {
                        continue;
                    }
                    int ni = idx_of(nx, ny);
                    if (visited[ni >> 3] & (uint8_t)(1u << (ni & 7))) {
                        continue;
                    }
                    if (!cell_frontier(map, nx, ny)) {
                        continue;
                    }
                    visited[ni >> 3] |= (uint8_t)(1u << (ni & 7));
                    if (tail < FRONTIER_QUEUE) {
                        queue[tail++] = (uint16_t)ni;
                    }
                }
            }
        }

        if (count < 3) {
            continue;
        }
        float cx_w = sum_x / (float)count;
        float cy_w = sum_y / (float)count;

        /* The centroid of a curved frontier often lands on a wall or on an
         * unseen cell, which no planner can target. Snap it to the member
         * cell that is closest to the centroid. */
        int best_i = -1;
        float best_d = 1.0e9f;
        for (int k = 0; k < tail; ++k) {
            int idx = queue[k];
            int mx = idx % AMR_MAP_W;
            int my = idx / AMR_MAP_W;
            float px = AMR_MAP_OX + ((float)mx + 0.5f) * AMR_MAP_RES;
            float py = AMR_MAP_OY + ((float)my + 0.5f) * AMR_MAP_RES;
            float d2 = amr_hypotf(px - cx_w, py - cy_w);
            if (d2 < best_d) {
                best_d = d2;
                best_i = idx;
            }
        }
        if (best_i < 0) {
            continue;
        }
        amr_map_cell_to_xy(best_i % AMR_MAP_W, best_i / AMR_MAP_W, &cx_w, &cy_w);

        float d = amr_hypotf(cx_w - from_x, cy_w - from_y);
        float dg = amr_hypotf(cx_w - goal_x, cy_w - goal_y);
        float score = (float)count / (1.0f + 0.35f * d + dg);
        if (score > best_score) {
            best_score = score;
            *out_x = cx_w;
            *out_y = cy_w;
            found = true;
        }
    }
    return found;
}
