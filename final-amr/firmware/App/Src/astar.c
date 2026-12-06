#include "astar.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

int amr_plan_diag = 0;

/*
 * Global planning runs on a 14 cm navigation grid derived from the 5 cm
 * occupancy map. 14 cm is 0.70/5, so on the 5 x 5 competition arena the cell
 * centres fall exactly on corridor centrelines: free cells form a one-cell
 * wide graph that mirrors the maze instead of skimming the walls. A coarse
 * cell is traversable only when the clearance transform says the base fits.
 */
#define NAV_RES 0.14f
#define NAV_W 26
#define NAV_H 26
#define NAV_OX 0.0f
#define NAV_OY 0.0f
#define NAV_N (NAV_W * NAV_H)
#define HEAP_MAX (NAV_N * 4)
#define INF_G 0xFFFFu
#define MIN_CLEAR_CM 16
#define RELAXED_CLEAR_CM 7
#define UNKNOWN_COST 30

static uint16_t g_score[NAV_N];
static uint16_t parent[NAV_N];
static uint16_t heap[HEAP_MAX];
static uint8_t closed[(NAV_N + 7) / 8];
static bool relaxed_mode;

static void map_cell_of(float x, float y, int *mx, int *my)
{
    *mx = (int)floorf((x - AMR_MAP_OX) / AMR_MAP_RES);
    *my = (int)floorf((y - AMR_MAP_OY) / AMR_MAP_RES);
}

static void nav_center(int nx, int ny, float *x, float *y)
{
    *x = NAV_OX + ((float)nx + 0.5f) * NAV_RES;
    *y = NAV_OY + ((float)ny + 0.5f) * NAV_RES;
}

/* True when the map cell under this navigation cell has never been seen. */
static bool nav_unknown(const AmrMap *map, int nx, int ny)
{
    int fx;
    int fy;
    float cx;
    float cy;

    nav_center(nx, ny, &cx, &cy);
    map_cell_of(cx, cy, &fx, &fy);
    if (!amr_map_inside(fx, fy)) {
        return false;
    }
    return map->lo[fy * AMR_MAP_W + fx] > -6;
}

static bool coarse_cell(const AmrMap *map, int nx, int ny, bool allow_unknown)
{
    int fx;
    int fy;
    int lo;
    int clearance = relaxed_mode ? RELAXED_CLEAR_CM : MIN_CLEAR_CM;
    float cx;
    float cy;

    if (nx < 0 || nx >= NAV_W || ny < 0 || ny >= NAV_H) return false;
    nav_center(nx, ny, &cx, &cy);
    map_cell_of(cx, cy, &fx, &fy);
    if (!amr_map_inside(fx, fy)) return false;

    lo = map->lo[fy * AMR_MAP_W + fx];
    if (lo > AMR_LO_OCCUPIED) return false;
    if (lo > -6) return allow_unknown;
    return map->dist[fy * AMR_MAP_W + fx] > clearance;
}

static bool coarse_start(const AmrMap *map, int nx, int ny)
{
    int fx;
    int fy;
    float cx;
    float cy;

    if (nx < 0 || nx >= NAV_W || ny < 0 || ny >= NAV_H) {
        return false;
    }
    nav_center(nx, ny, &cx, &cy);
    map_cell_of(cx, cy, &fx, &fy);
    if (!amr_map_inside(fx, fy)) {
        return false;
    }
    return map->lo[fy * AMR_MAP_W + fx] <= AMR_LO_OCCUPIED;
}

static bool goal_reachable(const AmrMap *map, float gx, float gy, bool allow_unknown)
{
    int fx;
    int fy;
    int lo;

    map_cell_of(gx, gy, &fx, &fy);
    if (!amr_map_inside(fx, fy)) return false;
    lo = map->lo[fy * AMR_MAP_W + fx];
    if (lo > AMR_LO_OCCUPIED) return false;
    if (lo > -6 && !allow_unknown) return false;
    return true;
}

static int heuristic(int ax, int ay, int bx, int by)
{
    int dx = abs(ax - bx);
    int dy = abs(ay - by);
    int dmin = dx < dy ? dx : dy;
    int dmax = dx < dy ? dy : dx;
    return 10 * dmax + 4 * dmin;
}

static void heap_swap(uint16_t *a, uint16_t *b)
{
    uint16_t t = *a;
    *a = *b;
    *b = t;
}

static int heap_less(int gx, int gy, uint16_t a, uint16_t b)
{
    int fa = (int)g_score[a] + heuristic(a % NAV_W, a / NAV_W, gx, gy);
    int fb = (int)g_score[b] + heuristic(b % NAV_W, b / NAV_W, gx, gy);
    return fa < fb;
}

static void heap_push(int gx, int gy, int *size, uint16_t value)
{
    if (*size >= HEAP_MAX) {
        return;
    }
    int i = (*size)++;
    heap[i] = value;
    while (i > 0) {
        int p = (i - 1) / 2;
        if (!heap_less(gx, gy, heap[i], heap[p])) {
            break;
        }
        heap_swap(&heap[i], &heap[p]);
        i = p;
    }
}

static uint16_t heap_pop(int gx, int gy, int *size)
{
    uint16_t top = heap[0];
    heap[0] = heap[--(*size)];
    int i = 0;
    for (;;) {
        int l = 2 * i + 1;
        int r = l + 1;
        int best = i;
        if (l < *size && heap_less(gx, gy, heap[l], heap[best])) {
            best = l;
        }
        if (r < *size && heap_less(gx, gy, heap[r], heap[best])) {
            best = r;
        }
        if (best == i) {
            break;
        }
        heap_swap(&heap[i], &heap[best]);
        i = best;
    }
    return top;
}

static bool search(const AmrMap *map, int snx, int sny, int gnx, int gny, bool allow_unknown)
{
    int start = sny * NAV_W + snx;
    int goal = gny * NAV_W + gnx;
    int heap_size = 0;
    bool found = false;
    static const int nx[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int ny[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    static const int cost[8] = { 10, 10, 10, 10, 14, 14, 14, 14 };

    for (int i = 0; i < NAV_N; ++i) {
        g_score[i] = INF_G;
        parent[i] = 0xFFFF;
    }
    memset(closed, 0, sizeof(closed));

    g_score[start] = 0;
    heap_push(gnx, gny, &heap_size, (uint16_t)start);

    while (heap_size > 0) {
        int cur = heap_pop(gnx, gny, &heap_size);
        int cx, cy;
        if (closed[cur >> 3] & (uint8_t)(1u << (cur & 7))) {
            continue;
        }
        closed[cur >> 3] |= (uint8_t)(1u << (cur & 7));
        if (cur == goal) {
            found = true;
            break;
        }

        cx = cur % NAV_W;
        cy = cur / NAV_W;
        for (int k = 0; k < 8; ++k) {
            int ax = cx + nx[k];
            int ay = cy + ny[k];
            int ai = ay * NAV_W + ax;
            bool free_ok;
            int extra = 0;
            int ng;

            if ((unsigned)ai >= (unsigned)NAV_N) {
                continue;
            }
            free_ok = (cur == start) ? coarse_start(map, ax, ay)
                                     : coarse_cell(map, ax, ay, allow_unknown);

            if (ai != goal && !free_ok) {
                continue;
            }
            if (k >= 4 && ai != goal && cur != start) {
                if (!coarse_cell(map, cx + nx[k], cy, allow_unknown) ||
                    !coarse_cell(map, cx, cy + ny[k], allow_unknown)) {
                    continue;
                }
            }
            if (closed[ai >> 3] & (uint8_t)(1u << (ai & 7))) {
                continue;
            }
            if (nav_unknown(map, ax, ay)) {
                extra = UNKNOWN_COST;
            }
            ng = (int)g_score[cur] + cost[k] + extra;
            if (ng < (int)g_score[ai]) {
                g_score[ai] = (uint16_t)ng;
                parent[ai] = (uint16_t)cur;
                heap_push(gnx, gny, &heap_size, (uint16_t)ai);
            }
        }
    }
    return found;
}

bool amr_plan_path(const AmrMap *map, float sx, float sy, float gx, float gy,
                   bool allow_unknown, AmrPath *path)
{
    float reversed_x[NAV_N];
    float reversed_y[NAV_N];
    int count = 0;
    int node;

    path->count = 0;

    int snx = (int)floorf((sx - NAV_OX) / NAV_RES);
    int sny = (int)floorf((sy - NAV_OY) / NAV_RES);
    int gnx = (int)floorf((gx - NAV_OX) / NAV_RES);
    int gny = (int)floorf((gy - NAV_OY) / NAV_RES);

    if (gnx < 0 || gnx >= NAV_W || gny < 0 || gny >= NAV_H) {
        amr_plan_diag = 6;
        return false;
    }

    if (!coarse_start(map, snx, sny)) {
        /* The robot may hug a wall so closely that its own coarse cell centre
         * sits inside the inflated obstacle. Plan from the nearest cell whose
         * centre is still free instead of refusing to move. */
        bool relocated = false;
        for (int r = 1; r <= 3 && !relocated; ++r) {
            for (int dy = -r; dy <= r && !relocated; ++dy) {
                for (int dx = -r; dx <= r && !relocated; ++dx) {
                    if (abs(dx) != r && abs(dy) != r) {
                        continue;
                    }
                    if (coarse_start(map, snx + dx, sny + dy)) {
                        snx += dx;
                        sny += dy;
                        relocated = true;
                    }
                }
            }
        }
        if (!relocated) {
            amr_plan_diag = 1;
            return false;
        }
    }
    if (!goal_reachable(map, gx, gy, allow_unknown)) {
        amr_plan_diag = 2;
        return false;
    }

    relaxed_mode = false;
    bool found = search(map, snx, sny, gnx, gny, allow_unknown);

    if (!found) {
        /* Inflated cells can seal a corridor once a few noisy hits land on the
         * centre line. Retry with the obstacle skirt ignored so the rover can
         * always escape a locally closed pocket. */
        relaxed_mode = true;
        found = search(map, snx, sny, gnx, gny, true);
        relaxed_mode = false;
    }
    if (!found) {
        amr_plan_diag = 3;
        return false;
    }

    node = gny * NAV_W + gnx;
    while (count < NAV_N) {
        nav_center(node % NAV_W, node / NAV_W, &reversed_x[count], &reversed_y[count]);
        ++count;
        if (node == sny * NAV_W + snx) {
            break;
        }
        int p = parent[node];
        if (p == 0xFFFF) {
            amr_plan_diag = 4;
            return false;
        }
        node = p;
    }
    if (node != sny * NAV_W + snx || count > AMR_PATH_MAX) {
        amr_plan_diag = 5;
        return false;
    }

    for (int i = 0; i < count; ++i) {
        path->x[i] = reversed_x[count - 1 - i];
        path->y[i] = reversed_y[count - 1 - i];
    }
    path->count = (uint16_t)count;

    /* Replace the coarse goal centre by the exact requested point. */
    path->x[count - 1] = gx;
    path->y[count - 1] = gy;
    amr_plan_diag = 0;
    return true;
}
