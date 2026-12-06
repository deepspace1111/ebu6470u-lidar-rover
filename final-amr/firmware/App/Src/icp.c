#include "icp.h"

#include <math.h>

#define ICP_MAX_POINTS 72
#define ICP_ITERATIONS 8
#define ICP_SEARCH_CELLS 4
#define ICP_MAX_RANGE 2.5f
#define ICP_GATE_M 0.25f

typedef struct {
    float x;
    float y;
} Point2;

static float icp_src_x[ICP_MAX_POINTS];
static float icp_src_y[ICP_MAX_POINTS];
static float icp_dst_x[ICP_MAX_POINTS];
static float icp_dst_y[ICP_MAX_POINTS];

static int nearest_occupied(const AmrMap *map, float x, float y, Point2 *out)
{
    int cx;
    int cy;
    if (!amr_map_xy_to_cell(x, y, &cx, &cy)) {
        return 0;
    }
    float best = ICP_GATE_M * ICP_GATE_M;
    int found = 0;

    for (int dy = -ICP_SEARCH_CELLS; dy <= ICP_SEARCH_CELLS; ++dy) {
        for (int dx = -ICP_SEARCH_CELLS; dx <= ICP_SEARCH_CELLS; ++dx) {
            int nx = cx + dx;
            int ny = cy + dy;
            if (!amr_map_cell_occupied(map, nx, ny)) {
                continue;
            }
            float px = AMR_MAP_OX + ((float)nx + 0.5f) * AMR_MAP_RES;
            float py = AMR_MAP_OY + ((float)ny + 0.5f) * AMR_MAP_RES;
            float d2 = (px - x) * (px - x) + (py - y) * (py - y);
            if (d2 < best) {
                best = d2;
                out->x = px;
                out->y = py;
                found = 1;
            }
        }
    }
    return found;
}

bool amr_icp_update(const AmrMap *map, const AmrScanPoint *scan, int count,
                    AmrPose *pose, AmrIcpResult *result)
{
    int stride = 1;
    if (count > ICP_MAX_POINTS) {
        stride = (count + ICP_MAX_POINTS - 1) / ICP_MAX_POINTS;
    }

    float sx[ICP_MAX_POINTS];
    float sy[ICP_MAX_POINTS];
    int n = 0;

    for (int i = 0; i < count && n < ICP_MAX_POINTS; i += stride) {
        float r = scan[i].range_m;
        if (r < 0.08f || r > ICP_MAX_RANGE) {
            continue;
        }
        sx[n] = cosf(scan[i].angle_rad) * r;
        sy[n] = sinf(scan[i].angle_rad) * r;
        ++n;
    }

    if (n < 12) {
        result->valid = false;
        return false;
    }

    float px = pose->x;
    float py = pose->y;
    float pth = pose->theta;
    float theta_entry = pose->theta;
    float total_dx = 0.0f;
    float total_dy = 0.0f;
    float total_dth = 0.0f;
    float rmse = 0.0f;
    int matches = 0;

    for (int iter = 0; iter < ICP_ITERATIONS; ++iter) {
        float c = cosf(pth);
        float s = sinf(pth);
        float sum_a_x = 0.0f;
        float sum_a_y = 0.0f;
        float sum_b_x = 0.0f;
        float sum_b_y = 0.0f;
        int m = 0;

        for (int i = 0; i < n; ++i) {
            float wx = px + c * sx[i] - s * sy[i];
            float wy = py + s * sx[i] + c * sy[i];
            Point2 hit;
            if (!nearest_occupied(map, wx, wy, &hit)) {
                continue;
            }
            icp_src_x[m] = wx;
            icp_src_y[m] = wy;
            icp_dst_x[m] = hit.x;
            icp_dst_y[m] = hit.y;
            sum_a_x += wx;
            sum_a_y += wy;
            sum_b_x += hit.x;
            sum_b_y += hit.y;
            ++m;
        }

        if (m < 10) {
            result->valid = false;
            return false;
        }

        float ca_x = sum_a_x / (float)m;
        float ca_y = sum_a_y / (float)m;
        float cb_x = sum_b_x / (float)m;
        float cb_y = sum_b_y / (float)m;

        float sxx = 0.0f;
        float sxy = 0.0f;
        for (int i = 0; i < m; ++i) {
            float ax = icp_src_x[i] - ca_x;
            float ay = icp_src_y[i] - ca_y;
            float bx = icp_dst_x[i] - cb_x;
            float by = icp_dst_y[i] - cb_y;
            sxx += ax * bx + ay * by;
            sxy += ax * by - ay * bx;
        }

        float dth = atan2f(sxy, sxx);
        float dc = cosf(dth);
        float ds = sinf(dth);
        float tx = cb_x - (dc * ca_x - ds * ca_y);
        float ty = cb_y - (ds * ca_x + dc * ca_y);

        float nx = dc * px - ds * py + tx;
        float ny = ds * px + dc * py + ty;
        float nth = amr_wrap_pi(pth + dth);

        total_dx += nx - px;
        total_dy += ny - py;
        total_dth += dth;

        px = nx;
        py = ny;
        pth = nth;

        if (amr_absf(dth) < 0.0008f &&
            amr_hypotf(tx, ty) < 0.0005f) {
            break;
        }
    }

    /* Final residual and inlier count. */
    float c = cosf(pth);
    float s = sinf(pth);
    float sum_d2 = 0.0f;
    matches = 0;
    for (int i = 0; i < n; ++i) {
        float wx = px + c * sx[i] - s * sy[i];
        float wy = py + s * sx[i] + c * sy[i];
        Point2 hit;
        if (!nearest_occupied(map, wx, wy, &hit)) {
            continue;
        }
        float dx = hit.x - wx;
        float dy = hit.y - wy;
        sum_d2 += dx * dx + dy * dy;
        ++matches;
    }

    rmse = (matches > 0) ? sqrtf(sum_d2 / (float)matches) : 99.0f;

    result->correspondences = (uint8_t)(matches > 255 ? 255 : matches);
    result->rmse_m = rmse;
    result->dx = total_dx;
    result->dy = total_dy;
    result->dtheta = total_dth;

    bool ok = (matches >= 10) && (matches * 3 >= n) && (rmse < 0.07f) &&
              (amr_hypotf(total_dx, total_dy) < 0.015f) &&
              (amr_absf(total_dth) < 0.030f);

    result->valid = ok;
    if (ok) {
        pose->x = px;
        pose->y = py;
        pose->theta = theta_entry;
    }
    return ok;
}
