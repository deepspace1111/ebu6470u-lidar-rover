#include "sim.h"

#include "amr_types.h"

#include <math.h>
#include <string.h>

void sim_maze_boundary(SimMaze *maze)
{
    memset(maze, 0, sizeof(*maze));
    for (int y = 0; y < 5; ++y) {
        maze->vwall[0][y] = 1;
        maze->vwall[5][y] = 1;
    }
    for (int x = 0; x < 5; ++x) {
        maze->hwall[x][0] = 1;
        maze->hwall[x][5] = 1;
    }
    for (int x = 1; x < 5; ++x) {
        for (int y = 0; y < 5; ++y) {
            maze->vwall[x][y] = 1;
        }
    }
    for (int x = 0; x < 5; ++x) {
        for (int y = 1; y < 5; ++y) {
            maze->hwall[x][y] = 1;
        }
    }
    maze->seg_count = 0;
}

static uint32_t rng_state;

static uint32_t rng_next(void)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return rng_state;
}

void sim_maze_random(SimMaze *maze, uint32_t seed)
{
    sim_maze_boundary(maze);
    rng_state = seed ? seed : 1u;

    bool visited[5][5];
    memset(visited, 0, sizeof(visited));

    int stack_x[25];
    int stack_y[25];
    int top = 0;
    int cx = 0;
    int cy = 0;
    visited[0][0] = true;

    while (true) {
        int nx[4];
        int ny[4];
        int n = 0;
        if (cx > 0 && !visited[cx - 1][cy]) {
            nx[n] = cx - 1;
            ny[n] = cy;
            ++n;
        }
        if (cx < 4 && !visited[cx + 1][cy]) {
            nx[n] = cx + 1;
            ny[n] = cy;
            ++n;
        }
        if (cy > 0 && !visited[cx][cy - 1]) {
            nx[n] = cx;
            ny[n] = cy - 1;
            ++n;
        }
        if (cy < 4 && !visited[cx][cy + 1]) {
            nx[n] = cx;
            ny[n] = cy + 1;
            ++n;
        }

        if (n > 0) {
            int pick = (int)(rng_next() % (uint32_t)n);
            int tx = nx[pick];
            int ty = ny[pick];

            if (tx != cx) {
                int wall_x = tx > cx ? cx + 1 : cx;
                maze->vwall[wall_x][cy] = 0;
            } else {
                int wall_y = ty > cy ? cy + 1 : cy;
                maze->hwall[cx][wall_y] = 0;
            }

            stack_x[top] = cx;
            stack_y[top] = cy;
            ++top;
            cx = tx;
            cy = ty;
            visited[cx][cy] = true;
        } else if (top > 0) {
            --top;
            cx = stack_x[top];
            cy = stack_y[top];
        } else {
            break;
        }
    }
    maze->seg_count = 0;
}

void sim_maze_open_cell(SimMaze *maze, int cell_x, int cell_y)
{
    if (cell_x == 0) {
        maze->vwall[0][cell_y] = 0;
    }
    if (cell_x == 4) {
        maze->vwall[5][cell_y] = 0;
    }
    if (cell_y == 0) {
        maze->hwall[cell_x][0] = 0;
    }
    if (cell_y == 4) {
        maze->hwall[cell_x][5] = 0;
    }
}

void sim_maze_build_segments(SimMaze *maze)
{
    maze->seg_count = 0;
    for (int x = 0; x <= 5; ++x) {
        for (int y = 0; y < 5; ++y) {
            if (maze->vwall[x][y]) {
                int i = maze->seg_count++;
                maze->seg_x1[i] = (float)x * SIM_CELL_M;
                maze->seg_y1[i] = (float)y * SIM_CELL_M;
                maze->seg_x2[i] = (float)x * SIM_CELL_M;
                maze->seg_y2[i] = (float)(y + 1) * SIM_CELL_M;
            }
        }
    }
    for (int x = 0; x < 5; ++x) {
        for (int y = 0; y <= 5; ++y) {
            if (maze->hwall[x][y]) {
                int i = maze->seg_count++;
                maze->seg_x1[i] = (float)x * SIM_CELL_M;
                maze->seg_y1[i] = (float)y * SIM_CELL_M;
                maze->seg_x2[i] = (float)(x + 1) * SIM_CELL_M;
                maze->seg_y2[i] = (float)y * SIM_CELL_M;
            }
        }
    }
}

float sim_ray(const SimMaze *maze, float x, float y, float angle)
{
    float dx = cosf(angle);
    float dy = sinf(angle);
    float best = SIM_RANGE_M;

    for (int i = 0; i < maze->seg_count; ++i) {
        float x3 = maze->seg_x1[i];
        float y3 = maze->seg_y1[i];
        float x4 = maze->seg_x2[i];
        float y4 = maze->seg_y2[i];

        float sx = x4 - x3;
        float sy = y4 - y3;
        float denom = dx * sy - dy * sx;
        if (amr_absf(denom) < 1e-6f) {
            continue;
        }
        float qx = x3 - x;
        float qy = y3 - y;
        float t = (qx * sy - qy * sx) / denom;
        float u = (qx * dy - qy * dx) / denom;
        if (t > 0.0f && t < best && u >= 0.0f && u <= 1.0f) {
            best = t;
        }
    }
    return best;
}

float sim_min_range(const SimMaze *maze, float x, float y)
{
    float best = SIM_RANGE_M;
    for (int k = 0; k < 16; ++k) {
        float a = (float)k * 6.2831853f / 16.0f;
        float r = sim_ray(maze, x, y, a);
        if (r < best) {
            best = r;
        }
    }
    return best;
}

void sim_cell_center(int cell_x, int cell_y, float *x, float *y)
{
    *x = ((float)cell_x + 0.5f) * SIM_CELL_M;
    *y = ((float)cell_y + 0.5f) * SIM_CELL_M;
}

void sim_robot_step(SimRobot *robot, float cmd_v, float cmd_w, float dt)
{
    float dv = cmd_v - robot->v;
    float max_dv = 1.2f * dt;
    if (dv > max_dv) {
        dv = max_dv;
    }
    if (dv < -max_dv) {
        dv = -max_dv;
    }
    robot->v += dv;

    float dw = cmd_w - robot->w;
    float max_dw = 6.0f * dt;
    if (dw > max_dw) {
        dw = max_dw;
    }
    if (dw < -max_dw) {
        dw = -max_dw;
    }
    robot->w += dw;

    robot->theta += robot->w * dt;
    while (robot->theta > 3.14159265f) {
        robot->theta -= 6.28318531f;
    }
    while (robot->theta < -3.14159265f) {
        robot->theta += 6.28318531f;
    }
    robot->x += robot->v * cosf(robot->theta) * dt;
    robot->y += robot->v * sinf(robot->theta) * dt;
}
