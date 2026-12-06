#include "maze.h"
#include <string.h>

static const int8_t dx[] = {0, 1, 0, -1}, dy[] = {1, 0, -1, 0};
static const uint8_t preference[] = {0, 3, 1, 2};

bool maze_config_valid(const MazeConfig *c)
{
    return c->calibrated && c->columns > 0 && c->columns <= MAZE_SIDE &&
           c->rows > 0 && c->rows <= MAZE_SIDE && c->entry_column < c->columns &&
           c->cell_mm >= 300 && c->cell_mm <= 1500 && c->front_angle_q6 < 23040 &&
           c->half_width_mm > 0 && c->turn_mm >= c->half_width_mm &&
           c->stop_mm >= c->half_width_mm && c->stop_mm < c->cell_mm / 2u &&
           c->turn_mm < c->cell_mm / 2u && c->min_return_mm < c->half_width_mm;
}

void maze_begin(Maze *maze, const MazeConfig *config)
{
    memset(maze, 0, sizeof *maze);
    maze->x = config->entry_column;
    maze->parent[0][maze->x] = 5;
    maze->visited = 1;
}

MazeMove maze_next(const Maze *maze, const MazeConfig *c, uint8_t open, uint8_t blocked)
{
    bool unknown = false;
    for (unsigned i = 0; i < 4; ++i) {
        unsigned direction = (maze->heading + preference[i]) & 3u;
        uint8_t bit = (uint8_t)(1u << direction);
        int x = maze->x + dx[direction], y = maze->y + dy[direction];
        bool outside = x < 0 || x >= c->columns || y < 0 || y >= c->rows;
        if (outside && maze->x == c->entry_column && maze->y == 0 && direction == MAZE_SOUTH)
            continue;
        if (!outside && maze->parent[y][x]) continue;
        if (blocked & bit) continue;
        if (open & bit) {
            if (outside) return (MazeMove){maze->x, maze->y, direction, MAZE_EXIT};
            return (MazeMove){(uint8_t)x, (uint8_t)y, direction, MAZE_MOVE};
        }
        unknown = true;
    }

    uint8_t parent = maze->parent[maze->y][maze->x];
    if (unknown) return (MazeMove){0, 0, 0, MAZE_WAIT};
    if (parent == 5u) return (MazeMove){0, 0, 0, MAZE_EXHAUSTED};
    unsigned direction = parent - 1u;
    if (!(open & (1u << direction)) || (blocked & (1u << direction)))
        return (MazeMove){0, 0, 0, MAZE_WAIT};
    return (MazeMove){(uint8_t)(maze->x + dx[direction]),
                      (uint8_t)(maze->y + dy[direction]), direction, MAZE_MOVE};
}

void maze_arrive(Maze *maze, const MazeMove *move)
{
    if (!maze->parent[move->y][move->x]) {
        maze->parent[move->y][move->x] = (uint8_t)(((move->direction + 2u) & 3u) + 1u);
        ++maze->visited;
    }
    maze->x = move->x;
    maze->y = move->y;
    maze->heading = move->direction;
}

static float magnitude(float v) { return v < 0.0f ? -v : v; }

/* The projection only needs centimetre-scale precision. Use a bounded sine approximation. */
static float sine_q6(int angle)
{
    const float pi = 3.14159265f;
    if (angle > 11520) angle -= 23040;
    if (angle < -11520) angle += 23040;
    float x = angle * (pi / 11520.0f);
    float y = x * (1.27323954f - 0.40528473f * magnitude(x));
    return y * (0.775f + 0.225f * magnitude(y));
}

MazeObservation maze_observe(const MazeScan *scan, const MazeConfig *c)
{
    MazeObservation result = {0};
    unsigned support[4] = {0};
    unsigned turn_support[4] = {0};
    unsigned cone_bins = 0;
    bool front_blocked = false, turn_blocked = false;
    float probe_mm = 0.72f * c->cell_mm;
    for (unsigned i = 0; i < SCAN_BINS; ++i) {
        const MazeRay *ray = &scan->rays[i];
        if (ray->distance_q2 < 4u * c->min_return_mm || !ray->distance_q2) continue;
        float distance = ray->distance_q2 * 0.25f;
        int angle = (int)ray->angle_q6 - c->front_angle_q6;
        if (!c->clockwise) angle = -angle;
        if (angle > 11520) angle -= 23040;
        if (angle < -11520) angle += 23040;
        float x = distance * sine_q6(angle) + c->lidar_right_mm;
        float y = distance * sine_q6(angle + 5760) + c->lidar_forward_mm;
        float along[] = {y, x, -y, -x};
        float across[] = {magnitude(x), magnitude(y), magnitude(x), magnitude(y)};
        ++result.coverage;
        if (x * x + y * y < (float)c->turn_mm * c->turn_mm) turn_blocked = true;
        ++turn_support[(unsigned)(angle + 11520) / 5760u & 3u];
        if (angle >= -1280 && angle <= 1280 && y > c->stop_mm) ++cone_bins;
        if (y >= 0.0f && y <= c->stop_mm && magnitude(x) <= c->half_width_mm)
            front_blocked = true;
        if (magnitude(y) < 150.0f && magnitude(x) < c->cell_mm * 0.8f && magnitude(x) > 0) {
            uint16_t *wall = x < 0.0f ? &result.left_mm : &result.right_mm;
            if (!*wall || magnitude(x) < *wall) *wall = (uint16_t)magnitude(x);
        }

        for (unsigned d = 0; d < 4; ++d) {
            if (along[d] <= 0.0f) continue;
            if (across[d] <= c->half_width_mm && along[d] < probe_mm)
                result.blocked |= (uint8_t)(1u << d);
            if (along[d] >= probe_mm && across[d] <= 0.25f * along[d])
                ++support[d];
        }
    }
    for (unsigned d = 0; d < 4; ++d)
        if (support[d] >= 3 && !(result.blocked & (1u << d)))
            result.open |= (uint8_t)(1u << d);
    result.front_clear = !front_blocked && cone_bins >= 3;
    result.turn_clear = !turn_blocked && turn_support[0] >= 10 && turn_support[1] >= 10 &&
                        turn_support[2] >= 10 && turn_support[3] >= 10;
    return result;
}
