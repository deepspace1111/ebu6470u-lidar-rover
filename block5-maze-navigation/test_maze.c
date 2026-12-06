#include "maze.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const MazeConfig config = {
    .calibrated = true, .clockwise = true, .columns = 3, .rows = 3, .entry_column = 1,
    .cell_mm = 600, .half_width_mm = 115, .stop_mm = 210, .turn_mm = 190, .min_return_mm = 65
};

static unsigned rotate_mask(unsigned mask, unsigned heading)
{
    return ((mask << heading) | (mask >> (4u - heading))) & 15u;
}

static MazeScan scan_cell(unsigned local_open, float half_cell)
{
    MazeScan scan = {0};
    for (unsigned i = 0; i < SCAN_BINS; ++i) {
        float a = (i * 5.0f + 2.5f) * (3.14159265f / 180.0f);
        float projections[] = {cosf(a), sinf(a), -cosf(a), -sinf(a)};
        float range = 1400.0f;
        for (unsigned d = 0; d < 4; ++d) {
            if ((local_open & (1u << d)) || projections[d] <= 0.0f) continue;
            float distance = half_cell / projections[d];
            if (distance < range) range = distance;
        }
        scan.rays[i] = (MazeRay){(uint16_t)(i * 320 + 160), (uint16_t)(range * 4)};
    }
    return scan;
}

static void check_search(bool exit_present)
{
    /* North of the central cell is a dead end. The south-east corridor forms a loop. */
    static const uint8_t openings[3][3] = {
        {0, 7, 9}, {0, 7, 13}, {0, 4, 4}
    };
    Maze maze;
    maze_begin(&maze, &config);
    bool dead_end = false, backtracked = false;
    for (unsigned step = 0; step < 30; ++step) {
        unsigned exits = openings[maze.y][maze.x];
        if (exit_present && maze.x == 2 && maze.y == 2) exits |= 1u << MAZE_NORTH;
        unsigned local = rotate_mask(exits, (4u - maze.heading) & 3u);
        MazeScan scan = scan_cell(local, config.cell_mm / 2.0f);
        MazeObservation observed = maze_observe(&scan, &config);
        assert(observed.open == local && observed.blocked == (15u ^ local));
        MazeMove move = maze_next(&maze, &config, rotate_mask(observed.open, maze.heading),
                                  rotate_mask(observed.blocked, maze.heading));
        if (maze.x == 1 && maze.y == 2) {
            dead_end = true;
            assert(move.action == MAZE_MOVE && move.direction == MAZE_SOUTH);
        }
        if (move.action == MAZE_EXHAUSTED || move.action == MAZE_EXIT) {
            assert(exit_present == (move.action == MAZE_EXIT));
            if (exit_present) assert(maze.x == 2 && maze.y == 2 && move.direction == MAZE_NORTH);
            else assert(maze.x == config.entry_column && maze.y == 0 && maze.visited == 6);
            assert(dead_end && backtracked);
            return;
        }
        assert(move.action == MAZE_MOVE);
        if (maze.parent[move.y][move.x]) backtracked = true;
        maze_arrive(&maze, &move);
    }
    assert(!"maze search did not terminate");
}

int main(void)
{
    assert(maze_config_valid(&config));
    assert(!maze_config_valid(&maze_config));
    Maze maze;
    maze_begin(&maze, &config);
    assert(maze_next(&maze, &config, 0, 0).action == MAZE_WAIT);
    assert(maze_next(&maze, &config, 4, 11).action == MAZE_EXHAUSTED);

    MazeScan close = scan_cell(0, 160);
    MazeObservation blocked = maze_observe(&close, &config);
    assert(!blocked.front_clear && !blocked.turn_clear && blocked.open == 0);
    MazeScan empty = {0};
    MazeObservation unknown = maze_observe(&empty, &config);
    assert(!unknown.front_clear && !unknown.turn_clear && unknown.open == 0 && unknown.blocked == 0);
    MazeScan corridor = scan_cell(5, config.cell_mm / 2.0f);
    MazeObservation clear = maze_observe(&corridor, &config);
    assert(clear.front_clear && clear.turn_clear && clear.left_mm && clear.right_mm);
    MazeScan rotated = corridor;
    MazeConfig rotated_config = config;
    rotated_config.front_angle_q6 = 19800;
    rotated_config.clockwise = false;
    for (unsigned i = 0; i < SCAN_BINS; ++i)
        rotated.rays[i].angle_q6 =
            (uint16_t)((23040u + rotated_config.front_angle_q6 - corridor.rays[i].angle_q6) % 23040u);
    MazeObservation calibrated = maze_observe(&rotated, &rotated_config);
    assert(calibrated.open == clear.open && calibrated.blocked == clear.blocked &&
           calibrated.front_clear == clear.front_clear);
    corridor.rays[0].distance_q2 = 400;
    assert(!maze_observe(&corridor, &config).front_clear);

    check_search(true);
    check_search(false);
    puts("PASS: complete scan geometry, missing returns, stopping/turn clearance, dead end, loop, entry and exit");
    return 0;
}
