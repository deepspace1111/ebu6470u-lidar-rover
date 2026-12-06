#ifndef BLOCK5_MAZE_H
#define BLOCK5_MAZE_H

#include <stdbool.h>
#include <stdint.h>

enum { MAZE_SIDE = 20, SCAN_BINS = 72 };
typedef enum { MAZE_NORTH, MAZE_EAST, MAZE_SOUTH, MAZE_WEST } MazeDirection;
typedef enum { MAZE_WAIT, MAZE_MOVE, MAZE_EXIT, MAZE_EXHAUSTED } MazeAction;

typedef struct {
    bool calibrated, clockwise;
    uint8_t columns, rows, entry_column;
    uint16_t cell_mm, front_angle_q6, half_width_mm, stop_mm, turn_mm, min_return_mm;
    int16_t lidar_right_mm, lidar_forward_mm;
} MazeConfig;

extern const MazeConfig maze_config;

typedef struct { uint16_t angle_q6, distance_q2; } MazeRay;
typedef struct {
    MazeRay rays[SCAN_BINS];
    uint32_t tick, sequence;
} MazeScan;

typedef struct {
    uint8_t open, blocked, coverage;
    bool front_clear, turn_clear;
    uint16_t left_mm, right_mm;
} MazeObservation;

typedef struct {
    uint8_t x, y, direction;
    MazeAction action;
} MazeMove;

typedef struct {
    /* Zero means unvisited, 1..4 record the direction back to the parent, 5 is the entry. */
    uint8_t parent[MAZE_SIDE][MAZE_SIDE];
    uint8_t x, y, heading;
    uint16_t visited;
} Maze;

bool maze_config_valid(const MazeConfig *config);
void maze_begin(Maze *maze, const MazeConfig *config);
MazeMove maze_next(const Maze *maze, const MazeConfig *config, uint8_t open, uint8_t blocked);
void maze_arrive(Maze *maze, const MazeMove *move);
MazeObservation maze_observe(const MazeScan *scan, const MazeConfig *config);

#endif
