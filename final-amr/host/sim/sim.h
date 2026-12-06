#ifndef AMR_SIM_H
#define AMR_SIM_H

#include <stdbool.h>
#include <stdint.h>

#define SIM_CELLS 5
#define SIM_CELL_M 0.70f
#define SIM_RANGE_M 4.0f
#define SIM_RAYS 72

typedef struct {
    uint8_t vwall[6][5]; /* vertical wall left of cell (x,y) */
    uint8_t hwall[5][6]; /* horizontal wall below cell (x,y) */
    float seg_x1[140];
    float seg_y1[140];
    float seg_x2[140];
    float seg_y2[140];
    int seg_count;
} SimMaze;

typedef struct {
    float x;
    float y;
    float theta;
    float v;
    float w;
} SimRobot;

void sim_maze_boundary(SimMaze *maze);
void sim_maze_random(SimMaze *maze, uint32_t seed);
void sim_maze_open_cell(SimMaze *maze, int cell_x, int cell_y);
void sim_maze_build_segments(SimMaze *maze);

float sim_ray(const SimMaze *maze, float x, float y, float angle);
float sim_min_range(const SimMaze *maze, float x, float y);

void sim_cell_center(int cell_x, int cell_y, float *x, float *y);

void sim_robot_step(SimRobot *robot, float cmd_v, float cmd_w, float dt);

#endif
