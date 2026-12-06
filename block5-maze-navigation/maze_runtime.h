#ifndef BLOCK5_MAZE_RUNTIME_H
#define BLOCK5_MAZE_RUNTIME_H

#include "lidar_scan.h"
#include "maze.h"

void maze_scan_point(const LidarPoint *point, uint32_t tick);
void maze_scan_publish(void);
void maze_scan_clear(void);
void maze_scan_get(MazeScan *scan);
void maze_status_line(char *line, unsigned capacity);
const char *maze_status_name(void);

#endif
