#include "maze.h"

/* LiDAR pose and chassis width are measured. Check stopping clearance and grid before enabling drive. */
const MazeConfig maze_config = {
    .calibrated = false,
    .clockwise = true,
    .columns = 6, .rows = 5, .entry_column = 0,
    .cell_mm = 600, .front_angle_q6 = 128,
    .half_width_mm = 115, /* 200 mm overall width, plus 15 mm per side. */
    .stop_mm = 210, .turn_mm = 190, .min_return_mm = 65,
    .lidar_right_mm = 0, .lidar_forward_mm = 20
};
