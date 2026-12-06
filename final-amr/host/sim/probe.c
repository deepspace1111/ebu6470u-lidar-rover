/* Diagnostic: build a map from one 360 degree scan and dump the navigation
 * grid used by A*. Not part of the firmware build. */
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

#include "amr_types.h"
#include "astar.h"
#include "ogm.h"
#include "sim.h"

int main(int argc, char **argv)
{
    SimMaze maze;
    AmrMap map;
    AmrScanPoint scan[SIM_RAYS];
    AmrPath path;
    uint32_t seed = (argc > 1) ? (uint32_t)atoi(argv[1]) : 1u;
    int cx = (argc > 2) ? atoi(argv[2]) : 0;
    int cy = (argc > 3) ? atoi(argv[3]) : 1;
    float x, y;

    sim_maze_random(&maze, seed);
    sim_maze_build_segments(&maze);
    sim_cell_center(cx, cy, &x, &y);

    amr_map_reset(&map);
    for (int pass = 0; pass < 3; ++pass) {
        for (int i = 0; i < SIM_RAYS; ++i) {
            float a = -3.14159265f + (float)i * (6.2831853f / (float)SIM_RAYS);
            float r = sim_ray(&maze, x, y, a);
            if (r < 0.03f) r = 0.03f;
            if (r > 3.95f) r = 3.95f;
            scan[i].angle_rad = a;
            scan[i].range_m = r;
        }
        amr_map_integrate_scan(&map, x, y, 0.0f, scan, SIM_RAYS);
        amr_map_rebuild_distance(&map);
    }

    printf("pose=(%.2f,%.2f) occ=%u\n", x, y, amr_map_occupied_count(&map));

    /* ASCII dump of the 5 cm map around the robot. */
    for (int gy = 71; gy >= 0; --gy) {
        char line[80];
        int n = 0;
        for (int gx = 0; gx < 72; ++gx) {
            int8_t v = map.lo[gy * 72 + gx];
            line[n++] = (v > AMR_LO_OCCUPIED) ? '#' : ((v < -6) ? '.' : '?');
        }
        line[n] = 0;
        printf("%s\n", line);
        if (gy % 2 == 1 && gy > 60) {
            /* keep the dump short enough for a terminal */
        }
    }

    float fx, fy;
    bool have_frontier = amr_map_frontier(&map, x, y, &fx, &fy);
    printf("frontier=%d at (%.2f,%.2f)\n", (int)have_frontier, have_frontier ? fx : -1.0f,
           have_frontier ? fy : -1.0f);

    if (have_frontier) {
        bool ok = amr_plan_path(&map, x, y, fx, fy, false, &path);
        printf("plan to frontier: ok=%d n=%u diag=%d\n", (int)ok, path.count, amr_plan_diag);
    }
    return 0;
}
