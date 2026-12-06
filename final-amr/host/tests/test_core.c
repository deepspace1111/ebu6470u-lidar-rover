#include <math.h>
#include <stdio.h>
#include <string.h>

#include "astar.h"
#include "dwa.h"
#include "icp.h"
#include "mission.h"
#include "ogm.h"

static int failures;

static void check(int cond, const char *what)
{
    printf("%s: %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond) {
        ++failures;
    }
}

static void feed_wall(AmrMap *map, float px, float py, float pth, float wall_x)
{
    AmrScanPoint pts[181];
    int n = 0;
    for (int deg = -90; deg <= 90; deg += 1) {
        float a = (float)deg * 3.14159265f / 180.0f;
        float range = (wall_x - px) / cosf(a);
        if (range > 0.05f && range < 4.0f) {
            pts[n].angle_rad = a;
            pts[n].range_m = range;
            ++n;
        }
    }
    amr_map_integrate_scan(map, px, py, pth, pts, n);
}

int main(void)
{
    static AmrMap map;
    static AmrPath path;

    amr_map_reset(&map);

    feed_wall(&map, 0.35f, 0.35f, 0.0f, 1.05f);
    amr_map_rebuild_distance(&map);

    check(amr_map_occupied_count(&map) > 5, "wall cells marked occupied");
    check(amr_map_xy_dist(&map, 1.05f, 0.35f) > 200, "occupied cell is lethal");
    check(amr_map_xy_dist(&map, 0.55f, 0.35f) < 60, "distance grows away from wall");

    int ok = amr_plan_path(&map, 0.30f, 0.30f, 1.50f, 3.20f, true, &path);
    check(ok && path.count >= 1, "A* returns a path in unknown space");
    check(ok && fabsf(path.x[path.count - 1] - 1.50f) < 0.001f, "path ends at requested goal");

    AmrPose pose = { 0.30f, 0.30f, 0.0f };
    AmrDwaResult dwa = amr_dwa_compute(&map, &pose, 0.0f, 0.0f, 1.0f, 0.30f);
    check(dwa.valid && dwa.cmd.v > 0.0f, "DWA produces forward motion in free space");

    AmrPose start = { 0.35f, 0.35f, 0.0f };
    AmrPose goal = { 3.15f, 3.15f, 0.0f };
    static AmrMission mission;
    amr_mission_init(&mission, &start, &goal);
    check(mission.state == AMR_STATE_TO_EXIT, "mission starts in TO_EXIT");
    check(strcmp(amr_state_name(mission.state), "TO_EXIT") == 0, "state name matches");

    printf("%s (%d failure(s))\n", failures ? "FAILED" : "ALL PASS", failures);
    return failures ? 1 : 0;
}
