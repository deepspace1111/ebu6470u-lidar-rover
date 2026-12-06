#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mission.h"
#include "sim.h"

static uint32_t noise_state = 12345u;

static float noise(void)
{
    noise_state = noise_state * 1664525u + 1013904223u;
    return ((float)((noise_state >> 8) & 0xFFFFu) / 65535.0f - 0.5f);
}

static float sector_min(const AmrScanPoint *scan, int count, float lo, float hi)
{
    float best = 3.9f;
    for (int i = 0; i < count; ++i) {
        float a = amr_wrap_pi(scan[i].angle_rad);
        float r = scan[i].range_m;
        if (r <= 0.01f || r >= 3.9f) continue;
        if (a > lo && a < hi && r < best) best = r;
    }
    return best;
}

int main(int argc, char **argv)
{
    if (argc < 6) {
        printf("usage: run_free sx sy sth_deg gx gy [mtheta_deg] [open_cell2] [maxt]\n");
        return 2;
    }

    float sx = (float)atof(argv[1]);
    float sy = (float)atof(argv[2]);
    float sth = (float)atof(argv[3]) * 0.017453293f;
    float gx = (float)atof(argv[4]);
    float gy = (float)atof(argv[5]);
    float mth = (argc > 6 ? (float)atof(argv[6]) : 0.0f) * 0.017453293f;
    int open2 = argc > 7 ? atoi(argv[7]) : 0;
    float maxt = argc > 8 ? (float)atof(argv[8]) : 60.0f;

    SimMaze maze;
    sim_maze_boundary(&maze);
    maze.vwall[1][1] = 0;
    if (open2) {
        maze.hwall[1][2] = 0;
    }
    sim_maze_build_segments(&maze);

    static AmrMission mission;
    AmrPose start = { sx, sy, mth };
    AmrPose goal = { gx, gy, 0.0f };
    amr_mission_init(&mission, &start, &goal);

    SimRobot robot = { sx, sy, sth, 0.0f, 0.0f };
    AmrPose odom = start;

    const float dt = 0.02f;
    int max_steps = (int)(maxt / dt);
    float zero_v = 0.0f;
    int collisions = 0;
    float travelled = 0.0f;

    printf("start=(%.2f,%.2f) true_theta=%.1f mission_theta=%.1f goal=(%.2f,%.2f) corridor row1 open at x=0.70%s\r\n",
           sx, sy, sth * 57.2958f, mth * 57.2958f, gx, gy, open2 ? " plus hwall[1][2]" : "");

    for (int step = 0; step < max_steps; ++step) {
        AmrScanPoint scan[SIM_RAYS];
        for (int i = 0; i < SIM_RAYS; ++i) {
            float a = (float)i * 6.2831853f / (float)SIM_RAYS;
            float r = sim_ray(&maze, robot.x, robot.y, robot.theta + a);
            r += noise() * 0.004f;
            if (r < 0.03f) r = 0.03f;
            if (r > 3.95f) r = 3.95f;
            scan[i].angle_rad = a;
            scan[i].range_m = r;
        }

        float dv = robot.v * 1.02f;
        float dw = robot.w * 1.01f + 0.0015f;
        odom.x += dv * cosf(odom.theta) * dt;
        odom.y += dv * sinf(odom.theta) * dt;
        odom.theta += dw * dt;

        amr_mission_set_odom(&mission, &odom);
        AmrCmd cmd = amr_mission_step(&mission, scan, SIM_RAYS, dt);

        float bx = robot.x;
        float by = robot.y;
        sim_robot_step(&robot, cmd.v, cmd.w, dt);
        travelled += amr_hypotf(robot.x - bx, robot.y - by);
        if (amr_absf(cmd.v) < 0.02f) zero_v += dt;
        if (sim_min_range(&maze, robot.x, robot.y) < 0.10f) ++collisions;

        if ((step % 25) == 0) {
            printf("t=%5.2f true=(%5.2f,%5.2f,%6.2f) pose=(%5.2f,%5.2f,%6.2f) cmd=(%5.2f,%5.2f) "
                   "st=%-8s path=%2u idx=%2u occ=%3u np=%4.1f diag=%d front=%4.2f left=%4.2f right=%4.2f "
                   "d=%3u gd=%3u gfree=%d\r\n",
                   mission.t, robot.x, robot.y, robot.theta,
                   mission.pose.x, mission.pose.y, mission.pose.theta,
                   cmd.v, cmd.w, amr_state_name(mission.state),
                   mission.path.count, mission.path_idx,
                   amr_map_occupied_count(&mission.map),
                   mission.no_path_timer, amr_plan_diag,
                   sector_min(scan, SIM_RAYS, -0.35f, 0.35f),
                   sector_min(scan, SIM_RAYS, 0.40f, 1.50f),
                   sector_min(scan, SIM_RAYS, -1.50f, -0.40f),
                   amr_map_xy_dist(&mission.map, mission.pose.x, mission.pose.y),
                   amr_map_xy_dist(&mission.map, gx, gy),
                   amr_map_cell_known_free(&mission.map,
                       (int)floorf((gx - AMR_MAP_OX) / AMR_MAP_RES),
                       (int)floorf((gy - AMR_MAP_OY) / AMR_MAP_RES)));
        }

        if (mission.state == AMR_STATE_DONE || mission.state == AMR_STATE_FAULT) {
            printf("END t=%.2f state=%s pose=(%.2f,%.2f,%.2f) path=%u replans=%u diag=%d np=%.1f\r\n",
                   mission.t, amr_state_name(mission.state), mission.pose.x, mission.pose.y,
                   mission.pose.theta, mission.path.count, mission.replans, amr_plan_diag,
                   mission.no_path_timer);
            break;
        }
    }

    printf("SUM exit=%.2f done=%d fault=%d coll=%d zero_v=%.1f travelled=%.2f\r\n",
           mission.exit_time, mission.state == AMR_STATE_DONE, mission.state == AMR_STATE_FAULT,
           collisions, zero_v, travelled);
    return 0;
}
