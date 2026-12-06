#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "mission.h"
#include "sim.h"

typedef struct {
    bool done;
    bool fault;
    int collisions;
    float exit_time;
    float return_time;
    float path_length;
    float zero_v_time;
    int replans;
} RunResult;

static uint32_t noise_state = 12345u;

static float noise(void)
{
    noise_state = noise_state * 1664525u + 1013904223u;
    return ((float)((noise_state >> 8) & 0xFFFFu) / 65535.0f - 0.5f);
}

static void run_case(SimMaze *maze, int sx, int sy, int gx, int gy, float start_theta,
                     float speed_scale, bool verbose, RunResult *out)
{
    static AmrMission mission;
    AmrPose start;
    AmrPose goal;

    sim_cell_center(sx, sy, &start.x, &start.y);
    start.theta = start_theta;
    sim_cell_center(gx, gy, &goal.x, &goal.y);
    goal.theta = 0.0f;

    sim_maze_open_cell(maze, sx, sy);
    sim_maze_open_cell(maze, gx, gy);
    sim_maze_build_segments(maze);

    amr_mission_init(&mission, &start, &goal);

    SimRobot robot = { start.x, start.y, start.theta, 0.0f, 0.0f };
    AmrPose odom = start;

    memset(out, 0, sizeof(*out));

    const float dt = 0.02f;
    const int max_steps = 6000; /* 120 s */
    float travelled = 0.0f;

    for (int step = 0; step < max_steps; ++step) {
        AmrScanPoint scan[SIM_RAYS];
        for (int i = 0; i < SIM_RAYS; ++i) {
            float a = (float)i * 6.2831853f / (float)SIM_RAYS;
            float r = sim_ray(maze, robot.x, robot.y, robot.theta + a);
            r += noise() * 0.004f;
            if (r < 0.03f) {
                r = 0.03f;
            }
            if (r > 3.95f) {
                r = 3.95f;
            }
            scan[i].angle_rad = a;
            scan[i].range_m = r;
        }

        /* wheel odometry with a small scale error and gyro bias */
        float dv = robot.v * speed_scale;
        float dw = robot.w * 1.01f + 0.0015f;
        odom.x += dv * cosf(odom.theta) * dt;
        odom.y += dv * sinf(odom.theta) * dt;
        odom.theta += dw * dt;

        amr_mission_set_odom(&mission, &odom);
        AmrCmd cmd = amr_mission_step(&mission, scan, SIM_RAYS, dt);

        float before_x = robot.x;
        float before_y = robot.y;
        sim_robot_step(&robot, cmd.v, cmd.w, dt);
        travelled += amr_hypotf(robot.x - before_x, robot.y - before_y);
        if (amr_absf(cmd.v) < 0.02f) out->zero_v_time += dt;

        if (sim_min_range(maze, robot.x, robot.y) < 0.10f) {
            out->collisions++;
        }

        if (verbose && ((step % 5) == 0 || mission.state == AMR_STATE_FAULT)) {
            printf("t=%.2f true=(%.2f,%.2f,%.2f) pose=(%.2f,%.2f,%.2f) cmd=(%.2f,%.2f) state=%s occ=%u path=%u idx=%u wp=(%.2f,%.2f) d=%u repl=%u np=%.1f\n",
                   mission.t, robot.x, robot.y, robot.theta, mission.pose.x, mission.pose.y, mission.pose.theta,
                   cmd.v, cmd.w, amr_state_name(mission.state),
                   amr_map_occupied_count(&mission.map), mission.path.count, mission.path_idx,
                   mission.path.count ? mission.path.x[mission.path_idx] : 0.0f,
                   mission.path.count ? mission.path.y[mission.path_idx] : 0.0f,
                   amr_map_xy_dist(&mission.map, mission.pose.x, mission.pose.y),
                   mission.replans, mission.no_path_timer);
        }

        if (mission.state == AMR_STATE_DONE || mission.state == AMR_STATE_FAULT) {
            if (mission.state == AMR_STATE_FAULT) {
                printf("FAULT t=%.2f pose=(%.2f,%.2f) d=%u path=%u np=%.1f diag=%d\n", mission.t,
                       mission.pose.x, mission.pose.y,
                       amr_map_xy_dist(&mission.map, mission.pose.x, mission.pose.y),
                       mission.path.count, mission.no_path_timer, amr_plan_diag);
            }
            break;
        }
    }

    out->done = (mission.state == AMR_STATE_DONE);
    out->fault = (mission.state == AMR_STATE_FAULT);
    out->exit_time = mission.exit_time;
    out->return_time = mission.return_time;
    out->path_length = travelled;
    out->replans = mission.replans;
}

static int run_grid(SimMaze *base, uint32_t seed, int stride, bool verbose)
{
    int cases = 0;
    int fails = 0;
    int over30 = 0;
    float worst_exit = 0.0f;
    float worst_return = 0.0f;
    float sum_exit = 0.0f;
    float sum_return = 0.0f;
    int exit_count = 0;

    for (int sy = 0; sy < 5; ++sy) {
        for (int sx = 0; sx < 5; ++sx) {
            for (int gy = 0; gy < 5; gy += stride) {
                for (int gx = 0; gx < 5; gx += stride) {
                    if (sx == gx && sy == gy) {
                        continue;
                    }
                    SimMaze maze = *base;
                    RunResult r;
                    run_case(&maze, sx, sy, gx, gy, 0.0f, 1.02f, verbose, &r);
                    ++cases;
                    if (!r.done) {
                        ++fails;
                        if (verbose) {
                            printf("FAIL seed=%u start=(%d,%d) goal=(%d,%d) exit=%.1f ret=%.1f coll=%d fault=%d\n",
                                   seed, sx, sy, gx, gy, r.exit_time, r.return_time, r.collisions,
                                   r.fault);
                        }
                        continue;
                    }
                    if (r.exit_time > 30.0f || r.return_time > 30.0f) {
                        ++over30;
                        if (verbose) {
                            printf("SLOW seed=%u start=(%d,%d) goal=(%d,%d) exit=%.1f ret=%.1f\n",
                                   seed, sx, sy, gx, gy, r.exit_time, r.return_time);
                        }
                    }
                    if (r.exit_time > worst_exit) {
                        worst_exit = r.exit_time;
                    }
                    if (r.return_time > worst_return) {
                        worst_return = r.return_time;
                    }
                    sum_exit += r.exit_time;
                    sum_return += r.return_time;
                    ++exit_count;
                }
            }
        }
    }

    printf("seed %u: cases=%d done=%d fails=%d over30=%d avg_exit=%.1fs avg_return=%.1fs worst_exit=%.1fs worst_return=%.1fs\n",
           seed, cases, exit_count, fails, over30,
           exit_count ? sum_exit / exit_count : 0.0f,
           exit_count ? sum_return / exit_count : 0.0f, worst_exit, worst_return);
    return (fails == 0 && over30 == 0) ? 0 : 1;
}

int main(int argc, char **argv)
{
    SimMaze maze;
    int failures = 0;

    if (argc > 1 && strcmp(argv[1], "one") == 0) {
        sim_maze_random(&maze, 7u);
        RunResult r;
        run_case(&maze, 0, 1, 2, 3, 0.0f, 1.02f, true, &r);
        printf("single run: done=%d fault=%d coll=%d exit=%.2f return=%.2f length=%.2fm\n",
               r.done, r.fault, r.collisions, r.exit_time, r.return_time, r.path_length);
        return r.done ? 0 : 1;
    }

    if (argc > 5 && strcmp(argv[1], "empty") == 0) {
        sim_maze_boundary(&maze);
        sim_maze_build_segments(&maze);
        RunResult r;
        run_case(&maze, atoi(argv[2]), atoi(argv[3]), atoi(argv[4]), atoi(argv[5]), 0.0f, 1.02f, true, &r);
        printf("empty run: done=%d fault=%d coll=%d exit=%.2f return=%.2f length=%.2fm\n",
               r.done, r.fault, r.collisions, r.exit_time, r.return_time, r.path_length);
        return r.done ? 0 : 1;
    }

    if (argc > 6 && strcmp(argv[1], "casen") == 0) {
        sim_maze_random(&maze, (uint32_t)atoi(argv[2]));
        RunResult r;
        run_case(&maze, atoi(argv[3]), atoi(argv[4]), atoi(argv[5]), atoi(argv[6]), 0.0f, 1.02f, true, &r);
        printf("casen run: done=%d fault=%d coll=%d exit=%.2f return=%.2f length=%.2fm\n",
               r.done, r.fault, r.collisions, r.exit_time, r.return_time, r.path_length);
        return r.done ? 0 : 1;
    }

    if (argc > 5 && strcmp(argv[1], "case") == 0) {
        sim_maze_random(&maze, 1u);
        RunResult r;
        run_case(&maze, atoi(argv[2]), atoi(argv[3]), atoi(argv[4]), atoi(argv[5]), 0.0f, 1.02f, true, &r);
        printf("case run: done=%d fault=%d coll=%d exit=%.2f return=%.2f length=%.2fm\n",
               r.done, r.fault, r.collisions, r.exit_time, r.return_time, r.path_length);
        return r.done ? 0 : 1;
    }

    if (argc > 2 && strcmp(argv[1], "gridv") == 0) {
        uint32_t seed = (uint32_t)atoi(argv[2]);
        sim_maze_random(&maze, seed);
        run_grid(&maze, seed, 2, true);
        return 0;
    }

    if (argc > 2 && strcmp(argv[1], "all") == 0) {
        uint32_t seed = (uint32_t)atoi(argv[2]);
        int over30 = 0;
        int fails = 0;
        sim_maze_random(&maze, seed);
        for (int sy = 0; sy < 5; ++sy) {
            for (int sx = 0; sx < 5; ++sx) {
                for (int gy = 0; gy < 5; ++gy) {
                    for (int gx = 0; gx < 5; ++gx) {
                        RunResult r;
                        if (sx == gx && sy == gy) continue;
                        SimMaze one = maze;
                        run_case(&one, sx, sy, gx, gy, 0.0f, 1.02f, false, &r);
                        if (!r.done) ++fails;
                        if (r.done && (r.exit_time > 30.0f || r.return_time > 30.0f)) ++over30;
                        printf("C %u %d %d %d %d %.2f %.2f %d %d %d %.1f %d\n", seed, sx, sy, gx, gy,
                               r.exit_time, r.return_time, r.collisions, r.done ? 1 : 0,
                               r.fault ? 1 : 0, r.zero_v_time, r.replans);
                    }
                }
            }
        }
        printf("SUM %u pairs=600 fails=%d over30=%d\n", seed, fails, over30);
        return 0;
    }

    for (uint32_t seed = 2; seed <= 6; ++seed) {
        sim_maze_random(&maze, seed);
        failures += run_grid(&maze, seed, 2, false);
    }

    printf("%s\n", failures == 0 ? "SIM ALL PASS" : "SIM FAILURES");
    return failures ? 1 : 0;
}
