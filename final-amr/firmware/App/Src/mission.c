#include "mission.h"

#include <math.h>
#include <string.h>

static float dist_pose(float ax, float ay, float bx, float by)
{
    return amr_hypotf(ax - bx, ay - by);
}

const char *amr_state_name(AmrState state)
{
    switch (state) {
    case AMR_STATE_BOOT:
        return "BOOT";
    case AMR_STATE_TO_EXIT:
        return "TO_EXIT";
    case AMR_STATE_RETURN:
        return "RETURN";
    case AMR_STATE_DONE:
        return "DONE";
    case AMR_STATE_FAULT:
        return "FAULT";
    default:
        return "?";
    }
}

void amr_mission_init(AmrMission *m, const AmrPose *start, const AmrPose *goal)
{
    memset(m, 0, sizeof(*m));
    m->start = *start;
    m->goal = *goal;
    m->pose = *start;
    m->odom = *start;
    m->last_odom = *start;
    m->state = AMR_STATE_TO_EXIT;
    m->replan_now = true;
}

void amr_mission_set_odom(AmrMission *m, const AmrPose *odom)
{
    m->odom = *odom;
}

static bool plan_path_to(AmrMission *m, float tx, float ty, bool allow_unknown)
{
    if (amr_plan_path(&m->map, m->pose.x, m->pose.y, tx, ty, allow_unknown, &m->path)) {
        m->path_idx = 0;
        m->replans++;
        return true;
    }
    m->path.count = 0;
    m->path_idx = 0;
    return false;
}

static bool plan_with_frontier(AmrMission *m, float tx, float ty, bool allow_unknown)
{
    amr_map_rebuild_distance(&m->map);
    if (plan_path_to(m, tx, ty, allow_unknown)) {
        return true;
    }
    float fx = 0.0f;
    float fy = 0.0f;
    if (amr_map_frontier(&m->map, m->pose.x, m->pose.y, tx, ty, &fx, &fy)) {
        /* Drive to the frontier over cells that are already known to be free.
         * A frontier cell is known free by definition, so this always keeps
         * the route inside observed corridor. */
        return plan_path_to(m, fx, fy, false);
    }
    return false;
}

static bool path_target(AmrMission *m, float *tx, float *ty)
{
    if (m->path.count == 0) return false;

    /* Progress index only moves forward: once a vertex has been passed it is
     * never a target again, which is what stops the base from dithering
     * between two neighbouring cells after every replan. */
    while (m->path_idx + 1u < m->path.count &&
           dist_pose(m->pose.x, m->pose.y, m->path.x[m->path_idx], m->path.y[m->path_idx]) < 0.25f) {
        ++m->path_idx;
    }

    /* Carrot: first vertex at least 0.40 m ahead of the base. */
    uint16_t j = m->path_idx;
    for (uint16_t i = m->path_idx; i < m->path.count; ++i) {
        j = i;
        if (dist_pose(m->pose.x, m->pose.y, m->path.x[i], m->path.y[i]) >= 0.40f) {
            break;
        }
    }
    *tx = m->path.x[j];
    *ty = m->path.y[j];
    return true;
}

AmrCmd amr_mission_step(AmrMission *m, const AmrScanPoint *scan, int count, float dt)
{
    AmrCmd cmd = { 0.0f, 0.0f };
    m->t += dt;
    m->replan_timer += dt;
    m->map_timer += dt;
    bool do_map = m->map_timer >= 0.10f;
    if (do_map) {
        m->map_timer = 0.0f;
    }

    /* Localisation: odometry prediction refined by scan matching. */
    float dx = m->odom.x - m->last_odom.x;
    float dy = m->odom.y - m->last_odom.y;
    float dth = amr_wrap_pi(m->odom.theta - m->last_odom.theta);

    AmrPose predicted;
    predicted.x = m->pose.x + dx;
    predicted.y = m->pose.y + dy;
    predicted.theta = amr_wrap_pi(m->pose.theta + dth);
    m->last_odom = m->odom;

    bool icp_gate = (amr_absf(m->last_cmd.v) > 0.05f) && (amr_absf(m->last_cmd.w) < 0.40f);
    if (do_map && icp_gate && amr_map_occupied_count(&m->map) > 40) {
        AmrIcpResult icp;
        float keep_x = predicted.x;
        float keep_y = predicted.y;
        float keep_th = predicted.theta;
        if (amr_icp_update(&m->map, scan, count, &predicted, &icp)) {
            m->pose = predicted;
            m->icp = icp;
        } else {
            m->pose.x = keep_x;
            m->pose.y = keep_y;
            m->pose.theta = keep_th;
            m->icp = icp;
        }
    } else {
        m->pose = predicted;
        m->icp.valid = false;
    }

    /* Mapping runs at 10 Hz; the control loop may call this faster. */
    if (do_map) {
        amr_map_integrate_scan(&m->map, m->pose.x, m->pose.y, m->pose.theta, scan, count);
        m->map_updates++;
    }

    /* Sector ranges for the steering gates, kept for the telemetry line. */
    float front = 3.9f;
    float left = 3.9f;
    float right = 3.9f;
    for (int i = 0; i < count; ++i) {
        float a = amr_wrap_pi(scan[i].angle_rad);
        float r = scan[i].range_m;
        if (r <= 0.01f || r >= 3.9f) {
            continue;
        }
        if (amr_absf(a) < 0.35f && r < front) {
            front = r;
        }
        if (a > 0.40f && a < 1.75f && r < left) {
            left = r;
        }
        if (a < -0.40f && a > -1.75f && r < right) {
            right = r;
        }
    }
    m->dbg_front = front;
    m->dbg_left = left;
    m->dbg_right = right;

    /* Arrival checks. Reaching the exit ends the run: driving back to the start
     * only burns the time budget and drags the map away from the exit. */
    if (m->state == AMR_STATE_TO_EXIT &&
        dist_pose(m->pose.x, m->pose.y, m->goal.x, m->goal.y) < AMR_GOAL_TOL_M) {
        m->exit_reached = true;
        m->exit_time = m->t;
        m->return_time = 0.0f;
        m->state = AMR_STATE_DONE;
        m->path.count = 0;
        m->last_cmd = cmd;
        return cmd;
    }
    if (m->state == AMR_STATE_RETURN &&
        dist_pose(m->pose.x, m->pose.y, m->start.x, m->start.y) < AMR_GOAL_TOL_M) {
        m->return_time = m->t - m->exit_time;
        m->state = AMR_STATE_DONE;
        return cmd;
    }
    if (m->state == AMR_STATE_FAULT || m->state == AMR_STATE_DONE) {
        return cmd;
    }

    /* Planning. Give the first scans time to land: planning on an empty map
     * produces a straight line through unmapped walls. A plan is refreshed
     * only on an event (no plan yet, blocked, stuck, arena changed) because a
     * maze does not move, and each refresh costs a turn on the spot. */
    bool need_plan = ((m->path.count == 0) || m->replan_now ||
                      (m->replan_timer >= AMR_REPLAN_PERIOD)) &&
                     (m->map_updates >= 10u);

    if (m->path.count > 0 && m->path_idx + 1 >= m->path.count) {
        float remain = dist_pose(m->pose.x, m->pose.y,
                                 m->path.x[m->path.count - 1], m->path.y[m->path.count - 1]);
        if (remain < AMR_WAYPOINT_TOL_M) {
            need_plan = true;
        }
    }

    if (need_plan) {
        m->replan_timer = 0.0f;
        m->replan_now = false;
        bool ok = false;
        if (m->state == AMR_STATE_TO_EXIT) {
            /* Only corridors that are already known to be free may be used.
             * Optimistic planning through unseen space is what sent the base
             * diagonally into wall corners at the start of every run. */
            ok = plan_with_frontier(m, m->goal.x, m->goal.y, false);
        } else if (m->state == AMR_STATE_RETURN) {
            ok = plan_with_frontier(m, m->start.x, m->start.y, false);
        }
        if (!ok) {
            m->no_path_timer += dt;
            if (m->no_path_timer > 2.0f) {
                m->state = AMR_STATE_FAULT;
            }
        } else {
            m->no_path_timer = 0.0f;
        }
    }

    if (m->path.count == 0) {
        cmd.v = 0.0f;
        cmd.w = 0.0f; /* the LiDAR is 360 degrees: turning only smears the map */
        m->last_cmd = cmd;
        return cmd;
    }

    float tx = 0.0f;
    float ty = 0.0f;
    if (!path_target(m, &tx, &ty)) {
        cmd.v = 0.0f;
        cmd.w = 0.0f;
        m->last_cmd = cmd;
        return cmd;
    }

    float bearing = atan2f(ty - m->pose.y, tx - m->pose.x);
    float heading_error = amr_wrap_pi(bearing - m->pose.theta);
    float target_dist = dist_pose(m->pose.x, m->pose.y, tx, ty);

    /* Pure pursuit with a short lookahead keeps the cut inside the planned
     * corridor; a front-sector gate stops the base before it touches a wall. */

    /* Never chase a waypoint behind the base: rotating in place is both
     * faster and safer than creeping round a circle. This must run before the
     * front gate, otherwise a 180 degree turn looks like a blocked corridor. */
    if (amr_absf(heading_error) > 1.10f) {
        cmd.v = 0.0f;
        cmd.w = amr_clampf(2.6f * heading_error, -2.2f, 2.2f);
        m->last_cmd = cmd;
        return cmd;
    }

    /* Gap steering: pick the free bearing that is both wide open and close to
     * where the plan wants us to go. Evaluating a fixed bearing set every tick
     * is stable, unlike flipping between the two side ranges, which alternates
     * as soon as the base has turned half a right angle. */
    float best_score = -1.0e9f;
    float best_ang = 0.0f;
    float best_clear = 0.0f;
    for (int s = 0; s < 24; ++s) {
        float ang = -3.14159265f + ((float)s + 0.5f) * (6.2831853f / 24.0f);
        float clear = 3.9f;
        for (int i = 0; i < count; ++i) {
            float a = amr_wrap_pi(scan[i].angle_rad);
            float r = scan[i].range_m;
            if (r <= 0.01f || r >= 3.9f) {
                continue;
            }
            if (amr_absf(amr_wrap_pi(a - ang)) < 0.14f && r < clear) {
                clear = r;
            }
        }
        if (clear < 0.30f) {
            continue;
        }
        float score = clear - 0.70f * amr_absf(amr_wrap_pi(ang - (m->pose.theta + heading_error)));
        if (score > best_score) {
            best_score = score;
            best_ang = ang;
            best_clear = clear;
        }
    }

    if (front < 0.25f && best_score > -1.0e8f) {
        float escape_err = amr_wrap_pi(best_ang - m->pose.theta);
        cmd.w = amr_clampf(2.2f * escape_err, -2.2f, 2.2f);
        cmd.v = (amr_absf(escape_err) < 0.30f && best_clear > 0.55f) ? 0.12f : 0.0f;
        m->block_timer += dt;
        if (m->block_timer > 1.5f) {
            m->block_timer = 0.0f;
            m->replan_now = true;
        }
        m->last_cmd = cmd;
        return cmd;
    }
    m->block_timer = 0.0f;
    m->blocking = false;

    float v_des = 1.6f * target_dist + 0.05f;
    float v_cap = 0.50f;
    if (amr_absf(heading_error) > 0.55f) {
        /* Turn on the spot while the bearing is far off; creeping round a wide
         * arc is what puts the bumper into the corridor walls. */
        v_cap = 0.0f;
    }
    if (v_des > v_cap) {
        v_des = v_cap;
    }
    if (front < 0.40f) {
        v_des *= amr_clampf((front - 0.20f) / 0.20f, 0.0f, 1.0f);
    }
    cmd.v = v_des;
    cmd.w = amr_clampf(2.2f * heading_error, -1.6f, 1.6f);

    /* Side scrape guard: in a 70 cm corridor the plan runs close to the walls,
     * and a small localisation bias is enough to rub along one of them. Nudge
     * the heading away and crawl until the flank opens up. */
    {
        float flank = left < right ? left : right;
        if (flank < 0.19f && amr_absf(heading_error) < 0.60f) {
            cmd.w = amr_clampf(cmd.w + ((left > right) ? 0.55f : -0.55f), -1.8f, 1.8f);
            if (cmd.v > 0.14f) {
                cmd.v = 0.14f;
            }
        }
    }

    if (cmd.v < 0.05f && front > 0.30f) {
        m->stuck_timer += dt;
        if (m->stuck_timer > 1.2f) {
            m->stuck_timer = 0.0f;
            m->replan_now = true;
        }
    } else {
        m->stuck_timer = 0.0f;
    }

    m->last_cmd = cmd;
    return cmd;
}
