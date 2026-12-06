#include "maze_runtime.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static MazeScan collecting, complete, published;
static uint32_t sequence, started_at;
static uint16_t previous_angle;
static bool have_angle, collecting_turn, pending;

void maze_scan_point(const LidarPoint *point, uint32_t tick)
{
    unsigned angle = point->angle_q6;
    if (have_angle && previous_angle > 19200u && angle < 3840u) {
        if (collecting_turn && tick - started_at >= 40u && tick - started_at <= 250u) {
            complete = collecting;
            if (++sequence == 0u) ++sequence;
            complete.sequence = sequence;
            complete.tick = tick;
            pending = true;
        }
        memset(&collecting, 0, sizeof collecting);
        started_at = tick;
        collecting_turn = true;
    }
    previous_angle = (uint16_t)angle;
    have_angle = true;
    if (!collecting_turn) return;

    MazeRay *ray = &collecting.rays[angle / 320u];
    if (point->distance_q2 >= 4u * maze_config.min_return_mm &&
            (!ray->distance_q2 || point->distance_q2 < ray->distance_q2))
        *ray = (MazeRay){point->angle_q6, point->distance_q2};
}

void maze_scan_publish(void)
{
    if (!pending) return;
    taskENTER_CRITICAL();
    published = complete;
    taskEXIT_CRITICAL();
    pending = false;
}

void maze_scan_clear(void)
{
    have_angle = collecting_turn = pending = false;
    taskENTER_CRITICAL();
    published.sequence = 0;
    taskEXIT_CRITICAL();
}

void maze_scan_get(MazeScan *scan)
{
    taskENTER_CRITICAL();
    *scan = published;
    taskEXIT_CRITICAL();
}
