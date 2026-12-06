#include "drive_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void check_route(NavPoint goal, NavPoint corner)
{
    NavCommand command = { .kind = NAV_TARGET, .target = goal, .revision = 1 };
    NavPath route;
    NavFollower follower = {0};
    NavPoint point;
    nav_make_path((NavPoint){0, 0}, &command, &route);
    assert(route.state == NAV_PATH_READY && route.count == 14);
    assert(route.turn_at == (goal.x ? 7u : 0u));
    assert(route.points[6].x == corner.x && route.points[6].y == corner.y);
    assert(route.points[13].x == goal.x && route.points[13].y == goal.y);
    nav_follow_wait(&follower, 1);
    nav_follow_load(&follower, &route);
    assert(nav_follow_update(&follower, (NavPoint){0, 0}, &point));
    for (unsigned i = 0; i < route.count; ++i)
        assert(nav_follow_update(&follower, route.points[i], &point) == (i + 1 < route.count));
    assert(follower.state == NAV_ARRIVED);
    command.kind = NAV_STOP;
    command.revision = 2;
    nav_make_path(goal, &command, &route);
    nav_follow_wait(&follower, 2);
    nav_follow_load(&follower, &route);
    assert(!nav_follow_update(&follower, goal, &point) && follower.state == NAV_STOPPED);
}

int main(void)
{
    DrivePose pose;
    DriveControl pid = {0};
    DriveDuty duty;
    NavCommand command = { .kind = NAV_TARGET, .target = {700, -700} };
    NavPath route;
    check_route((NavPoint){0, 1400}, (NavPoint){0, 700});
    check_route((NavPoint){-700, 700}, (NavPoint){0, 700});
    check_route((NavPoint){700, 700}, (NavPoint){0, 700});
    nav_make_path((NavPoint){0, 0}, &command, &route);
    assert(route.state == NAV_PATH_OUT_OF_RANGE);

    drive_pose_reset(&pose, 17300);
    drive_pose_step(&pose, -633, 631, 17300);
    assert(fabsf(pose.x) < 0.1f && fabsf(pose.y - 100.0f) < 0.1f);
    drive_pose_step(&pose, 0, 0, -9700);
    drive_pose_step(&pose, -633, 631, -9700);
    assert(fabsf(pose.x + 100.0f) < 0.1f && fabsf(pose.y - 100.0f) < 0.1f);

    drive_pose_reset(&pose, 0);
    duty = drive_follow(&pid, &pose, (NavPoint){0, 100}, true, 0, 0, 10);
    assert(duty.left == DRIVE_MAX_DUTY_PERMILLE && duty.right == duty.left);
    for (unsigned i = 0; i < 12; ++i)
        duty = drive_follow(&pid, &pose, (NavPoint){0, 100}, true, -16, 4, 10);
    assert(duty.left > duty.right && duty.right >= 0 && duty.left <= DRIVE_MAX_DUTY_PERMILLE);
    pid = (DriveControl){0};
    duty = drive_follow(&pid, &pose, (NavPoint){100, 0}, false, 0, 0, 10);
    assert(duty.left > 0 && duty.left <= DRIVE_MAX_DUTY_PERMILLE && duty.right == -duty.left);
    pid = (DriveControl){0};
    duty = drive_follow(&pid, &pose, (NavPoint){-100, 0}, false, 0, 0, 10);
    assert(duty.right > 0 && duty.right <= DRIVE_MAX_DUTY_PERMILLE && duty.left == -duty.right);

    pid = (DriveControl){ .left.rate_mm_s = 75.0f, .right.rate_mm_s = 75.0f };
    DriveControl stopping = pid;
    DriveDuty cruise = drive_follow(&pid, &pose, (NavPoint){0, 36}, true, -5, 5, 10);
    duty = drive_follow(&stopping, &pose, (NavPoint){0, 36}, false, -5, 5, 10);
    assert(cruise.left > duty.left && cruise.right > duty.right);
    puts("PASS: routes, corner slowdown, STOP, odometry, wheel speeds, direction and duty limit");
    return 0;
}
