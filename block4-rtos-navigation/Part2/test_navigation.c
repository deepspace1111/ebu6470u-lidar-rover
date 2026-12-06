#include "navigation.h"
#include <assert.h>
#include <stdio.h>

static NavParseResult feed(NavParser *parser, const char *text, NavCommand *command)
{
    NavParseResult last = NAV_PARSE_PENDING;
    for (; *text; ++text) {
        NavParseResult result = nav_parser_feed(parser, (uint8_t)*text, command);
        if (result != NAV_PARSE_PENDING) last = result;
    }
    return last;
}

static void check_path(const char *line, int32_t x, int32_t y, unsigned count)
{
    NavParser parser = {0};
    NavCommand command = {0};
    NavPath path;
    const NavPoint origin = {0, 0};
    assert(feed(&parser, line, &command) == NAV_PARSE_VALID);
    assert(command.kind == NAV_TARGET && command.target.x == x && command.target.y == y);
    command.revision = 7;
    nav_make_path(origin, &command, &path);
    assert(path.revision == 7 && path.state == NAV_PATH_READY && path.count == count);
    if (count) assert(path.points[count - 1].x == x && path.points[count - 1].y == y);
    NavPoint previous = origin;
    for (unsigned i = 0; i < count; ++i) {
        int32_t dx = path.points[i].x - previous.x;
        int32_t dy = path.points[i].y - previous.y;
        assert(dx * dx + dy * dy <= 102 * 102);
        previous = path.points[i];
    }
}

static void check_tracking(void)
{
    NavFollower follower = {0};
    NavPoint waypoint;
    NavCommand command = { .kind = NAV_TARGET, .target = {200, 0}, .revision = 1 };
    NavPath path;

    assert(follower.state == NAV_IDLE);
    nav_follow_wait(&follower, 1);
    nav_make_path((NavPoint){0, 0}, &command, &path);
    nav_follow_load(&follower, &path);
    assert(follower.state == NAV_TRACKING && follower.path.count == 2);
    assert(nav_follow_update(&follower, (NavPoint){0, 0}, &waypoint) && waypoint.x == 100);
    assert(nav_follow_update(&follower, (NavPoint){95, 4}, &waypoint) && waypoint.x == 100);
    assert(nav_follow_update(&follower, (NavPoint){96, 3}, &waypoint) && waypoint.x == 200);
    assert(follower.reached == 1);
    assert(!nav_follow_update(&follower, (NavPoint){195, 0}, &waypoint));
    assert(follower.state == NAV_ARRIVED && follower.reached == 2);

    nav_follow_wait(&follower, 2);
    nav_follow_load(&follower, &path);
    assert(follower.state == NAV_WAIT_PATH && !follower.loaded);
    assert(!nav_follow_update(&follower, (NavPoint){195, 0}, &waypoint));
    command.revision = 2;
    nav_make_path((NavPoint){195, 0}, &command, &path);
    nav_follow_load(&follower, &path);
    assert(follower.state == NAV_TRACKING && follower.path.count == 1);
    nav_follow_wait(&follower, 3);
    command.revision = 3;
    command.kind = NAV_STOP;
    nav_make_path((NavPoint){195, 0}, &command, &path);
    nav_follow_load(&follower, &path);
    assert(follower.state == NAV_STOPPED && follower.path.count == 0);
    assert(!nav_follow_update(&follower, (NavPoint){195, 0}, &waypoint));
}

int main(void)
{
    NavParser parser = {0};
    NavCommand command = {0};
    NavPath path;
    const NavPoint origin = {0, 0};

    check_path("TARGET 0 1.40\r\n", 0, 1400, 14);
    check_path("TARGET -0.7 +0.7\n", -700, 700, 10);
    check_path("TARGET\t0.70 -0.70\n", 700, -700, 10);
    check_path("TARGET 0 0\n", 0, 0, 0);
    check_path("TARGET 3.200 0\n", 3200, 0, MAX_WAYPOINTS);
    assert(feed(&parser, "TARGET 3.201 0\n", &command) == NAV_PARSE_INVALID);
    assert(feed(&parser, "TARGET 3 3\n", &command) == NAV_PARSE_VALID);
    nav_make_path(origin, &command, &path);
    assert(path.state == NAV_PATH_OUT_OF_RANGE && !path.count);
    assert(feed(&parser, "TARGET NaN 0\n", &command) == NAV_PARSE_INVALID);
    assert(feed(&parser, "TARGET 0.7000 0\n", &command) == NAV_PARSE_INVALID);
    assert(feed(&parser, "TARGET 1 0 extra\n", &command) == NAV_PARSE_INVALID);
    assert(feed(&parser, "TARGET 0000000000000000000000000000000000 1\n", &command)
           == NAV_PARSE_INVALID);
    assert(feed(&parser, "TARGET 0 ", &command) == NAV_PARSE_PENDING);
    nav_parser_gap(&parser);
    assert(feed(&parser, "1.40\n", &command) == NAV_PARSE_INVALID);
    assert(feed(&parser, " STOP \r\n", &command) == NAV_PARSE_VALID);
    nav_make_path(origin, &command, &path);
    assert(path.state == NAV_PATH_STOPPED && !path.count);
    check_tracking();
    puts("PASS: target parsing, path bounds, endpoints, STOP, RX resynchronization and tracking states");
    return 0;
}
