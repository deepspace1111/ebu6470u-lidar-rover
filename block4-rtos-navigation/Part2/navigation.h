#ifndef BLOCK4_NAVIGATION_H
#define BLOCK4_NAVIGATION_H

#include <stdbool.h>
#include <stdint.h>

enum { WAYPOINT_SPACING_MM = 100, MAX_WAYPOINTS = 32 };

typedef struct { int32_t x, y; } NavPoint;
typedef enum { NAV_TARGET, NAV_STOP, NAV_HEARTBEAT } NavCommandKind;
typedef struct { NavCommandKind kind; NavPoint target; uint32_t revision; } NavCommand;

typedef enum { NAV_PATH_READY, NAV_PATH_STOPPED, NAV_PATH_OUT_OF_RANGE } NavPathState;
typedef struct {
    uint32_t revision;
    NavPathState state;
    NavPoint target;
    unsigned count;
    unsigned turn_at; /* One-based waypoint number, or zero for a straight path. */
    NavPoint points[MAX_WAYPOINTS];
} NavPath;

typedef enum {
    NAV_IDLE, NAV_WAIT_PATH, NAV_TRACKING, NAV_ARRIVED, NAV_STOPPED, NAV_OUT_OF_RANGE,
    NAV_DISARMED, NAV_ARMED
} NavFollowState;
typedef struct {
    NavPath path;
    unsigned reached;
    NavFollowState state;
    bool loaded;
} NavFollower;

typedef enum { NAV_PARSE_PENDING, NAV_PARSE_VALID, NAV_PARSE_INVALID } NavParseResult;
typedef struct { char line[40]; unsigned used; bool discard; } NavParser;

void nav_parser_gap(NavParser *parser);
NavParseResult nav_parser_feed(NavParser *parser, uint8_t byte, NavCommand *command);
void nav_make_path(NavPoint start, const NavCommand *command, NavPath *path);
void nav_follow_wait(NavFollower *follow, uint32_t revision);
void nav_follow_load(NavFollower *follow, const NavPath *path);
bool nav_follow_update(NavFollower *follow, NavPoint pose, NavPoint *waypoint);
const char *nav_follow_state_name(NavFollowState state);

#endif
