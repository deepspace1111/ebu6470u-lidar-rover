#include "navigation.h"
#include <string.h>

enum { PATH_LIMIT_MM = WAYPOINT_SPACING_MM * MAX_WAYPOINTS };

static bool space(char ch) { return ch == ' ' || ch == '\t'; }
static bool digit(char ch) { return ch >= '0' && ch <= '9'; }

static const char *skip_spaces(const char *p)
{
    while (space(*p)) ++p;
    return p;
}

static bool parse_meters(const char **cursor, int32_t *mm)
{
    const char *p = *cursor;
    bool negative = *p == '-';
    int32_t meters = 0, fraction = 0;
    unsigned scale = 100;
    if (negative || *p == '+') ++p;
    if (!digit(*p)) return false;
    while (digit(*p)) {
        meters = meters * 10 + (*p++ - '0');
        if (meters > PATH_LIMIT_MM / 1000) return false;
    }
    if (*p == '.') {
        ++p;
        if (!digit(*p)) return false;
        while (digit(*p) && scale) {
            fraction += (*p++ - '0') * (int32_t)scale;
            scale /= 10;
        }
        if (digit(*p)) return false;
    }
    *mm = meters * 1000 + fraction;
    if (*mm > PATH_LIMIT_MM) return false;
    if (negative) *mm = -*mm;
    *cursor = p;
    return true;
}

static bool parse_line(const char *line, NavCommand *command)
{
    const char *p = skip_spaces(line);
#ifdef BLOCK4_REAL_DRIVE
    if (strcmp(p, "PING") == 0) {
        command->kind = NAV_HEARTBEAT;
        return true;
    }
#endif
    if (strncmp(p, "STOP", 4) == 0 && *skip_spaces(p + 4) == '\0') {
        command->kind = NAV_STOP;
        command->target = (NavPoint){0, 0};
        return true;
    }
    if (strncmp(p, "TARGET", 6) != 0 || !space(p[6])) return false;
    p = skip_spaces(p + 6);
    if (!parse_meters(&p, &command->target.x) || !space(*p)) return false;
    p = skip_spaces(p);
    if (!parse_meters(&p, &command->target.y) || *skip_spaces(p)) return false;
    command->kind = NAV_TARGET;
    return true;
}

void nav_parser_gap(NavParser *parser)
{
    parser->used = 0;
    parser->discard = true;
}

NavParseResult nav_parser_feed(NavParser *parser, uint8_t byte, NavCommand *command)
{
    NavParseResult result = NAV_PARSE_PENDING;
    if (byte == '\r' || byte == '\n') {
        if (parser->discard) {
            result = NAV_PARSE_INVALID;
        } else if (parser->used) {
            parser->line[parser->used] = '\0';
            if (*skip_spaces(parser->line))
                result = parse_line(parser->line, command) ? NAV_PARSE_VALID : NAV_PARSE_INVALID;
        }
        parser->used = 0;
        parser->discard = false;
    } else if (!parser->discard) {
        if ((byte != '\t' && (byte < 32u || byte > 126u)) ||
            parser->used == sizeof parser->line - 1u)
            nav_parser_gap(parser);
        else
            parser->line[parser->used++] = (char)byte;
    }
    return result;
}

static bool append_leg(NavPath *path, NavPoint start, NavPoint target)
{
    const int64_t wide_dx = (int64_t)target.x - start.x;
    const int64_t wide_dy = (int64_t)target.y - start.y;
    int32_t dx, dy, distance_sq;
    unsigned segments = 0;
    if (wide_dx < -PATH_LIMIT_MM || wide_dx > PATH_LIMIT_MM ||
        wide_dy < -PATH_LIMIT_MM || wide_dy > PATH_LIMIT_MM) return false;
    dx = (int32_t)wide_dx;
    dy = (int32_t)wide_dy;
    distance_sq = dx * dx + dy * dy;
    if (distance_sq > PATH_LIMIT_MM * PATH_LIMIT_MM) return false;
    while ((uint32_t)distance_sq > (segments * WAYPOINT_SPACING_MM) *
                                   (segments * WAYPOINT_SPACING_MM))
        ++segments;
    if (segments > MAX_WAYPOINTS - path->count) return false;
    for (unsigned i = 1; i <= segments; ++i) {
        NavPoint *point = &path->points[path->count++];
        point->x = start.x + dx * (int32_t)i / (int32_t)segments;
        point->y = start.y + dy * (int32_t)i / (int32_t)segments;
    }
    return true;
}

void nav_make_path(NavPoint start, const NavCommand *command, NavPath *path)
{
    memset(path, 0, sizeof *path);
    path->revision = command->revision;
    path->target = command->target;
    path->state = NAV_PATH_OUT_OF_RANGE;
    if (command->kind == NAV_STOP) {
        path->state = NAV_PATH_STOPPED;
        return;
    }
#ifdef BLOCK4_REAL_DRIVE
    if (command->target.y < 0 || command->target.y > 1400 ||
        command->target.x < -700 || command->target.x > 700 ||
        (command->target.x != 0 && command->target.y != 700)) return;
    if ((command->target.x != 0 && (start.y < 665 || start.y > 735)) ||
        ((start.x > 35 || start.x < -35) && command->target.y != 700)) {
        const NavPoint junction = { 0, 700 };
        if (!append_leg(path, start, junction)) return;
        path->turn_at = path->count;
        start = junction;
    }
#endif
    if (append_leg(path, start, command->target)) path->state = NAV_PATH_READY;
    else path->count = 0;
}

void nav_follow_wait(NavFollower *follow, uint32_t revision)
{
    follow->path.revision = revision;
    follow->path.count = 0;
    follow->reached = 0;
    follow->loaded = false;
    follow->state = NAV_WAIT_PATH;
}

void nav_follow_load(NavFollower *follow, const NavPath *path)
{
    if (path->revision != follow->path.revision) return;
    follow->path = *path;
    follow->reached = 0;
    follow->loaded = true;
    switch (path->state) {
    case NAV_PATH_STOPPED:
        follow->state = NAV_STOPPED;
        break;
    case NAV_PATH_OUT_OF_RANGE:
        follow->state = NAV_OUT_OF_RANGE;
        break;
    case NAV_PATH_READY:
        follow->state = path->count ? NAV_TRACKING : NAV_ARRIVED;
        break;
    }
}

static bool waypoint_reached(NavPoint pose, NavPoint waypoint)
{
#ifdef BLOCK4_REAL_DRIVE
    const int64_t tolerance_mm = 35;
#else
    const int64_t tolerance_mm = 5;
#endif
    int64_t dx = (int64_t)waypoint.x - pose.x;
    int64_t dy = (int64_t)waypoint.y - pose.y;
    if (dx < -tolerance_mm || dx > tolerance_mm || dy < -tolerance_mm || dy > tolerance_mm)
        return false;
    return dx * dx + dy * dy <= tolerance_mm * tolerance_mm;
}

bool nav_follow_update(NavFollower *follow, NavPoint pose, NavPoint *waypoint)
{
    if (follow->state != NAV_TRACKING) return false;
    while (follow->reached < follow->path.count) {
        *waypoint = follow->path.points[follow->reached];
        if (!waypoint_reached(pose, *waypoint)) return true;
        ++follow->reached;
    }
    follow->state = NAV_ARRIVED;
    return false;
}

const char *nav_follow_state_name(NavFollowState state)
{
    switch (state) {
    case NAV_IDLE: return "IDLE";
    case NAV_WAIT_PATH: return "WAIT_PATH";
    case NAV_TRACKING: return "TRACKING";
    case NAV_ARRIVED: return "ARRIVED";
    case NAV_STOPPED: return "STOPPED";
    case NAV_OUT_OF_RANGE: return "OUT_OF_RANGE";
    case NAV_DISARMED: return "DISARMED";
    case NAV_ARMED: return "ARMED";
    }
    return "UNKNOWN";
}
