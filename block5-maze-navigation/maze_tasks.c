#include "maze_runtime.h"
#include "navigation_tasks.h"
#include "drive_control.h"
#include "rtos_period.h"
#include "serial_sensors.h"
#include "FreeRTOS.h"
#include "task.h"

enum {
    RX_GAP = 256, PERIOD_MS = 10, SCAN_DEADLINE_MS = 260, SETTLE_MS = 240,
    MOVE_LIMIT_MS = 18000, RUN_LIMIT_MS = 600000
};
typedef enum { PARKED, SENSE, ROTATE, ALIGN, ADVANCE, FINISHED, HALTED } Phase;
static const char *const phase_names[] = {
    "LOCKED", "SCAN", "TURN", "ALIGN", "DRIVE", "EXIT", "STOP"
};
static const int8_t dx[] = {0, 1, 0, -1}, dy[] = {1, 0, -1, 0};
static const float yaw[] = {0.0f, -1.57079633f, 3.14159265f, 1.57079633f};

static osMessageQueueId_t rx_queue;
static bool rx_gap, have_contact, imu_valid;
static uint32_t contact_tick, stop_sequence, imu_tick;
static int16_t imu_heading;
static NavTrackingStatus tracking;
static MazeObservation latest_observation;
static Phase latest_phase;
static uint16_t cells_seen;
static const char *latest_reason = "BOOT";
volatile uint32_t nav_rx_faults, nav_rejected, nav_queue_drops, nav_accepted;

static float magnitude(float n) { return n >= 0 ? n : -n; }

static float limit(float n, float bound)
{
    if (n < -bound) return -bound;
    return n > bound ? bound : n;
}

static float angle_error(float goal, float actual)
{
    float error = goal - actual;
    if (error > 3.14159265f) error -= 6.28318531f;
    if (error < -3.14159265f) error += 6.28318531f;
    return error;
}

static uint8_t rotate_mask(unsigned mask, unsigned heading)
{
    return (uint8_t)(((mask << heading) | (mask >> (4u - heading))) & 15u);
}

void navigation_heading(int16_t centidegrees, uint32_t tick, bool valid)
{
    taskENTER_CRITICAL();
    imu_heading = centidegrees;
    imu_tick = tick;
    imu_valid = valid;
    taskEXIT_CRITICAL();
}

void navigation_rx_isr(uint8_t byte, bool fault)
{
    uint16_t event = byte | (rx_gap ? RX_GAP : 0u);
    if (fault || osMessageQueuePut(rx_queue, &event, 0, 0) != osOK) {
        ++nav_rx_faults;
        rx_gap = true;
    } else {
        rx_gap = false;
    }
}

static void receive_commands(void *argument)
{
    NavParser parser = {0};
    (void)argument;
    bluetooth_rx_enable();
    for (;;) {
        uint16_t event;
        NavCommand command;
        configASSERT(osMessageQueueGet(rx_queue, &event, NULL, osWaitForever) == osOK);
        if (event & RX_GAP) nav_parser_gap(&parser);
        NavParseResult result = nav_parser_feed(&parser, (uint8_t)event, &command);
        if (result == NAV_PARSE_PENDING) continue;
        if (result == NAV_PARSE_INVALID || command.kind == NAV_TARGET) {
            ++nav_rejected;
            continue;
        }
        taskENTER_CRITICAL();
        contact_tick = osKernelGetTickCount();
        have_contact = true;
        if (command.kind == NAV_STOP) ++stop_sequence;
        taskEXIT_CRITICAL();
        ++nav_accepted;
    }
}

static NavPoint target_for(const MazeMove *move)
{
    int x = (int)move->x - maze_config.entry_column, y = move->y;
    if (move->action == MAZE_EXIT) {
        x += dx[move->direction];
        y += dy[move->direction];
    }
    return (NavPoint){x * maze_config.cell_mm, y * maze_config.cell_mm};
}

static void explore(void *argument)
{
    static Maze maze;
    static MazeScan scan;
    DrivePose pose = {0};
    DriveControl control = {0};
    DriveDuty last_duty = {0};
    MazeObservation observed = {0};
    MazeMove move = {0};
    NavPoint target = {0};
    Phase phase = PARKED;
    uint32_t deadline = osKernelGetTickCount(), previous = deadline, phase_tick = deadline;
    uint32_t last_e1 = deadline, last_e2 = deadline, run_tick = 0;
    uint32_t handled_stop = 0, button_stop = 0, pressed_at = 0, scan_sequence = 0;
    uint32_t revision = 0, cycles = 0, max_gap = 0;
    bool button_was_down = true, start_press = false;
    const bool configured = maze_config_valid(&maze_config);
    const char *reason = configured ? "READY" : "CALIBRATION";
    (void)argument;

    for (;;) {
        uint32_t now = osKernelGetTickCount(), gap = now - previous;
        uint32_t stop, last_ping;
        bool link, heading_ready;
        int16_t heading;
        int32_t e1, e2;
        DriveDuty duty = {0};
        previous = now;
        ++cycles;
        if (gap > max_gap) max_gap = gap;
        taskENTER_CRITICAL();
        stop = stop_sequence;
        last_ping = contact_tick;
        link = have_contact;
        heading_ready = imu_valid && now - imu_tick <= 100u;
        heading = imu_heading;
        taskEXIT_CRITICAL();
        link = link && now - last_ping <= 750u;
        maze_scan_get(&scan);
        bool scan_ready = scan.sequence && now - scan.tick <= SCAN_DEADLINE_MS;
        if (scan_ready && scan.sequence != scan_sequence) {
            observed = maze_observe(&scan, &maze_config);
            scan_sequence = scan.sequence;
        } else if (!scan_ready) {
            observed = (MazeObservation){0};
            scan_sequence = 0;
        }
        drive_read_wheels(&e1, &e2);
        bool feedback = heading_ready && e1 >= -250 && e1 <= 250 && e2 >= -250 && e2 <= 250;
        bool active = phase >= SENSE && phase <= ADVANCE;
        if (active && feedback) drive_pose_step(&pose, e1, e2, heading);
        if (e1 || !last_duty.right) last_e1 = now;
        if (e2 || !last_duty.left) last_e2 = now;

        bool button = drive_button_down();
        if (button && !button_was_down) {
            pressed_at = now;
            button_stop = stop;
            start_press = !active;
        }
        if (active && (button || handled_stop != stop || !feedback || !scan_ready || !link ||
                       gap > 40u || now - run_tick > RUN_LIMIT_MS ||
                       now - last_e1 > 750u || now - last_e2 > 750u)) {
            phase = HALTED;
            if (button || handled_stop != stop) reason = "USER";
            else if (!feedback) reason = "ODOMETRY";
            else if (!scan_ready) reason = "LIDAR";
            else if (!link) reason = "LINK";
            else if (gap > 40u) reason = "TIMING";
            else if (now - run_tick > RUN_LIMIT_MS) reason = "RUN_LIMIT";
            else reason = "STALL";
        }
        if (!button && button_was_down && start_press && now - pressed_at >= 500u &&
            button_stop == stop && configured && feedback && scan_ready &&
            observed.coverage >= 24 && link) {
            maze_begin(&maze, &maze_config);
            drive_pose_reset(&pose, heading);
            target = (NavPoint){0, 0};
            control = (DriveControl){0};
            handled_stop = stop;
            ++revision;
            phase = SENSE;
            phase_tick = run_tick = now;
            reason = "RUN";
        }
        button_was_down = button;
        if (!button) start_press = false;

        bool settled = scan_ready && (int32_t)(scan.tick - phase_tick) >= SETTLE_MS;
        if (phase == SENSE && settled) {
            if (magnitude(angle_error(yaw[maze.heading], pose.yaw)) > 0.20f) {
                phase = HALTED;
                reason = "HEADING";
            } else {
                move = maze_next(&maze, &maze_config, rotate_mask(observed.open, maze.heading),
                                 rotate_mask(observed.blocked, maze.heading));
                if (move.action == MAZE_MOVE || move.action == MAZE_EXIT) {
                    target = target_for(&move);
                    control = (DriveControl){0};
                    phase = magnitude(angle_error(yaw[move.direction], pose.yaw)) > 0.09f ? ROTATE : ALIGN;
                    phase_tick = now;
                } else if (move.action == MAZE_EXHAUSTED || now - phase_tick > 2500u) {
                    phase = HALTED;
                    reason = move.action == MAZE_EXHAUSTED ? "NO_EXIT" : "UNKNOWN_EDGE";
                }
            }
        } else if (phase == ROTATE) {
            float error = angle_error(yaw[move.direction], pose.yaw);
            if (!observed.turn_clear || now - phase_tick > 9000u) {
                phase = HALTED;
                reason = "TURN_CLEARANCE";
            } else if (magnitude(error) <= 0.09f) {
                phase = ALIGN;
                phase_tick = now;
            } else {
                duty = drive_rotate(&control, error, e1, e2, gap);
            }
        } else if (phase == ALIGN && settled) {
            if ((observed.open & 1u) && observed.front_clear &&
                    magnitude(angle_error(yaw[move.direction], pose.yaw)) < 0.16f) {
                phase = ADVANCE;
                phase_tick = now;
                control = (DriveControl){0};
            } else if (now - phase_tick > 1600u) {
                phase = HALTED;
                reason = "EDGE_CHANGED";
            }
        } else if (phase == ADVANCE) {
            int right = dx[move.direction], forward = dy[move.direction];
            float x_gap = target.x - pose.x, y_gap = target.y - pose.y;
            float along = x_gap * right + y_gap * forward;
            float lateral = x_gap * forward - y_gap * right;
            if (now - phase_tick > MOVE_LIMIT_MS || magnitude(lateral) > 0.20f * maze_config.cell_mm ||
                magnitude(angle_error(yaw[move.direction], pose.yaw)) > 0.24f) {
                phase = HALTED;
                reason = "POSE_LIMIT";
            } else if (along <= 35.0f) {
                if (move.action == MAZE_EXIT) {
                    phase = FINISHED;
                    reason = "OUTSIDE";
                } else {
                    maze_arrive(&maze, &move);
                    phase = SENSE;
                    phase_tick = now;
                }
            } else if (!observed.front_clear) {
                phase = HALTED;
                reason = "FRONT_BLOCKED";
            } else {
                float step = along > 88.0f ? 88.0f : along;
                if (observed.left_mm && observed.right_mm &&
                    observed.left_mm + observed.right_mm < 1.35f * maze_config.cell_mm)
                    lateral = 0.5f * (observed.right_mm - observed.left_mm);
                lateral = limit(lateral, step * 0.13f);
                NavPoint short_goal = {(int32_t)(pose.x + step * right + lateral * forward),
                                       (int32_t)(pose.y + step * forward - lateral * right)};
                duty = drive_follow(&control, &pose, short_goal, false, e1, e2, gap);
            }
        }

        taskENTER_CRITICAL();
        if (stop_sequence != handled_stop || (phase != ROTATE && phase != ADVANCE))
            duty = (DriveDuty){0, 0};
        drive_outputs(duty);
        last_duty = duty;
        latest_phase = phase;
        latest_reason = reason;
        latest_observation = observed;
        cells_seen = maze.visited;
        tracking = (NavTrackingStatus){
            .revision = revision, .cycles = cycles, .max_gap_ms = max_gap,
            .pose = {(int32_t)pose.x, (int32_t)pose.y}, .target = target,
            .state = phase == PARKED ? NAV_DISARMED : phase == HALTED ? NAV_STOPPED :
                     phase == FINISHED ? NAV_ARRIVED : NAV_TRACKING
        };
        taskEXIT_CRITICAL();
        rtos_wait_period(&deadline, PERIOD_MS);
    }
}

bool navigation_init(void)
{
    static const osThreadAttr_t rx = {
        .name = "BT RX", .priority = osPriorityAboveNormal, .stack_size = 768
    };
    static const osThreadAttr_t task = {
        .name = "Maze", .priority = osPriorityNormal, .stack_size = 2048
    };
    rx_queue = osMessageQueueNew(128, sizeof(uint16_t), NULL);
    if (!rx_queue) return false;
    drive_hardware_init();
    return osThreadNew(receive_commands, NULL, &rx) && osThreadNew(explore, NULL, &task);
}

void navigation_tracking_status(NavTrackingStatus *status)
{
    taskENTER_CRITICAL();
    *status = tracking;
    taskEXIT_CRITICAL();
}

const char *maze_status_name(void)
{
    taskENTER_CRITICAL();
    Phase phase = latest_phase;
    taskEXIT_CRITICAL();
    return phase_names[phase];
}

static char *append(char *out, const char *value)
{
    while (*value) *out++ = *value++;
    return out;
}

static char *field(char *out, const char *name, uint16_t value)
{
    char digits[5];
    unsigned used = 0;
    out = append(out, name);
    do {
        digits[used++] = '0' + value % 10u;
        value /= 10u;
    } while (value);
    while (used) *out++ = digits[--used];
    return out;
}

void maze_status_line(char *line, unsigned capacity)
{
    if (capacity < 130u) {
        if (capacity) *line = '\0';
        return;
    }
    taskENTER_CRITICAL();
    Phase phase = latest_phase;
    uint16_t visited = cells_seen;
    MazeObservation observation = latest_observation;
    const char *reason = latest_reason;
    taskEXIT_CRITICAL();
    char *out = append(line, "MAZE state=");
    out = append(out, phase_names[phase]);
    out = append(append(out, " reason="), reason);
    out = field(out, " cells=", visited);
    out = field(out, " bins=", observation.coverage);
    out = field(out, " open=", observation.open);
    out = field(out, " blocked=", observation.blocked);
    out = field(out, " left=", observation.left_mm);
    out = field(out, " right=", observation.right_mm);
    *append(out, "\r\n") = '\0';
}
