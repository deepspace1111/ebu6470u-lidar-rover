#include "navigation_tasks.h"
#include "rtos_period.h"
#include "serial_sensors.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#ifdef BLOCK4_REAL_DRIVE
#include "drive_control.h"
#endif

enum { RX_GAP = 1u << 8, TRACK_PERIOD_MS = 10, SIM_STEP_MM = 2 };

static osMessageQueueId_t rx_queue, command_queue, path_queue;
static volatile uint32_t latest_revision;
static bool rx_gap_pending;
static NavTrackingStatus tracking_status;
volatile uint32_t nav_rx_faults, nav_rejected, nav_queue_drops, nav_accepted;

#ifdef BLOCK4_REAL_DRIVE
static volatile bool armed;
static volatile uint32_t last_contact;
static int16_t heading_cdeg;
static uint32_t heading_tick;
static bool heading_valid;

static bool recent(uint32_t now, uint32_t stamp, uint32_t limit)
{
    return (int32_t)(now - stamp) < (int32_t)limit;
}

void navigation_heading(int16_t centidegrees, uint32_t tick, bool valid)
{
    taskENTER_CRITICAL();
    heading_cdeg = centidegrees;
    heading_tick = tick;
    heading_valid = valid;
    taskEXIT_CRITICAL();
}
#endif

void navigation_rx_isr(uint8_t byte, bool fault)
{
    if (fault) {
        ++nav_rx_faults;
        rx_gap_pending = true;
        return;
    }
    uint16_t event = byte | (rx_gap_pending ? RX_GAP : 0u);
    if (osMessageQueuePut(rx_queue, &event, 0, 0) == osOK) {
        rx_gap_pending = false;
    } else {
        rx_gap_pending = true;
        ++nav_rx_faults;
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
        NavParseResult result;
        configASSERT(osMessageQueueGet(rx_queue, &event, NULL, osWaitForever) == osOK);
        if (event & RX_GAP) nav_parser_gap(&parser);
        result = nav_parser_feed(&parser, (uint8_t)event, &command);
        if (result == NAV_PARSE_INVALID) ++nav_rejected;
        if (result != NAV_PARSE_VALID) continue;

#ifdef BLOCK4_REAL_DRIVE
        last_contact = osKernelGetTickCount();
        if (command.kind == NAV_HEARTBEAT) continue;
        if (command.kind == NAV_STOP) armed = false;
        if (command.kind == NAV_TARGET && !armed) {
            ++nav_rejected;
            continue;
        }
#endif
        /* The receiver runs at higher priority than the planner. */
        command.revision = latest_revision + 1u;
        if (command.kind == NAV_STOP) {
            configASSERT(osMessageQueueReset(command_queue) == osOK);
            configASSERT(osMessageQueueReset(path_queue) == osOK);
        }
        if (osMessageQueuePut(command_queue, &command, 0, 0) == osOK) {
            latest_revision = command.revision;
            ++nav_accepted;
        } else {
            ++nav_queue_drops;
        }
    }
}

static void generate_paths(void *argument)
{
    (void)argument;
    for (;;) {
        NavCommand command;
        NavPath path;
        NavPoint start;
        configASSERT(osMessageQueueGet(command_queue, &command, NULL, osWaitForever) == osOK);
        taskENTER_CRITICAL();
        start = tracking_status.pose;
        taskEXIT_CRITICAL();
        nav_make_path(start, &command, &path);
        if (path.revision != latest_revision) continue;
        configASSERT(osMessageQueueReset(path_queue) == osOK);
        configASSERT(osMessageQueuePut(path_queue, &path, 0, 0) == osOK);
    }
}

#ifndef BLOCK4_REAL_DRIVE
static int32_t simulate_axis(int32_t position, int32_t target)
{
    if (target - position > SIM_STEP_MM) return position + SIM_STEP_MM;
    if (position - target > SIM_STEP_MM) return position - SIM_STEP_MM;
    return target;
}
#endif

static void track_paths(void *argument)
{
    static NavFollower follow;
    NavPoint pose = {0, 0};
    uint32_t deadline = osKernelGetTickCount();
    uint32_t previous = deadline, cycles = 0, max_gap_ms = 0;
    (void)argument;
#ifdef BLOCK4_REAL_DRIVE
    DrivePose actual = {0};
    DriveControl controller = {0};
    uint32_t motion_started = deadline, last_e1 = deadline, last_e2 = deadline;
    int16_t heading;
    bool button_candidate = false, button_seen_released = false, odometry_ready = false;
    uint32_t press_revision = 0;
    unsigned button_ticks = 0;
    follow.state = NAV_DISARMED;
#endif
    for (;;) {
        NavPath incoming;
        NavPoint waypoint, next = pose;
        bool received = osMessageQueueGet(path_queue, &incoming, NULL, 0) == osOK;
        uint32_t revision = latest_revision;
        uint32_t now = osKernelGetTickCount();
        uint32_t gap = now - previous;
        previous = now;
        ++cycles;
        if (gap > max_gap_ms) max_gap_ms = gap;
#ifdef BLOCK4_REAL_DRIVE
        int32_t e1, e2;
        bool fresh;
        DriveDuty duty = {0, 0};
        taskENTER_CRITICAL();
        heading = heading_cdeg;
        fresh = heading_valid && recent(now, heading_tick, 101u);
        taskEXIT_CRITICAL();
        drive_read_wheels(&e1, &e2);
        fresh = fresh && e1 >= -250 && e1 <= 250 && e2 >= -250 && e2 <= 250;
        if (!fresh) odometry_ready = false;
        if (odometry_ready) {
            drive_pose_step(&actual, e1, e2, heading);
            pose = (NavPoint){ (int32_t)actual.x, (int32_t)actual.y };
        }
        next = pose;
        if (drive_button_down()) {
            if (!button_ticks) {
                button_candidate = button_seen_released && !armed;
                press_revision = revision;
            }
            if (button_ticks < 100u) ++button_ticks;
            if (armed) {
                armed = false;
                follow.state = NAV_STOPPED;
            }
        } else {
            button_seen_released = true;
            if (button_candidate && button_ticks >= 50u && fresh) {
                taskENTER_CRITICAL();
                if (press_revision == latest_revision && recent(now, last_contact, 750u)) {
                    drive_pose_reset(&actual, heading);
                    odometry_ready = true;
                    pose = next = (NavPoint){0, 0};
                    nav_follow_wait(&follow, revision);
                    follow.state = NAV_ARMED;
                    armed = true;
                }
                taskEXIT_CRITICAL();
            }
            button_ticks = 0;
        }
        if (follow.path.revision != revision) {
            nav_follow_wait(&follow, revision);
            controller = (DriveControl){0};
            motion_started = last_e1 = last_e2 = now;
        }
        if (received) nav_follow_load(&follow, &incoming);
        if (armed && (!fresh || !recent(now, last_contact, 750u) || gap > 40u))
            armed = false;
        if (armed && nav_follow_update(&follow, pose, &waypoint)) {
            unsigned waypoint_number = follow.reached + 1u;
            bool cruise = waypoint_number < follow.path.count && waypoint_number != follow.path.turn_at;
            duty = drive_follow(&controller, &actual, waypoint, cruise, e1, e2, gap);
            if (e1 || !duty.right) last_e1 = now;
            if (e2 || !duty.left) last_e2 = now;
            if (now - motion_started > 30000u || now - last_e1 > 750u || now - last_e2 > 750u)
                armed = false;
        }
        if (follow.state == NAV_ARRIVED || follow.state == NAV_OUT_OF_RANGE ||
            follow.state == NAV_STOPPED) armed = false;
        if (!armed && (follow.state == NAV_ARMED || follow.state == NAV_TRACKING ||
                       follow.state == NAV_WAIT_PATH)) follow.state = NAV_STOPPED;
#else
        if (follow.path.revision != revision) nav_follow_wait(&follow, revision);
        if (received) nav_follow_load(&follow, &incoming);
        if (nav_follow_update(&follow, pose, &waypoint)) {
            /* Simulated feedback. The tracker owns no motor outputs. */
            next.x = simulate_axis(pose.x, waypoint.x);
            next.y = simulate_axis(pose.y, waypoint.y);
        }
#endif
        taskENTER_CRITICAL();
#ifdef BLOCK4_REAL_DRIVE
        drive_outputs(armed && latest_revision == revision ? duty : (DriveDuty){0, 0});
#endif
        if (latest_revision == revision) {
            pose = next;
            tracking_status = (NavTrackingStatus){
                .revision = revision, .cycles = cycles, .max_gap_ms = max_gap_ms,
                .pose = pose, .target = follow.path.target, .state = follow.state,
                .path_result = follow.path.state, .reached = follow.reached,
                .count = follow.path.count, .loaded = follow.loaded
            };
        }
        taskEXIT_CRITICAL();
        rtos_wait_period(&deadline, TRACK_PERIOD_MS);
    }
}

bool navigation_init(void)
{
    static const osMessageQueueAttr_t rx_attr = { .name = "BT RX bytes" };
    static const osMessageQueueAttr_t cmd_attr = { .name = "Q_Cmd" };
    static const osMessageQueueAttr_t path_attr = { .name = "Q_Path" };
    static const osThreadAttr_t recv_attr = {
        .name = "BT RX", .priority = osPriorityAboveNormal, .stack_size = 768
    };
    static const osThreadAttr_t plan_attr = {
        .name = "Path planner", .priority = osPriorityNormal, .stack_size = 1024
    };
    static const osThreadAttr_t track_attr = {
        .name = "Path tracker", .priority = osPriorityNormal, .stack_size = 1024
    };
    rx_queue = osMessageQueueNew(128, sizeof(uint16_t), &rx_attr);
    command_queue = osMessageQueueNew(4, sizeof(NavCommand), &cmd_attr);
    path_queue = osMessageQueueNew(1, sizeof(NavPath), &path_attr);
    if (!rx_queue || !command_queue || !path_queue) return false;
#ifdef BLOCK4_REAL_DRIVE
    drive_hardware_init();
#endif
    return osThreadNew(receive_commands, NULL, &recv_attr) &&
           osThreadNew(generate_paths, NULL, &plan_attr) &&
           osThreadNew(track_paths, NULL, &track_attr);
}

void navigation_tracking_status(NavTrackingStatus *status)
{
    taskENTER_CRITICAL();
    *status = tracking_status;
    taskEXIT_CRITICAL();
}
