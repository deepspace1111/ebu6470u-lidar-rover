#include "amr_board.h"
#include "amr_bt.h"
#include "amr_config.h"
#include "amr_i2c.h"
#include "amr_knob.h"
#include "amr_lidar.h"
#include "amr_oled.h"
#include "amr_safety.h"
#include "imu_heading.h"
#include "lidar_scan.h"
#include "mission.h"
#include "motor_startup.h"
#include "sensor_time.h"

#include "stm32f4xx_hal.h"

#include <math.h>
#include <string.h>

enum {
    CORE_HZ = 16000000,
    IMU_ADDRESS = 0x68,
    IMU_PERIOD_MS = 10,
    CONTROL_MS = 20,
    REPORT_MS = 1000,
    SCAN_BINS = 240
};

static uint32_t dbg_loops;
static uint32_t dbg_loops_last;
static uint32_t dbg_oled_ms;
static uint32_t dbg_int_ms;
static uint32_t dbg_scan_ms;
static uint32_t dbg_map_ms;
static uint32_t dbg_reb_ms;
static float dbg_dl_sum;
static float dbg_dr_sum;
static float dbg_dl_last;
static float dbg_dr_last;

/* Arena frame: metres, origin at the (0,0) field corner, +x right, +y up.
 * Known trial: start cell (0,1) centre, exit cell (2,3) centre. Both can be
 * overridden over Bluetooth before the run: "S x y" and "E x y". */
static const float START_X = 0.35f, START_Y = 1.05f;
static const float GOAL_X = 1.75f, GOAL_Y = 3.15f;

static AmrMission mission;
static volatile float scan_range[SCAN_BINS];
static volatile bool started;
static volatile float imu_theta;
static volatile uint32_t imu_samples, imu_errors, imu_bad;
static float imu_gz_dps, imu_gz_peak;
static ImuHeading imu;
static unsigned imu_pending_config;
static bool imu_configured;
static uint32_t imu_resume_at;
static int dump_row = -1;
static bool dump_mirror;
#define BT_MAP_N (AMR_MAP_W / 2)
static int bt_map_row = -1;
#define PATH_MAX 8
static float path_m[PATH_MAX];
static float path_d[PATH_MAX];
static int path_n;

static void panic(const char *tag)
{
    __disable_irq();
    amr_motor_hold();
    while (*tag) {
        while (!(USART2->SR & USART_SR_TXE)) { __NOP(); }
        USART2->DR = (uint8_t)*tag++;
    }
    for (;;) { __NOP(); }
}

void block4_kernel_assert(void) { panic("ASSERT\r\n"); }
void HardFault_Handler(void) { panic("HARDFAULT\r\n"); }
void MemManage_Handler(void) { panic("MEMMANAGE\r\n"); }
void BusFault_Handler(void) { panic("BUSFAULT\r\n"); }
void UsageFault_Handler(void) { panic("USAGEFAULT\r\n"); }

HAL_StatusTypeDef HAL_InitTick(uint32_t priority)
{
    if (priority >= (1u << __NVIC_PRIO_BITS)) return HAL_ERROR;
    __HAL_RCC_TIM6_CLK_ENABLE();
    TIM6->CR1 = 0;
    TIM6->PSC = CORE_HZ / 1000000u - 1u;
    TIM6->ARR = (uint32_t)uwTickFreq * 1000u - 1u;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, priority);
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    uwTickPrio = priority;
    TIM6->CR1 = TIM_CR1_CEN;
    return HAL_OK;
}

void TIM6_DAC_IRQHandler(void)
{
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR = 0;
        HAL_IncTick();
    }
}

static bool imu_write(uint8_t reg, uint8_t value)
{
    return amr_i2c_write(IMU_ADDRESS, reg, &value, 1);
}

static void imu_step(void)
{
    static const uint8_t config[][2] = {
        {0x6B, 0x01}, {0x6C, 0}, {0x1A, 3}, {0x19, 9}, {0x1B, 0}, {0x1C, 0}
    };
    uint32_t now = HAL_GetTick();
    uint8_t data[14];

    if (!imu_configured) {
        if (imu_write(config[imu_pending_config][0], config[imu_pending_config][1])) {
            if (++imu_pending_config >= sizeof config / sizeof config[0]) imu_configured = true;
            imu_resume_at = now + 20u;
        } else {
            ++imu_errors;
            imu_resume_at = now + 100u;
        }
        return;
    }
    if (amr_i2c_read(IMU_ADDRESS, 0x3B, data, sizeof data)) {
        static int16_t hist[3];
        int16_t gz = (int16_t)(((uint16_t)data[12] << 8) | (uint16_t)data[13]);
        float rate = gz / 131.0f;
        float peak = (rate >= 0.0f) ? rate : -rate;
        int16_t median;
        int16_t filtered;

        imu_gz_dps = rate;
        if (peak > imu_gz_peak) imu_gz_peak = peak;
        /* A corrupt I2C frame shows up as a plausible-looking but wrong rate.
           Reject absurd values, then median-filter the three most recent samples
           so an isolated bad frame cannot enter the heading integrator. */
        if (rate > 286.0f || rate < -286.0f) {
            ++imu_bad;
            return;
        }
        hist[2] = hist[1];
        hist[1] = hist[0];
        hist[0] = gz;
        {
            int16_t a = hist[0];
            int16_t b = hist[1];
            int16_t c = hist[2];

            if (a > b) {
                median = (b > c) ? b : ((a > c) ? c : a);
            } else {
                median = (a > c) ? a : ((b > c) ? c : b);
            }
        }
        filtered = median;
        data[12] = (uint8_t)((uint16_t)filtered >> 8);
        data[13] = (uint8_t)((uint16_t)filtered & 0xFFu);
        (void)imu_heading_update(&imu, data, now);
        imu_theta = imu.degrees * 0.017453293f;
        ++imu_samples;
    } else {
        ++imu_errors;
        imu_configured = false;
        imu_pending_config = 0;
        imu_resume_at = now + 100u;
    }
}

static void lidar_point(const LidarPoint *point, void *context)
{
    float degrees = point->angle_q6 / 64.0f;
    float range = point->distance_q2 / 4000.0f;
    int index = (int)(degrees * (SCAN_BINS / 360.0f));
    float current;
    (void)context;

    if (index < 0) index = 0;
    if (index >= SCAN_BINS) index = SCAN_BINS - 1;
    if (range < AMR_LIDAR_MIN_M) return;
    if (range > AMR_LIDAR_MAX_M) range = AMR_LIDAR_MAX_M;
    current = scan_range[index];
    if (current == 0.0f || range < current) scan_range[index] = range;
}

static int take_scan(AmrScanPoint *out)
{
    int count = 0;
    for (int i = 0; i < SCAN_BINS; ++i) {
        float range = scan_range[i];
        if (range > 0.0f) {
            float degrees = (i + 0.5f) * (360.0f / SCAN_BINS);
            /* The unit reports angles clockwise positive; the rest of the stack
               (map, ICP, planner) uses the CCW-positive robot frame. */
            out[count].angle_rad = amr_wrap_pi(-degrees * 0.017453293f);
            out[count].range_m = range;
            ++count;
            scan_range[i] = 0.0f;
        }
    }
    return count;
}

static AmrPose odom_pose = { 0.35f, 1.05f, 0.0f };
static float theta_prev;
static float theta_ref;
static uint32_t imu_seen_samples, lidar_seen_bytes;
static uint32_t imu_alive_at, lidar_alive_at;

static uint32_t map_tick_at;
static AmrScanPoint map_pend[AMR_SCAN_MAX];
static int map_pend_n, map_pend_i;
static float map_px, map_py, map_pth;

/* Fold the current sweep into the map at the dead-reckoned pose. Only the bench
   moves call this: control_step owns the same job while the mission is idle.
   The ray-cast is spread over several 10 ms ticks so it never stalls motion. */
static void map_tick(void)
{
    int slice;

    if (map_pend_i >= map_pend_n && (HAL_GetTick() - map_tick_at) >= 100u) {
        map_tick_at = HAL_GetTick();
        map_pend_n = take_scan(map_pend);
        map_pend_i = 0;
        map_px = odom_pose.x;
        map_py = odom_pose.y;
        map_pth = odom_pose.theta;
        amr_mission_set_odom(&mission, &odom_pose);
    }
    if (map_pend_i >= map_pend_n) return;

    slice = map_pend_n - map_pend_i;
    if (slice > 12) slice = 12;
    amr_map_integrate_scan(&mission.map, map_px, map_py, map_pth, map_pend + map_pend_i,
                           slice);
    map_pend_i += slice;
}

static void control_step(float dt)
{
    static bool previous_button;
    int32_t left_counts, right_counts;
    float dl, dr, distance, mid_theta, left, right, measured_left, measured_right, cap, rel, dth;
    AmrScanPoint scan[AMR_SCAN_MAX];
    int scan_count;
    bool button;
    AmrCmd cmd;

    amr_motor_read(&left_counts, &right_counts);
    dl = left_counts / AMR_LEFT_COUNTS_PER_M;
    dr = right_counts / AMR_RIGHT_COUNTS_PER_M;
    dbg_dl_sum += dl;
    dbg_dr_sum += dr;
    distance = 0.5f * (dl + dr);
    rel = amr_wrap_pi(imu_theta - theta_ref);
    dth = amr_wrap_pi(rel - theta_prev);
    mid_theta = theta_prev + 0.5f * dth;
    odom_pose.x += distance * cosf(mid_theta);
    odom_pose.y += distance * sinf(mid_theta);
    odom_pose.theta = rel;
    theta_prev = rel;

    button = amr_button_down();
    if (amr_estop_latched()) {
        started = false;
        previous_button = button;
        amr_motor_hold();
        amr_mission_set_odom(&mission, &odom_pose);
        return;
    }
    /* Dead heading means the controller would keep pushing a stale command. */
    if (started && (amr_fault_bits() & AMR_FAULT_IMU) != 0u) {
        started = false;
        previous_button = button;
        amr_motor_hold();
        amr_mission_set_odom(&mission, &odom_pose);
        return;
    }
    if (button && !previous_button) started = !started;
    previous_button = button;

    if (!started) {
        static float idle_map_timer;
        amr_motor_hold();
        amr_mission_set_odom(&mission, &odom_pose);
        idle_map_timer += dt;
        if (idle_map_timer >= 0.10f) {
            uint32_t t_a = HAL_GetTick();
            idle_map_timer = 0.0f;
            scan_count = take_scan(scan);
            uint32_t t_b = HAL_GetTick();
            amr_map_integrate_scan(&mission.map, odom_pose.x, odom_pose.y, odom_pose.theta,
                                   scan, scan_count);
            uint32_t t_c = HAL_GetTick();
            uint32_t t_d = t_c;
            mission.map_updates++;
            {
                uint32_t d = t_d - t_a;
                if (d > dbg_int_ms) dbg_int_ms = d;
                dbg_scan_ms = t_b - t_a;
                dbg_map_ms = t_c - t_b;
                dbg_reb_ms = t_d - t_c;
            }
        }
        return;
    }
    amr_mission_set_odom(&mission, &odom_pose);
    scan_count = take_scan(scan);
    cmd = amr_mission_step(&mission, scan, scan_count, dt);

    left = cmd.v - cmd.w * AMR_WHEEL_BASE_M * 0.5f;
    right = cmd.v + cmd.w * AMR_WHEEL_BASE_M * 0.5f;
    cap = AMR_MAX_WHEEL_MPS * amr_knob_scale();
    if (left > cap) left = cap;
    if (left < -cap) left = -cap;
    if (right > cap) right = cap;
    if (right < -cap) right = -cap;

    measured_left = dl / dt;
    measured_right = dr / dt;
    if (mission.state == AMR_STATE_DONE || mission.state == AMR_STATE_FAULT) {
        amr_motor_hold();
    } else {
        amr_motor_set(left, right, measured_left, measured_right);
    }
}

static void bench_drive(float metres)
{
    float target = amr_absf(metres);
    float sign = (metres < 0.0f) ? -1.0f : 1.0f;
    float travelled = 0.0f;
    float speed = AMR_BENCH_SPEED_MPS;
    float start_theta = imu_theta;
    uint32_t started_at = HAL_GetTick();
    uint32_t last_tick = started_at;
    float left_total = 0.0f, right_total = 0.0f;
    float heading_i = AMR_BENCH_TRIM_RATE * speed;
    int32_t left_counts, right_counts;

    while (travelled < target) {
        uint32_t tick = HAL_GetTick();
        float dl, dr, step, err, w, left, right, dt, limit, rel;

        if (amr_estop_latched()) break;
        amr_wdg_kick();
        amr_lidar_poll(lidar_point, NULL);
        map_tick();
        imu_step();
        amr_motor_read(&left_counts, &right_counts);
        dl = (float)left_counts / AMR_LEFT_COUNTS_PER_M;
        dr = (float)right_counts / AMR_RIGHT_COUNTS_PER_M;
        left_total += dl;
        right_total += dr;
        step = 0.5f * (dl + dr);
        travelled += step * sign;
        rel = amr_wrap_pi(imu_theta - theta_ref);
        odom_pose.x += step * cosf(rel);
        odom_pose.y += step * sinf(rel);
        odom_pose.theta = rel;
        theta_prev = rel;
        if ((HAL_GetTick() - started_at) > 12000u) break;
        dt = (tick - last_tick) / 1000.0f;
        last_tick = tick;
        if (dt < 0.005f) dt = 0.005f;
        if (dt > 0.060f) dt = 0.060f;
        err = amr_wrap_pi(start_theta - imu_theta);
        limit = 0.25f * speed / (0.5f * AMR_WHEEL_BASE_M);
        heading_i += AMR_BENCH_HEADING_I * err * dt;
        if (heading_i > limit) heading_i = limit;
        if (heading_i < -limit) heading_i = -limit;
        w = AMR_BENCH_HEADING_GAIN * err + heading_i;
        if (w > limit) w = limit;
        if (w < -limit) w = -limit;
        left = sign * speed - w * AMR_WHEEL_BASE_M * 0.5f;
        right = sign * speed + w * AMR_WHEEL_BASE_M * 0.5f;
        amr_motor_set(left, right, dl / dt, dr / dt);
        HAL_Delay(10);
    }
    amr_motor_hold();
    amr_vcp_printf("BENCH fwd=%.3f t=%lu L=%.3f R=%.3f th=%.1f wi=%.2f od=%.2f,%.2f,%.1f\r\n",
                   travelled, (unsigned long)(HAL_GetTick() - started_at), left_total,
                   right_total, amr_wrap_pi(imu_theta - theta_ref) * 57.2958f, heading_i,
                   odom_pose.x, odom_pose.y, odom_pose.theta * 57.2958f);
}

static void bench_turn(float degrees)
{
    float target = amr_absf(degrees) * 0.01745329f * AMR_BENCH_TURN_SCALE;
    float dir = (degrees < 0.0f) ? -1.0f : 1.0f;
    float speed = AMR_BENCH_TURN_SPEED_MPS;
    float w_base = speed / AMR_BENCH_TURN_RADIUS_M;
    float start_theta = imu_theta;
    uint32_t started_at = HAL_GetTick();
    uint32_t last_tick = started_at;
    float turned = 0.0f;
    float theta_prev = imu_theta;
    float w_trim = 0.0f;
    int32_t left_counts, right_counts;

    while (amr_absf(degrees) > 0.1f) {
        uint32_t tick = HAL_GetTick();
        float dl, dr, dt, remain, w, w_meas, taper, left, right, theta_now;

        if (amr_estop_latched()) break;
        amr_wdg_kick();
        amr_lidar_poll(lidar_point, NULL);
        map_tick();
        imu_step();
        theta_now = imu_theta;
        amr_motor_read(&left_counts, &right_counts);
        dl = (float)left_counts / AMR_LEFT_COUNTS_PER_M;
        dr = (float)right_counts / AMR_RIGHT_COUNTS_PER_M;
        dt = (tick - last_tick) / 1000.0f;
        last_tick = tick;
        if (dt < 0.005f) dt = 0.005f;
        if (dt > 0.200f) dt = 0.200f;
        {
            float dth = amr_wrap_pi(theta_now - theta_prev);

            odom_pose.theta = amr_wrap_pi(odom_pose.theta + dth);
            w_meas = dth / dt;
            theta_prev = theta_now;
        }

        turned = amr_wrap_pi(theta_now - start_theta);
        remain = target - dir * turned;
        if (remain <= AMR_BENCH_TURN_TOL) break;
        if ((tick - started_at) > 8000u) break;

        taper = remain / 0.15f;
        if (taper > 1.0f) taper = 1.0f;
        w = dir * w_base;
        if ((tick - started_at) > 250u && dt < 0.080f) {
            w_trim += AMR_BENCH_TURN_RATE_GAIN * (w * taper - w_meas) * dt;
            if (w_trim > 0.40f) w_trim = 0.40f;
            if (w_trim < -0.40f) w_trim = -0.40f;
        }
        w += w_trim;
        if (dir > 0.0f && w < 0.05f) w = 0.05f;
        if (dir < 0.0f && w > -0.05f) w = -0.05f;
        w *= taper;
        if (w > w_base * 2.0f) w = w_base * 2.0f;
        if (w < -w_base * 2.0f) w = -w_base * 2.0f;
        left = speed - w * AMR_WHEEL_BASE_M * 0.5f;
        right = speed + w * AMR_WHEEL_BASE_M * 0.5f;
        if (left < 0.0f) left = 0.0f;
        if (right < 0.0f) right = 0.0f;
        amr_motor_set(left, right, dl / dt, dr / dt);
        HAL_Delay(10);
    }
    amr_motor_hold();
    amr_vcp_printf("TURN cmd=%.0f got=%.1f t=%lu wt=%.2f od=%.0f\r\n", degrees,
                   turned * 57.2958f, (unsigned long)(HAL_GetTick() - started_at), w_trim,
                   odom_pose.theta * 57.2958f);
}

static void bench_course(float metres, float degrees)
{
    float target = amr_absf(metres);
    float sign = (metres < 0.0f) ? -1.0f : 1.0f;
    float speed = AMR_BENCH_SPEED_MPS;
    float start_theta = imu_theta;
    float heading_i = AMR_BENCH_TRIM_RATE * speed;
    float travelled = 0.0f;
    float limit = 0.25f * speed / (0.5f * AMR_WHEEL_BASE_M);
    uint32_t started_at = HAL_GetTick();
    uint32_t last_tick = started_at;
    int32_t left_counts, right_counts;

    while (travelled < target) {
        uint32_t tick = HAL_GetTick();
        float dl, dr, dt, err, w, left, right;

        if (amr_estop_latched() || (tick - started_at) > 12000u) {
            amr_motor_hold();
            return;
        }
        amr_wdg_kick();
        amr_lidar_poll(lidar_point, NULL);
        map_tick();
        imu_step();
        amr_motor_read(&left_counts, &right_counts);
        dl = (float)left_counts / AMR_LEFT_COUNTS_PER_M;
        dr = (float)right_counts / AMR_RIGHT_COUNTS_PER_M;
        travelled += 0.5f * (dl + dr) * sign;
        {
            float stp = 0.5f * (dl + dr) * sign;

            odom_pose.x += stp * cosf(odom_pose.theta);
            odom_pose.y += stp * sinf(odom_pose.theta);
        }
        dt = (tick - last_tick) / 1000.0f;
        last_tick = tick;
        if (dt < 0.005f) dt = 0.005f;
        if (dt > 0.060f) dt = 0.060f;

        err = amr_wrap_pi(start_theta - imu_theta);
        heading_i += AMR_BENCH_HEADING_I * err * dt;
        if (heading_i > limit) heading_i = limit;
        if (heading_i < -limit) heading_i = -limit;
        w = AMR_BENCH_HEADING_GAIN * err + heading_i;
        if (w > limit) w = limit;
        if (w < -limit) w = -limit;
        left = sign * speed - w * AMR_WHEEL_BASE_M * 0.5f;
        right = sign * speed + w * AMR_WHEEL_BASE_M * 0.5f;
        amr_motor_set(left, right, dl / dt, dr / dt);
        HAL_Delay(10);
    }

    {
        float ttarget = amr_absf(degrees) * 0.01745329f * AMR_BENCH_TURN_SCALE;
        float dir = (degrees < 0.0f) ? -1.0f : 1.0f;
        float tspeed = AMR_BENCH_TURN_SPEED_MPS;
        float w_base = tspeed / AMR_BENCH_TURN_RADIUS_M;
        float turn_start = imu_theta;
        float theta_prev = imu_theta;
        float w_trim = 0.0f;
        float turned = 0.0f;
        uint32_t t0 = HAL_GetTick();

        while (amr_absf(degrees) > 0.1f) {
            uint32_t tick = HAL_GetTick();
            float dl, dr, dt, remain, w, w_meas, taper, left, right, theta_now;

            if (amr_estop_latched() || (tick - t0) > 8000u) break;
            amr_wdg_kick();
            amr_lidar_poll(lidar_point, NULL);
            map_tick();
            imu_step();
            theta_now = imu_theta;
            amr_motor_read(&left_counts, &right_counts);
            dl = (float)left_counts / AMR_LEFT_COUNTS_PER_M;
            dr = (float)right_counts / AMR_RIGHT_COUNTS_PER_M;
            dt = (tick - last_tick) / 1000.0f;
            last_tick = tick;
            if (dt < 0.005f) dt = 0.005f;
            if (dt > 0.200f) dt = 0.200f;
            {
                float dth = amr_wrap_pi(theta_now - theta_prev);

                odom_pose.theta = amr_wrap_pi(odom_pose.theta + dth);
                w_meas = dth / dt;
                theta_prev = theta_now;
            }

            turned = amr_wrap_pi(theta_now - turn_start);
            remain = ttarget - dir * turned;
            if (remain <= AMR_BENCH_TURN_TOL) break;

            taper = remain / 0.15f;
            if (taper > 1.0f) taper = 1.0f;
            w = dir * w_base;
            if ((tick - t0) > 250u && dt < 0.080f) {
                w_trim += AMR_BENCH_TURN_RATE_GAIN * (w * taper - w_meas) * dt;
                if (w_trim > 0.40f) w_trim = 0.40f;
                if (w_trim < -0.40f) w_trim = -0.40f;
            }
            w += w_trim;
            if (dir > 0.0f && w < 0.05f) w = 0.05f;
            if (dir < 0.0f && w > -0.05f) w = -0.05f;
            w *= taper;
            if (w > w_base * 2.0f) w = w_base * 2.0f;
            if (w < -w_base * 2.0f) w = -w_base * 2.0f;
            left = tspeed - w * AMR_WHEEL_BASE_M * 0.5f;
            right = tspeed + w * AMR_WHEEL_BASE_M * 0.5f;
            if (left < 0.0f) left = 0.0f;
            if (right < 0.0f) right = 0.0f;
            amr_motor_set(left, right, dl / dt, dr / dt);
            HAL_Delay(10);
        }
        amr_motor_hold();
        amr_vcp_printf("COURSE m=%.2f deg=%.0f got=%.1f t=%lu t2=%lu wt=%.2f pose=%.2f,%.2f,%.0f\r\n",
                       metres, degrees, turned * 57.2958f,
                       (unsigned long)(HAL_GetTick() - started_at),
                       (unsigned long)(HAL_GetTick() - t0), w_trim, odom_pose.x, odom_pose.y,
                       odom_pose.theta * 57.2958f);
    }
}

static void bench_view(void)
{
    AmrScanPoint scan[AMR_SCAN_MAX];
    int count, i, s, b;
    float front = 3.9f, left = 3.9f, right = 3.9f;
    float nearest = 9.9f, near_deg = 0.0f;
    float sect[12];

    for (s = 0; s < 12; ++s) sect[s] = 9.9f;
    for (i = 0; i < 40; ++i) {
        amr_lidar_poll(lidar_point, NULL);
        amr_wdg_kick();
        HAL_Delay(10);
    }
    count = take_scan(scan);
    for (i = 0; i < count; ++i) {
        float a = amr_wrap_pi(scan[i].angle_rad);
        float r = scan[i].range_m;
        float deg = a * 57.2958f;

        b = (int)((deg + 180.0f) / 30.0f);
        if (b < 0) b = 0;
        if (b > 11) b = 11;
        if (r < sect[b]) sect[b] = r;
        if (r < nearest) {
            nearest = r;
            near_deg = deg;
        }
        if (r <= 0.01f || r >= 3.9f) continue;
        if (amr_absf(a) < 0.35f && r < front) front = r;
        if (a > 0.40f && a < 1.50f && r < left) left = r;
        if (a < -0.40f && a > -1.50f && r < right) right = r;
    }
    amr_vcp_printf("VIEW n=%d front=%.2f left=%.2f right=%.2f near=%.2f@%.0f\r\n",
                   count, front, left, right, nearest, near_deg);
    amr_vcp_printf("VIEW2 %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f\r\n",
                   sect[0], sect[1], sect[2], sect[3], sect[4], sect[5],
                   sect[6], sect[7], sect[8], sect[9], sect[10], sect[11]);
}

static void bench_pulse(int left_duty, int right_duty, unsigned ms)
{
    unsigned elapsed = 0;

    while (elapsed < ms && !amr_estop_latched()) {
        amr_motor_raw(left_duty, right_duty);
        HAL_Delay(10);
        amr_wdg_kick();
        elapsed += 10;
    }
    amr_motor_raw(0, 0);
}

static void bench_duty(int left_duty, int right_duty, unsigned ms)
{
    int32_t left, right;
    float dl, dr;

    amr_motor_read(&left, &right);
    bench_pulse(left_duty, right_duty, ms);
    HAL_Delay(60);
    amr_motor_read(&left, &right);
    dl = (float)left / AMR_LEFT_COUNTS_PER_M;
    dr = (float)right / AMR_RIGHT_COUNTS_PER_M;
    amr_vcp_printf("PULSE l=%d r=%d ms=%u dL=%.3f dR=%.3f\r\n",
                   left_duty, right_duty, ms, dl, dr);
}

static void bench_cal(void)
{
    int32_t left, right;

    amr_motor_read(&left, &right);
    bench_pulse(600, 0, 400);
    amr_motor_read(&left, &right);
    amr_vcp_printf("CAL L+ d=%ld\r\n", (long)left);
    HAL_Delay(400);

    amr_motor_read(&left, &right);
    bench_pulse(-600, 0, 400);
    amr_motor_read(&left, &right);
    amr_vcp_printf("CAL L- d=%ld\r\n", (long)left);
    HAL_Delay(400);

    amr_motor_read(&left, &right);
    bench_pulse(0, 600, 400);
    amr_motor_read(&left, &right);
    amr_vcp_printf("CAL R+ d=%ld\r\n", (long)right);
    HAL_Delay(400);

    amr_motor_read(&left, &right);
    bench_pulse(0, -600, 400);
    amr_motor_read(&left, &right);
    amr_vcp_printf("CAL R- d=%ld\r\n", (long)right);
    HAL_Delay(300);

    amr_motor_hold();
    amr_vcp_printf("CAL th=%.3f\r\n", imu_theta);
}

static void report(void)
{
    AmrPose pose = mission.pose;
    static uint16_t last_faults;
    uint16_t faults = amr_fault_bits();
    int gcx = 0;
    int gcy = 0;
    int glo = 0;

    if (amr_map_xy_to_cell(mission.goal.x, mission.goal.y, &gcx, &gcy)) {
        glo = (int)mission.map.lo[gcy * AMR_MAP_W + gcx];
    }

    if (faults != last_faults) {
        amr_vcp_printf("FAULT fs=0x%02x was=0x%02x es=%s\r\n", faults, last_faults,
                       amr_estop_source());
        last_faults = faults;
    }

    amr_vcp_printf("AMR st=%s run=%d pose=%.2f,%.2f,%.2f icp=%d map=%u path=%u "
                   "np=%.1f diag=%d front=%.2f left=%.2f right=%.2f "
                   "glo=%d gd=%u "
                   "scan=%lu "
                   "cmd=%.2f,%.2f imu=%lu/%lu gz=%.1f gpk=%.1f bad=%lu lid=%lu/%lu/%lu gaps=%lu flt=%lu rty=%lu "
                   "fs=0x%02x knob=%u/%u es=%d e1=%d hz=%lu oz=%lu iz=%lu sk=%lu mp=%lu rb=%lu "
                   "wd=%.3f,%.3f rst=%s\r\n",
                   amr_state_name(mission.state), started ? 1 : 0,
                   pose.x, pose.y, pose.theta, mission.icp.valid ? 1 : 0,
                   amr_map_occupied_count(&mission.map), mission.path.count,
                   mission.no_path_timer, amr_plan_diag,
                   mission.dbg_front, mission.dbg_left, mission.dbg_right,
                   glo, (unsigned)amr_map_xy_dist(&mission.map, mission.goal.x, mission.goal.y),
                   (unsigned long)amr_lidar_stats.valid,
                   mission.last_cmd.v, mission.last_cmd.w,
                   (unsigned long)imu_samples, (unsigned long)imu_errors,
                   imu_gz_dps, imu_gz_peak, (unsigned long)imu_bad,
                   (unsigned long)amr_lidar_stats.bytes,
                   (unsigned long)amr_lidar_stats.scans,
                   (unsigned long)amr_lidar_stats.bad,
                   (unsigned long)amr_lidar_stats.gaps,
                   (unsigned long)amr_lidar_stats.faults,
                   (unsigned long)amr_lidar_stats.restarts,
                   faults, amr_knob_raw(), amr_knob_permille(),
                   amr_estop_latched() ? 1 : 0, amr_estop_ext_present() ? 1 : 0,
                   (unsigned long)(dbg_loops - dbg_loops_last),
                   (unsigned long)dbg_oled_ms, (unsigned long)dbg_int_ms,
                   (unsigned long)dbg_scan_ms, (unsigned long)dbg_map_ms,
                   (unsigned long)dbg_reb_ms,
                   dbg_dl_sum - dbg_dl_last, dbg_dr_sum - dbg_dr_last,
                   amr_reset_cause());
    dbg_dl_last = dbg_dl_sum;
    dbg_dr_last = dbg_dr_sum;
    dbg_loops_last = dbg_loops;
    dbg_oled_ms = 0;
    dbg_int_ms = 0;
    dbg_scan_ms = 0;
    dbg_map_ms = 0;
    dbg_reb_ms = 0;
    imu_gz_peak = 0.0f;
}

static void oled_status(void)
{
    if (!amr_oled_present()) return;
    amr_oled_text(0, "EBU6470U AMR");
    amr_oled_text(1, amr_state_name(mission.state));
    amr_oled_value(2, "X ", mission.pose.x, 2);
    amr_oled_value(3, "Y ", mission.pose.y, 2);
    amr_oled_value(4, "H ", mission.pose.theta, 2);
    amr_oled_value(5, "LID ", (float)amr_lidar_stats.scans, 0);
    amr_oled_value(6, "MAP ", (float)amr_map_occupied_count(&mission.map), 0);
    if (amr_estop_latched()) {
        amr_oled_text(7, "ESTOP  X=CLR");
    } else if (amr_fault_bits() != 0u) {
        amr_oled_text(7, "FAULT  SEE VCP");
    } else {
        amr_oled_text(7, started ? "RUN  BT:GO/X" : "IDLE BT:S/E/GO");
    }
}

/* Re-seat the run at a new start cell, keeping the arena frame. */
static void mission_restart(float sx, float sy, float gx, float gy)
{
    AmrPose start = { sx, sy, 0.0f };
    AmrPose goal = { gx, gy, 0.0f };

    amr_mission_init(&mission, &start, &goal);
    theta_ref = imu_theta;
    odom_pose.x = sx;
    odom_pose.y = sy;
    odom_pose.theta = 0.0f;
    theta_prev = 0.0f;
    started = false;
    amr_motor_hold();
}

int main(void)
{
    uint32_t imu_due, control_due, report_due, oled_due, last_control;
    float goal_x = GOAL_X;
    float goal_y = GOAL_Y;

    block4_motor_hold_low();
    amr_vcp_init();
    amr_vcp_write("\r\nEBU6470U AMR - OGM/ICP/A* - REAL\r\n");

    SystemCoreClockUpdate();
    if (SystemCoreClock != CORE_HZ) panic("CLK\r\n");
    if (HAL_Init() != HAL_OK) panic("HAL\r\n");
    amr_micros_init();
    if (!amr_i2c_init()) panic("I2C\r\n");
    if (!amr_lidar_init()) panic("LIDAR\r\n");
    amr_motor_init();
    amr_bt_init();
    amr_cmd_init_vcp();
    (void)amr_oled_init();
    amr_knob_init();
    amr_safety_init();

    mission_restart(START_X, START_Y, goal_x, goal_y);
    if (!amr_lidar_start()) panic("C1\r\n");

    imu_alive_at = HAL_GetTick();
    lidar_alive_at = imu_alive_at;
    amr_wdg_start();
    amr_vcp_printf("RST %s\r\n", amr_reset_cause());
    amr_vcp_write("READY: blue button or BT 'GO'\r\n");
    imu_due = HAL_GetTick();
    control_due = imu_due;
    report_due = imu_due;
    oled_due = imu_due;
    last_control = imu_due;

    for (;;) {
        uint32_t now = HAL_GetTick();
        float cx = 0.0f, cy = 0.0f;

        amr_wdg_kick();
        amr_knob_step(now);
        amr_safety_step(now);
        if (amr_estop_latched()) started = false;

        amr_lidar_poll(lidar_point, NULL);

        if ((uint32_t)imu_samples != imu_seen_samples) {
            imu_seen_samples = imu_samples;
            imu_alive_at = now;
        }
        if (amr_lidar_stats.bytes != lidar_seen_bytes) {
            lidar_seen_bytes = amr_lidar_stats.bytes;
            lidar_alive_at = now;
        }
        amr_safety_health((uint32_t)(now - imu_alive_at) < 500u,
                          (uint32_t)(now - lidar_alive_at) < 3000u,
                          mission.state == AMR_STATE_FAULT,
                          amr_knob_errors() == 0u);

        switch (amr_bt_poll(&cx, &cy)) {
        case AMR_BT_GO:
            if (amr_estop_latched()) {
                amr_vcp_write("ESTOP: send X first\r\n");
                break;
            }
            started = true;
            amr_vcp_write("BT: GO\r\n");
            break;
        case AMR_BT_STOP:
            started = false;
            amr_motor_hold();
            if (amr_estop_latched()) {
                amr_estop_clear();
                amr_vcp_write("BT: STOP, ESTOP cleared\r\n");
            } else {
                amr_vcp_write("BT: STOP\r\n");
            }
            break;
        case AMR_BT_RESET:
            mission_restart(odom_pose.x, odom_pose.y, goal_x, goal_y);
            amr_vcp_write("BT: RESET\r\n");
            break;
        case AMR_BT_SET_START:
            mission_restart(cx, cy, goal_x, goal_y);
            amr_vcp_printf("BT: START %.2f,%.2f\r\n", cx, cy);
            break;
        case AMR_BT_SET_GOAL:
            goal_x = cx;
            goal_y = cy;
            mission_restart(odom_pose.x, odom_pose.y, goal_x, goal_y);
            amr_vcp_printf("BT: GOAL %.2f,%.2f\r\n", cx, cy);
            break;
        case AMR_BT_FORWARD:
            started = false;
            amr_vcp_printf("BT: FORWARD %.3f\r\n", cx);
            bench_drive(cx);
            break;
        case AMR_BT_TURN:
            started = false;
            amr_vcp_printf("BT: TURN %.0f\r\n", cx);
            bench_turn(cx);
            break;
        case AMR_BT_COURSE:
            started = false;
            amr_vcp_printf("BT: COURSE %.2f %.0f\r\n", cx, cy);
            bench_course(cx, cy);
            break;
        case AMR_BT_VIEW:
            amr_vcp_write("BT: VIEW\r\n");
            bench_view();
            break;
        case AMR_BT_CAL:
            started = false;
            amr_vcp_write("BT: CAL\r\n");
            bench_cal();
            break;
        case AMR_BT_PULSE:
            started = false;
            bench_duty((int)cx, (int)cy, 1200);
            break;
        case AMR_BT_KNOB:
            amr_knob_set_enabled(!amr_knob_enabled());
            amr_vcp_printf("BT: KNOB %s raw=%u permille=%u\r\n",
                           amr_knob_enabled() ? "on" : "off",
                           amr_knob_raw(), amr_knob_permille());
            break;
        case AMR_BT_DUMP:
            dump_mirror = amr_bt_mirror();
            amr_bt_set_mirror(false);
            dump_row = 0;
            amr_vcp_printf("MAP %d %d %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f\r\n", AMR_MAP_W, AMR_MAP_H,
                           (double)AMR_MAP_OX, (double)AMR_MAP_OY, (double)AMR_MAP_RES,
                           (double)mission.goal.x, (double)mission.goal.y,
                           (double)mission.pose.x, (double)mission.pose.y,
                           (double)mission.pose.theta);
            break;
        case AMR_BT_MAPBT:
            bt_map_row = 0;
            amr_vcp_printf("MB %d x=%.2f y=%.2f th=%.1f res=%.2f\r\n", BT_MAP_N,
                           (double)odom_pose.x, (double)odom_pose.y,
                           (double)(odom_pose.theta * 57.2958f), (double)AMR_MAP_RES);
            break;
        case AMR_BT_QPUSH:
            if (path_n < PATH_MAX) {
                float metres = 0.0f;
                float degrees = 0.0f;

                if ((int)cy == 0) {
                    metres = cx;
                } else if ((int)cy == 1) {
                    degrees = cx;
                } else {
                    degrees = -cx;
                }
                path_m[path_n] = metres;
                path_d[path_n] = degrees;
                ++path_n;
                amr_vcp_printf("BT: Q%d m=%.2f d=%.0f\r\n", path_n, (double)metres,
                               (double)degrees);
            } else {
                amr_vcp_printf("BT: Q full\r\n");
            }
            break;
        case AMR_BT_QCLEAR:
            path_n = 0;
            amr_vcp_printf("BT: Q clear\r\n");
            break;
        case AMR_BT_QRUN:
            amr_vcp_printf("BT: Q run n=%d\r\n", path_n);
            for (int i = 0; i < path_n; ++i) {
                if (amr_estop_latched()) break;
                bench_course(path_m[i], path_d[i]);
            }
            amr_motor_hold();
            amr_vcp_printf("BT: Q done pose=%.2f,%.2f,%.1f\r\n", (double)odom_pose.x,
                           (double)odom_pose.y, (double)(odom_pose.theta * 57.2958f));
            break;
        default:
            break;
        }

        if (dump_row >= 0) {
            int burst = started ? 1 : 6;
            while (burst-- > 0 && dump_row >= 0) {
                char row[AMR_MAP_W + 6];
                int n = 3;
                row[0] = "0123456789abcdef"[(unsigned)dump_row >> 4];
                row[1] = "0123456789abcdef"[(unsigned)dump_row & 15u];
                row[2] = ' ';
                for (int x = 0; x < AMR_MAP_W; ++x) {
                    int8_t v = mission.map.lo[dump_row * AMR_MAP_W + x];
                    row[n++] = (v > AMR_LO_OCCUPIED) ? '#' : ((v < -5) ? '.' : ' ');
                }
                row[n++] = '\r';
                row[n++] = '\n';
                row[n] = 0;
                amr_vcp_write(row);
                if (++dump_row >= AMR_MAP_H) {
                    dump_row = -1;
                    amr_bt_set_mirror(dump_mirror);
                }
            }
        }

        if (bt_map_row >= 0 && amr_bt_tx_free() > 48u) {
            /* 10 cm survey map over Bluetooth: one row per loop pass, only walls. */
            char row[BT_MAP_N + 6];
            int n = 0;
            int y = BT_MAP_N - 1 - bt_map_row;

            row[n++] = "0123456789abcdef"[(unsigned)y >> 4];
            row[n++] = "0123456789abcdef"[(unsigned)y & 15u];
            row[n++] = ' ';
            for (int x = 0; x < BT_MAP_N; ++x) {
                int8_t top = -100;
                for (int dy = 0; dy < 2; ++dy) {
                    for (int dx = 0; dx < 2; ++dx) {
                        int8_t v = mission.map.lo[(y * 2 + dy) * AMR_MAP_W + x * 2 + dx];
                        if (v > top) top = v;
                    }
                }
                row[n++] = (top > AMR_LO_OCCUPIED) ? '#' : ' ';
            }
            row[n++] = '\r';
            row[n++] = '\n';
            row[n] = 0;
            amr_bt_write_async(row);
            if (++bt_map_row >= BT_MAP_N) bt_map_row = -1;
        }

        if (!imu_configured) {
            if ((int32_t)(now - imu_resume_at) >= 0) imu_step();
        } else if ((int32_t)(now - imu_due) >= 0) {
            imu_due = now + IMU_PERIOD_MS;
            imu_step();
        }

        if ((int32_t)(now - control_due) >= 0) {
            float dt = (now - last_control) / 1000.0f;
            control_due += CONTROL_MS;
            last_control = now;
            if (dt < 0.005f) dt = 0.005f;
            if (dt > 0.060f) dt = 0.060f;
            control_step(dt);
        }

        if ((int32_t)(now - report_due) >= 0) {
            report_due += REPORT_MS;
            report();
        }

        if ((int32_t)(now - oled_due) >= 0) {
            oled_due += started ? 1000u : 250u;
            oled_status();
        }

        {
            uint32_t t_o0 = HAL_GetTick();
            amr_oled_flush();
            {
                uint32_t d = HAL_GetTick() - t_o0;
                if (d > dbg_oled_ms) dbg_oled_ms = d;
            }
        }
        dbg_loops++;
    }
}
