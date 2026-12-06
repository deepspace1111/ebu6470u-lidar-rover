#include "sensor_i2c.h"
#include "sensor_time.h"
#include "serial_sensors.h"
#include "navigation_tasks.h"
#include "nav_display.h"
#include "rtos_period.h"
#include "../motor_startup.h"
#include "imu_heading.h"
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>
#ifdef BLOCK5_MAZE
#include "maze_runtime.h"
#endif

enum {
    CORE_HZ = 16000000,
    VCP_BAUD = 115200,
    IMU_ADDRESS = 0x68,
    IMU_PERIOD_MS = 10,
    BT_PERIOD_MS = 50,
    OLED_PERIOD_MS = 50,
    SECTOR_COUNT = 36
};

typedef struct {
    TelemetryPoint point;
    uint32_t tick;
} Sector;

static Sector staging_sectors[SECTOR_COUNT], sectors[SECTOR_COUNT];
static osMutexId_t telemetry_lock;
static int16_t heading_cdeg;
static uint32_t heading_tick;
static bool heading_ready;

static osSemaphoreId_t imu_signal;
static volatile uint32_t imu_irq_count, imu_dropped, imu_samples, imu_errors;
static volatile uint32_t imu_max_read_us, imu_max_gap;
static volatile uint32_t oled_runs, oled_faults, oled_max_gap;
static osThreadId_t imu_thread, lidar_thread, bt_thread, vcp_thread;

void block4_kernel_assert(void)
{
    __disable_irq();
    block4_motor_hold_low();
    for (;;) { __NOP(); }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    block4_kernel_assert();
}

void HardFault_Handler(void) { block4_kernel_assert(); }
void MemManage_Handler(void) { block4_kernel_assert(); }
void BusFault_Handler(void) { block4_kernel_assert(); }
void UsageFault_Handler(void) { block4_kernel_assert(); }

/* FreeRTOS owns SysTick. HAL timeouts run from TIM6, even before the scheduler. */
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

static void sensor_clock_start(void)
{
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->PSC = CORE_HZ / 1000000u - 1u;
    TIM7->ARR = 0xFFFFu;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->CR1 = TIM_CR1_CEN;
}

static void vcp_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15u << 8)) | (7u << 8);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 4)) | (2u << 4);
    USART2->BRR = (CORE_HZ + VCP_BAUD / 2u) / VCP_BAUD;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void vcp_write(const char *text)
{
    while (*text) {
        while (!(USART2->SR & USART_SR_TXE)) { __NOP(); }
        USART2->DR = (uint8_t)*text++;
    }
}

static void imu_timer_start(void)
{
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->PSC = CORE_HZ / 1000u - 1u;
    TIM5->ARR = IMU_PERIOD_MS - 1u;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->SR = 0;
    TIM5->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM5_IRQn, 6);
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    NVIC_EnableIRQ(TIM5_IRQn);
    TIM5->CR1 = TIM_CR1_CEN;
}

void TIM5_IRQHandler(void)
{
    TIM5->SR = 0;
    ++imu_irq_count;
    if (osSemaphoreRelease(imu_signal) != osOK) ++imu_dropped;
}

static void publish_heading(const ImuHeading *imu, uint32_t tick, bool ready)
{
    int16_t centidegrees = (int16_t)(imu->degrees * 100.0f);
    configASSERT(osMutexAcquire(telemetry_lock, osWaitForever) == osOK);
    heading_cdeg = centidegrees;
    heading_tick = tick;
    heading_ready = ready;
    configASSERT(osMutexRelease(telemetry_lock) == osOK);
#ifdef BLOCK4_REAL_DRIVE
    navigation_heading(centidegrees, tick, ready);
#endif
}

static void imu_task(void *argument)
{
    static const uint8_t config[][2] = {
        {0x6B, 0x01}, {0x6C, 0}, {0x1A, 3}, {0x19, 9}, {0x1B, 0}, {0x1C, 0}
    };
    ImuHeading imu = {0};
    uint32_t resume_at = osKernelGetTickCount() + 100u;
    uint32_t previous_sample = 0;
    unsigned configured = 0;
    (void)argument;
    imu_timer_start();
    for (;;) {
        uint32_t tick;
        configASSERT(osSemaphoreAcquire(imu_signal, osWaitForever) == osOK);
        tick = osKernelGetTickCount();
        if ((int32_t)(tick - resume_at) < 0) continue;
        if (configured < sizeof config / sizeof config[0]) {
            uint8_t value = config[configured][1];
            if (sensor_i2c_write(IMU_ADDRESS, config[configured][0], &value, 1)) {
                if (++configured == 1) resume_at = tick + 100u;
                continue;
            }
        } else {
            uint8_t data[14];
            uint16_t begin = sensor_time_us();
            if (sensor_i2c_read(IMU_ADDRESS, 0x3B, data, sizeof data)) {
                uint32_t elapsed = sensor_elapsed_us(begin);
                uint32_t gap = tick - previous_sample;
                bool ready = imu_heading_update(&imu, data, tick) != 0;
                if (elapsed > imu_max_read_us) imu_max_read_us = elapsed;
                if (previous_sample && gap > imu_max_gap) imu_max_gap = gap;
                previous_sample = tick;
                ++imu_samples;
                publish_heading(&imu, tick, ready);
                resume_at = tick;
                continue;
            }
        }
        ++imu_errors;
        configured = 0;
        previous_sample = 0;
        memset(&imu, 0, sizeof imu);
        publish_heading(&imu, tick, false);
        resume_at = tick + 100u;
    }
}

static void lidar_point(const LidarPoint *point, void *context)
{
    unsigned index = point->angle_q6 / 640u;
    staging_sectors[index].point.angle_q6 = point->angle_q6;
    staging_sectors[index].point.distance_q2 = point->distance_q2;
    staging_sectors[index].tick = *(uint32_t *)context;
#ifdef BLOCK5_MAZE
    maze_scan_point(point, *(uint32_t *)context);
#endif
}

static void publish_sectors(void)
{
    configASSERT(osMutexAcquire(telemetry_lock, osWaitForever) == osOK);
    memcpy(sectors, staging_sectors, sizeof sectors);
    configASSERT(osMutexRelease(telemetry_lock) == osOK);
#ifdef BLOCK5_MAZE
    maze_scan_publish();
#endif
}

static void clear_sectors(void)
{
#ifdef BLOCK5_MAZE
    maze_scan_clear();
#endif
    memset(staging_sectors, 0, sizeof staging_sectors);
    publish_sectors();
}

static void lidar_task(void *argument)
{
    (void)argument;
    lidar_receive(lidar_point, publish_sectors, clear_sectors);
}

static void bluetooth_task(void *argument)
{
    uint32_t deadline, health_tick, last_samples;
    unsigned index = 0, slot = 0;
    (void)argument;
    /* Keep HC-04 RX quiet while the module starts. */
    osDelay(600);
    deadline = health_tick = osKernelGetTickCount();
    last_samples = imu_samples;
    for (;;) {
        TelemetryPoint points[TELEMETRY_POINTS];
        uint16_t words[TELEMETRY_AUX_WORDS];
        uint32_t now;
        uint8_t count = 0, tag = 0;
        unsigned point_budget = TELEMETRY_POINTS;
        int16_t heading;
        bool valid;
        if (++slot == 20u) {
            NavDisplayStatus display;
            uint32_t scans = lidar_stats.scans, samples = imu_samples;
            uint32_t tick = osKernelGetTickCount();
            nav_display_status(&display);
            words[0] = (uint16_t)scans;
            words[1] = (uint16_t)(scans >> 16);
            words[2] = (uint16_t)lidar_stats.queue_drops;
            words[3] = (uint16_t)((samples - last_samples) * 1000u / (tick - health_tick));
            words[4] = (uint16_t)imu_dropped;
            words[5] = (uint16_t)((oled_faults & 0x7fffu) | (display.ready ? 0x8000u : 0u));
            health_tick = tick;
            last_samples = samples;
            tag = BT_HEALTH;
            slot = 0;
        } else if (slot % 4u == 0u) {
            NavTrackingStatus track;
            navigation_tracking_status(&track);
            words[0] = (uint16_t)track.revision;
            words[1] = (uint16_t)track.pose.x;
            words[2] = (uint16_t)track.pose.y;
            words[3] = (uint16_t)track.target.x;
            words[4] = (uint16_t)track.target.y;
            words[5] = (uint16_t)(track.reached | (track.count << 6) |
                                  ((unsigned)track.state << 12) | (track.loaded ? 0x8000u : 0u));
#ifdef BLOCK4_REAL_DRIVE
            tag = BT_NAV_REAL;
#else
            tag = BT_NAV_SIM;
#endif
        }
        if (tag) point_budget = 2;
        configASSERT(osMutexAcquire(telemetry_lock, osWaitForever) == osOK);
        now = osKernelGetTickCount();
        for (unsigned sent = 0; sent < point_budget; ++sent) {
            const Sector *sector = &sectors[index];
            if (sector->point.distance_q2 && now - sector->tick < 400u)
                points[count++] = sector->point;
            index = (index + 1u) % SECTOR_COUNT;
        }
        heading = heading_cdeg;
        valid = heading_ready && now - heading_tick <= 100u;
        configASSERT(osMutexRelease(telemetry_lock) == osOK);
        bluetooth_send(heading, valid, points, count, tag, words);
        rtos_wait_period(&deadline, BT_PERIOD_MS);
    }
}

static void display_task(void *argument)
{
    uint32_t deadline = osKernelGetTickCount();
    uint32_t retry_at = deadline + 100u, previous = deadline;
    (void)argument;
    for (;;) {
        NavTrackingStatus track;
        uint32_t now, gap;
        int16_t heading;
        bool valid;
        rtos_wait_period(&deadline, OLED_PERIOD_MS);
        now = osKernelGetTickCount();
        gap = now - previous;
        previous = now;
        ++oled_runs;
        if (gap > oled_max_gap) oled_max_gap = gap;
        if ((int32_t)(now - retry_at) < 0) continue;

        navigation_tracking_status(&track);
        configASSERT(osMutexAcquire(telemetry_lock, osWaitForever) == osOK);
        heading = heading_cdeg;
        valid = heading_ready && osKernelGetTickCount() - heading_tick <= 100u;
        configASSERT(osMutexRelease(telemetry_lock) == osOK);
        if (nav_display_update(&track, heading, valid)) {
            retry_at = now;
        } else {
            ++oled_faults;
            retry_at = now + 1000u;
        }
    }
}

static void report_task(void *argument)
{
    uint32_t deadline = osKernelGetTickCount();
#ifndef BLOCK4_REAL_DRIVE
    uint32_t last_report = deadline;
    uint32_t last_samples = 0, last_bytes = 0, last_frames = 0;
    uint32_t reported_revision = 0;
#endif
    (void)argument;
    for (;;) {
        char line[220];
        rtos_wait_period(&deadline, 1000u);
#ifndef BLOCK4_REAL_DRIVE
        uint32_t samples, bytes, frames, now, hal_tick, interval;
        int16_t heading;
        bool valid;
        configASSERT(osMutexAcquire(telemetry_lock, osWaitForever) == osOK);
        now = osKernelGetTickCount();
        hal_tick = HAL_GetTick();
        heading = heading_cdeg;
        valid = heading_ready && now - heading_tick <= 100u;
        configASSERT(osMutexRelease(telemetry_lock) == osOK);
        samples = imu_samples;
        bytes = lidar_stats.bytes;
        frames = bluetooth_stats.frames;
        interval = now - last_report;
        snprintf(line, sizeof line,
                 "C1 ht=%lu tc=%lu valid=%lu scans=%lu bad=%lu gaps=%lu faults=%lu qdrop=%lu parsed_Bps=%lu max_copy_latency_us=%lu max_parse_us=%lu\r\n",
                 (unsigned long)lidar_stats.half, (unsigned long)lidar_stats.full,
                 (unsigned long)lidar_stats.valid, (unsigned long)lidar_stats.scans,
                 (unsigned long)lidar_stats.bad, (unsigned long)lidar_stats.gaps,
                 (unsigned long)lidar_stats.faults, (unsigned long)lidar_stats.queue_drops,
                 (unsigned long)((bytes - last_bytes) * 1000u / interval),
                 (unsigned long)lidar_stats.max_latency_us,
                 (unsigned long)lidar_stats.max_parse_us);
        vcp_write(line);
        snprintf(line, sizeof line,
                 "IMU samples_s=%lu irq=%lu missed=%lu faults=%lu heading_cdeg=%d ready=%u max_gap_ms=%lu max_read_us=%lu BT bytes_s=%lu frames=%lu busy=%lu errors=%lu\r\n",
                 (unsigned long)((samples - last_samples) * 1000u / interval),
                 (unsigned long)imu_irq_count,
                 (unsigned long)imu_dropped, (unsigned long)imu_errors, (int)heading, (unsigned)valid,
                 (unsigned long)imu_max_gap, (unsigned long)imu_max_read_us,
                 (unsigned long)((frames - last_frames) * (TELEMETRY_SIZE * 1000u) / interval),
                 (unsigned long)frames,
                 (unsigned long)bluetooth_stats.busy, (unsigned long)bluetooth_stats.faults);
        vcp_write(line);
        snprintf(line, sizeof line,
                 "RTOS tick=%lu hal_tick=%lu stack_free_bytes imu=%lu lidar=%lu bt=%lu report=%lu\r\n",
                 (unsigned long)now, (unsigned long)hal_tick,
                 (unsigned long)osThreadGetStackSpace(imu_thread),
                 (unsigned long)osThreadGetStackSpace(lidar_thread),
                 (unsigned long)osThreadGetStackSpace(bt_thread),
                 (unsigned long)osThreadGetStackSpace(vcp_thread));
        vcp_write(line);
#endif
#ifdef BLOCK5_MAZE
        maze_status_line(line, sizeof line);
        vcp_write(line);
#else
        NavTrackingStatus tracking;
        navigation_tracking_status(&tracking);
#ifndef BLOCK4_REAL_DRIVE
        if (tracking.loaded && tracking.revision != reported_revision) {
            const char *state = "READY";
            if (tracking.path_result == NAV_PATH_STOPPED) state = "STOPPED";
            if (tracking.path_result == NAV_PATH_OUT_OF_RANGE) state = "OUT_OF_RANGE";
            snprintf(line, sizeof line,
                     "NAV id=%lu state=%s x_mm=%ld y_mm=%ld waypoints=%u\r\n",
                     (unsigned long)tracking.revision, state, (long)tracking.target.x,
                     (long)tracking.target.y, tracking.count);
            vcp_write(line);
            reported_revision = tracking.revision;
        }
#endif
#ifdef BLOCK4_REAL_DRIVE
        snprintf(line, sizeof line,
                 "ENC cycles=%lu max_gap_ms=%lu e1=%d e2=%ld\r\n",
                 (unsigned long)tracking.cycles,
                 (unsigned long)tracking.max_gap_ms, (int)(int16_t)TIM8->CNT, (long)(int32_t)TIM2->CNT);
#else
        snprintf(line, sizeof line,
                 "TRACK mode=SIM id=%lu state=%s x_mm=%ld y_mm=%ld points=%u/%u cycles=%lu max_gap_ms=%lu\r\n",
                 (unsigned long)tracking.revision, nav_follow_state_name(tracking.state),
                 (long)tracking.pose.x, (long)tracking.pose.y,
                 tracking.reached, tracking.count, (unsigned long)tracking.cycles,
                 (unsigned long)tracking.max_gap_ms);
#endif
        vcp_write(line);
#endif
#ifndef BLOCK4_REAL_DRIVE
        snprintf(line, sizeof line, "NAV_RX accepted=%lu invalid=%lu rx_faults=%lu cmd_drops=%lu\r\n",
                 (unsigned long)nav_accepted, (unsigned long)nav_rejected,
                 (unsigned long)nav_rx_faults, (unsigned long)nav_queue_drops);
        vcp_write(line);
        NavDisplayStatus display;
        uint16_t wait_us, hold_us;
        nav_display_status(&display);
        sensor_i2c_lock_timing(&wait_us, &hold_us);
        snprintf(line, sizeof line,
                 "OLED ready=%u runs=%lu updates=%lu blocks=%lu faults=%lu max_gap_ms=%lu i2c_wait_us=%u i2c_hold_us=%u\r\n",
                 (unsigned)display.ready, (unsigned long)oled_runs, (unsigned long)display.refreshes,
                 (unsigned long)display.blocks, (unsigned long)oled_faults,
                 (unsigned long)oled_max_gap, (unsigned)wait_us, (unsigned)hold_us);
        vcp_write(line);
        last_samples = samples;
        last_bytes = bytes;
        last_frames = frames;
        last_report = now;
#endif
    }
}

int main(void)
{
    static const osMutexAttr_t telemetry_attr = {
        .name = "Telemetry", .attr_bits = osMutexPrioInherit
    };
    static const osThreadAttr_t imu_attr = {
        .name = "IMU", .priority = osPriorityHigh, .stack_size = 1024
    };
    static const osThreadAttr_t lidar_attr = {
        .name = "Lidar", .priority = osPriorityAboveNormal, .stack_size = 1536
    };
    static const osThreadAttr_t bt_attr = {
        .name = "BT TX", .priority = osPriorityNormal, .stack_size = 768
    };
    static const osThreadAttr_t vcp_attr = {
        .name = "VCP report", .priority = osPriorityBelowNormal, .stack_size = 1536
    };
    static const osThreadAttr_t display_attr = {
        .name = "OLED", .priority = osPriorityBelowNormal, .stack_size = 1280
    };
    SystemCoreClockUpdate();
    configASSERT(SystemCoreClock == CORE_HZ);
    vcp_init();
#if defined(BLOCK5_MAZE)
    vcp_write("\r\nBLOCK5 LIDAR MAZE\r\n");
#elif defined(BLOCK4_REAL_DRIVE)
    vcp_write("\r\nBLOCK4 REAL\r\n");
#else
    vcp_write("\r\nBLOCK4 PART2 SENSOR RTOS - MOTORS DISABLED\r\n");
#endif
    configASSERT(HAL_Init() == HAL_OK);
    sensor_clock_start();
    configASSERT(osKernelInitialize() == osOK);
    imu_signal = osSemaphoreNew(1, 0, NULL);
    telemetry_lock = osMutexNew(&telemetry_attr);
    configASSERT(imu_signal && telemetry_lock);
    configASSERT(sensor_i2c_init() && serial_sensors_init());
    configASSERT(navigation_init());
    imu_thread = osThreadNew(imu_task, NULL, &imu_attr);
    lidar_thread = osThreadNew(lidar_task, NULL, &lidar_attr);
    bt_thread = osThreadNew(bluetooth_task, NULL, &bt_attr);
    vcp_thread = osThreadNew(report_task, NULL, &vcp_attr);
    configASSERT(imu_thread && lidar_thread && bt_thread && vcp_thread);
    configASSERT(osThreadNew(display_task, NULL, &display_attr) != NULL);
#ifndef BLOCK4_REAL_DRIVE
    vcp_write("START tick_hz=1000 lidar_queue=4 imu_ms=10 bt_ms=50 oled_ms=50\r\n");
#endif
    osKernelStart();
    block4_kernel_assert();
    return 1;
}
