#include "stm32f4xx.h"
#ifdef BLOCK3_HAL
#include "stm32f4xx_hal.h"
#endif
#ifdef BLOCK3_C1
#include "lidar_scan.h"
#include <stdio.h>
#endif
#ifdef BLOCK3_INTEGRATED
#include "block3_peripherals.h"
#endif

/* Reset clock configuration: HSI 16 MHz, APB1 undivided. */
#define VCP_BRR ((16000000u + 115200u / 2u) / 115200u)

static volatile uint32_t ticks;

void SysTick_Handler(void)
{
    ++ticks;
#ifdef BLOCK3_HAL
    HAL_IncTick();
#endif
}

static void vcp_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15u << 8)) | (7u << 8);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 4)) | (2u << 4);
    USART2->BRR = VCP_BRR;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void log_text(const char *p)
{
    for (; *p; ++p) {
        while (!(USART2->SR & USART_SR_TXE)) {}
        USART2->DR = (uint8_t)*p;
    }
}

#ifdef BLOCK3_C1
#define HALF 1024u
static volatile uint8_t raw[2 * HALF];
static uint8_t snapshot[HALF];
static volatile uint32_t epoch, half_ready, ready_at, ht, tc, errors;
static volatile uint32_t last_irq_cycles, half_period_cycles, half_events;
static uint32_t consumed, observed_errors;
static volatile uint32_t gaps;
static LidarScan scan;
static volatile LidarPoint latest;
static volatile uint32_t ore, framing, noise;
static uint32_t max_processing_cycles, lidar_bytes, previous_bytes;
static uint32_t last_progress;
static char diagnostics[640];
static size_t diag_offset, diag_length;

#ifdef BLOCK3_HAL
static UART_HandleTypeDef lidar_uart;
static DMA_HandleTypeDef lidar_dma;
static int lidar_hal_ready;
static volatile int lidar_hal_fault;
static volatile uint32_t lidar_dma_errors;
#endif

static void pump_diagnostics(void)
{
    if (diag_offset < diag_length && (USART2->SR & USART_SR_TXE))
        USART2->DR = (uint8_t)diagnostics[diag_offset++];
}

#ifdef BLOCK3_INTEGRATED
#define SECTORS 36u
static TelemetryPoint sectors[SECTORS];
static uint32_t sector_time[SECTORS];
static unsigned next_sector;

static void send_telemetry(uint32_t now)
{
    TelemetryPoint points[TELEMETRY_POINTS];
    uint8_t count = 0;
    for (unsigned i = 0; i < TELEMETRY_POINTS; ++i) {
        unsigned sector = next_sector;
        next_sector = (next_sector + 1u) % SECTORS;
        if (sectors[sector].distance_q2 && now - sector_time[sector] < 400u)
            points[count++] = sectors[sector];
    }
    int16_t heading;
    int valid = block3_heading(now, &heading);
    block3_bt_send(heading, valid, points, count);
}
#endif

static void point_sink(const LidarPoint *p, void *context)
{
    (void)context;
    latest = *p;
#ifdef BLOCK3_INTEGRATED
    unsigned sector = p->angle_q6 / 640u;
    sectors[sector].angle_q6 = p->angle_q6;
    sectors[sector].distance_q2 = p->distance_q2;
    sector_time[sector] = ticks;
#endif
}

static void record_half(unsigned half)
{
    uint32_t timestamp = DWT->CYCCNT;
    if (half_events) half_period_cycles = timestamp - last_irq_cycles;
    last_irq_cycles = timestamp;
    ++half_events;
    half_ready = half;
    ready_at = ticks;
    ++epoch;
}

#ifdef BLOCK3_HAL
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *uart) //h
{
    if (uart == &lidar_uart) {
        ++ht;
        record_half(0);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) //h
{
    if (uart == &lidar_uart) {
        ++tc;
        record_half(1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &lidar_uart) {
        if (uart->ErrorCode & HAL_UART_ERROR_ORE) ++ore;
        if (uart->ErrorCode & HAL_UART_ERROR_FE) ++framing;
        if (uart->ErrorCode & HAL_UART_ERROR_NE) ++noise;
        if (uart->ErrorCode & HAL_UART_ERROR_DMA) ++lidar_dma_errors;
        ++errors;
        lidar_hal_fault = 1;
    } else {
        block3_bt_uart_error(uart);
    }
}

void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&lidar_uart); }
void DMA2_Stream2_IRQHandler(void) { HAL_DMA_IRQHandler(&lidar_dma); }

static void lidar_command(uint8_t command)
{
    uint8_t bytes[] = {0xA5, command};
    if (HAL_UART_Transmit(&lidar_uart, bytes, sizeof(bytes), 2) != HAL_OK) {
        ++errors;
        lidar_hal_fault = 1;
    }
}

static int lidar_hal_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);
    lidar_uart.Instance = USART1;
    lidar_uart.Init.BaudRate = 460800u;
    lidar_uart.Init.WordLength = UART_WORDLENGTH_8B;
    lidar_uart.Init.StopBits = UART_STOPBITS_1;
    lidar_uart.Init.Parity = UART_PARITY_NONE;
    lidar_uart.Init.Mode = UART_MODE_TX_RX;
    lidar_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    lidar_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    lidar_dma.Instance = DMA2_Stream2;
    lidar_dma.Init.Channel = DMA_CHANNEL_4;
    lidar_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    lidar_dma.Init.MemInc = DMA_MINC_ENABLE;
    lidar_dma.Init.Mode = DMA_CIRCULAR;
    __HAL_LINKDMA(&lidar_uart, hdmarx, lidar_dma);
    return HAL_DMA_Init(&lidar_dma) == HAL_OK && HAL_UART_Init(&lidar_uart) == HAL_OK;
}
#else
void USART1_IRQHandler(void)
{
    uint32_t status = USART1->SR;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        USART1->CR3 = 0;
        (void)USART1->DR;
        if (status & USART_SR_ORE) ++ore;
        if (status & USART_SR_FE) ++framing;
        if (status & USART_SR_NE) ++noise;
        ++errors;
    }
}

void DMA2_Stream2_IRQHandler(void)
{
    uint32_t flags = DMA2->LISR;
    DMA2->LIFCR = 0x003D0000u;
    if (flags & (DMA_LISR_TEIF2 | DMA_LISR_DMEIF2 | DMA_LISR_FEIF2)) ++errors;
    if (flags & DMA_LISR_HTIF2) ++ht;
    if (flags & DMA_LISR_TCIF2) ++tc;
    if ((flags & (DMA_LISR_HTIF2 | DMA_LISR_TCIF2)) ==
                 (DMA_LISR_HTIF2 | DMA_LISR_TCIF2)) {
        ++errors;
    } else if (flags & (DMA_LISR_HTIF2 | DMA_LISR_TCIF2)) {
        record_half((flags & DMA_LISR_TCIF2) ? 1u : 0u);
    }
}

static void lidar_command(uint8_t command)
{
    while (!(USART1->SR & USART_SR_TXE)) {}
    USART1->DR = 0xA5;
    while (!(USART1->SR & USART_SR_TXE)) {}
    USART1->DR = command;
    while (!(USART1->SR & USART_SR_TC)) {}
}
#endif

static void lidar_stop(void)
{
#ifdef BLOCK3_HAL
    NVIC_DisableIRQ(DMA2_Stream2_IRQn);
    NVIC_DisableIRQ(USART1_IRQn);
    if (!lidar_hal_ready) lidar_hal_ready = lidar_hal_init();
    if (lidar_hal_ready) {
        (void)HAL_UART_AbortReceive(&lidar_uart);
        NVIC_ClearPendingIRQ(DMA2_Stream2_IRQn);
        NVIC_ClearPendingIRQ(USART1_IRQn);
        lidar_command(0x25);
    }
#else
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xffu << 4)) | (0x77u << 4);
    GPIOA->MODER = (GPIOA->MODER & ~(15u << 18)) | (10u << 18);
    USART1->BRR = (16000000u + 230400u) / 460800u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    USART1->CR3 = 0;
    NVIC_DisableIRQ(DMA2_Stream2_IRQn);
    DMA2_Stream2->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream2->CR & DMA_SxCR_EN) {}
    DMA2->LIFCR = 0x003D0000u;
    NVIC_ClearPendingIRQ(DMA2_Stream2_IRQn);
    lidar_command(0x25);
#endif
    lidar_scan_reset(&scan);
#ifdef BLOCK3_INTEGRATED
    for (unsigned i = 0; i < SECTORS; ++i) sectors[i].distance_q2 = 0;
#endif
    consumed = epoch;
    observed_errors = errors;
    half_events = half_period_cycles = 0;
}

static void lidar_start(void)
{
#ifdef BLOCK3_HAL
    lidar_hal_fault = 0;
    if (!lidar_hal_ready ||
        HAL_UART_Receive_DMA(&lidar_uart, (uint8_t *)raw, sizeof(raw)) != HAL_OK) {
        ++errors;
        lidar_hal_fault = 1;
        return;
    }
    NVIC_EnableIRQ(DMA2_Stream2_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
#else
    (void)USART1->SR;
    (void)USART1->DR;
    DMA2->LIFCR = 0x003D0000u;
    DMA2_Stream2->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream2->M0AR = (uint32_t)raw;
    DMA2_Stream2->NDTR = 2u * HALF;
    DMA2_Stream2->CR = (4u << 25) | DMA_SxCR_MINC | DMA_SxCR_CIRC |
        DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
    NVIC_EnableIRQ(DMA2_Stream2_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
    DMA2_Stream2->CR |= DMA_SxCR_EN;
    USART1->CR3 = USART_CR3_DMAR | USART_CR3_EIE;
#endif
    lidar_command(0x20);
    last_progress = ticks;
}

static int half_is_inactive(uint32_t half)
{
    uint32_t left = DMA2_Stream2->NDTR;
    return left != 0u && (half == 0u ? left <= HALF : left > HALF);
}

static void consume(void)
{
    __disable_irq();
    uint32_t sequence = epoch;
    uint32_t half = half_ready;
    uint32_t time = ready_at;
    uint32_t fault = errors;
    __enable_irq();
    if (fault != observed_errors) {
        observed_errors = fault;
        consumed = sequence;
        ++gaps;
        lidar_scan_gap(&scan);
        return;
    }
    if (sequence == consumed) return;
    if (sequence != consumed + 1u) {
        ++gaps;
        lidar_scan_gap(&scan);
    }
    consumed = sequence;
    if ((uint32_t)(ticks - time) < 20u && half_is_inactive(half)) {
        for (size_t i = 0; i < HALF; ++i) snapshot[i] = raw[half * HALF + i];
        __DMB();
        if (sequence == epoch && fault == errors && half_is_inactive(half) &&
            !(DMA2->LISR & (DMA_LISR_HTIF2 | DMA_LISR_TCIF2)) &&
            (uint32_t)(ticks - time) < 20u) {
            uint32_t begin = DWT->CYCCNT;
            lidar_scan_feed(&scan, snapshot, HALF, point_sink, 0);
            uint32_t duration = DWT->CYCCNT - begin;
            if (duration > max_processing_cycles) max_processing_cycles = duration;
            lidar_bytes += HALF;
            last_progress = ticks;
            return;
        }
    }
    ++gaps;
    lidar_scan_gap(&scan);
}

static void lidar_run(void)
{
    uint32_t last_log = ticks;
    uint32_t stopped_at = ticks;
    uint32_t retry_delay = 20u;
    int receiving = 0;
#ifdef BLOCK3_FAULT_TEST
    static const uint32_t fault_times[] = {5000u, 9000u, 13000u, 17000u, 22000u, 27000u};
    unsigned test_step = 0;
    uint32_t test_start = ticks;
#endif
#ifdef BLOCK3_INTEGRATED
    uint32_t last_send = ticks, prev_imu = 0, prev_bt = 0;
#endif
    for (;;) {
        uint32_t now = ticks;
        pump_diagnostics();
#ifdef BLOCK3_FAULT_TEST
        if (test_step < sizeof(fault_times) / sizeof(fault_times[0]) &&
            now - test_start >= fault_times[test_step]) {
            ++test_step;
            if (test_step <= 3u) {
                block3_test_next_imu_fault(test_step);
            } else if (test_step <= 5u) {
                NVIC_DisableIRQ(USART1_IRQn);
                NVIC_DisableIRQ(DMA2_Stream2_IRQn);
                lidar_uart.ErrorCode = test_step == 4u
                    ? HAL_UART_ERROR_ORE | HAL_UART_ERROR_FE | HAL_UART_ERROR_NE
                    : HAL_UART_ERROR_DMA;
                HAL_UART_ErrorCallback(&lidar_uart);
            } else {
                block3_test_next_bt_dma_fault();
            }
        }
#endif
        if (receiving &&
            (
#ifdef BLOCK3_HAL
             lidar_hal_fault ||
#endif
             !(USART1->CR3 & USART_CR3_DMAR) || !(DMA2_Stream2->CR & DMA_SxCR_EN) ||
             now - last_progress >= 5000u)) {
            ++gaps;
            lidar_stop();
            stopped_at = ticks;
            retry_delay = 1000u;
            receiving = 0;
        }
        if (!receiving && ticks - stopped_at >= retry_delay) {
            lidar_start();
            receiving = 1;
        }
        if (receiving) consume();
#ifdef BLOCK3_INTEGRATED
        block3_imu_poll(now);
        /* HC-04 requires a quiet UART during the first 300 ms after power-up. */
        if (now >= 600u && now - last_send >= 50u) {
            last_send = now;
            send_telemetry(now);
        }
#endif
        if ((uint32_t)(ticks - last_log) >= 1000u && diag_offset == diag_length) {
            uint32_t interval = ticks - last_log;
            last_log = ticks;
            int c1_length = snprintf(diagnostics, sizeof(diagnostics),
                     "C1 ht=%lu tc=%lu left=%lu valid=%lu scans=%lu bad=%lu gaps=%lu faults=%lu ore=%lu fe=%lu ne=%lu parsed_Bps=%lu half_us=%lu max_parse_us=%lu\r\n",
                     (unsigned long)ht, (unsigned long)tc,
                     (unsigned long)DMA2_Stream2->NDTR, (unsigned long)scan.valid,
                     (unsigned long)scan.scans, (unsigned long)scan.bad,
                     (unsigned long)gaps, (unsigned long)errors,
                     (unsigned long)ore, (unsigned long)framing, (unsigned long)noise,
                     (unsigned long)((lidar_bytes - previous_bytes) * 1000u / interval),
                     (unsigned long)(half_period_cycles / 16u),
                     (unsigned long)(max_processing_cycles / 16u));
            previous_bytes = lidar_bytes;
            if (c1_length < 0 || (size_t)c1_length >= sizeof(diagnostics)) continue;
            diag_length = (size_t)c1_length;
            diag_offset = 0;
#ifdef BLOCK3_INTEGRATED
            uint32_t imu_count = imu_samples, bt_count = bt_frames;
            int16_t heading;
            int heading_ready = block3_heading(ticks, &heading);
            int imu_length = snprintf(diagnostics + diag_length, sizeof(diagnostics) - diag_length,
                     "IMU samples_s=%lu faults=%lu missed=%lu heading_cdeg=%d ready=%d BT bytes_s=%lu frames=%lu busy=%lu errors=%lu flags=%08lX left=%lu\r\n",
                     (unsigned long)((imu_count - prev_imu) * 1000u / interval),
                     (unsigned long)imu_faults, (unsigned long)imu_missed,
                     (int)heading, heading_ready,
                     (unsigned long)((bt_count - prev_bt) * TELEMETRY_SIZE * 1000u / interval),
                     (unsigned long)bt_count, (unsigned long)bt_busy_slots, (unsigned long)bt_errors,
                     (unsigned long)bt_dma_flags, (unsigned long)bt_dma_left);
            prev_imu = imu_count;
            prev_bt = bt_count;
            if (imu_length > 0 && (size_t)imu_length < sizeof(diagnostics) - diag_length)
                diag_length += (size_t)imu_length;
#ifdef BLOCK3_HAL
            int fault_length = snprintf(diagnostics + diag_length, sizeof(diagnostics) - diag_length,
                     "ERR imu_nack=%lu imu_berr=%lu imu_timeout=%lu imu_busy=%lu c1_dma=%lu bt_dma=%lu\r\n",
                     (unsigned long)imu_nacks, (unsigned long)imu_bus_errors,
                     (unsigned long)imu_timeouts, (unsigned long)imu_bus_busy,
                     (unsigned long)lidar_dma_errors, (unsigned long)bt_dma_errors);
            if (fault_length > 0 && (size_t)fault_length < sizeof(diagnostics) - diag_length)
                diag_length += (size_t)fault_length;
#endif
#endif
        }
    }
}
#endif

int main(void)
{
#ifdef BLOCK3_FAULT_TEST
    static const char banner[] = "BLOCK3 FAULT TEST UART OK\r\n";
#else
    static const char banner[] = "BLOCK3 UART OK\r\n";
#endif
#ifdef BLOCK3_HAL
    HAL_Init();
#endif
    vcp_init();
#ifndef BLOCK3_HAL
    SysTick_Config(16000u);
#endif
#ifdef BLOCK3_C1
    log_text(banner);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#ifdef BLOCK3_INTEGRATED
    block3_peripherals_init();
#endif
    lidar_stop();
    lidar_run();
#else
    for (;;) {
        uint32_t start = ticks;
        log_text(banner);
        while ((uint32_t)(ticks - start) < 1000u) __WFI();
    }
#endif
}
