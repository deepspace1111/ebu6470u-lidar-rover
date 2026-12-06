#include "amr_lidar.h"

#include "sensor_time.h"
#include "stm32f4xx_hal.h"

#define RX_RING 8192u
#define CHUNK 32u
#define STALL_MS 1200u

volatile AmrLidarStats amr_lidar_stats;

static volatile uint8_t rx_ring[RX_RING];
static volatile uint16_t rx_head, rx_tail;
static uint8_t chunk[CHUNK];
static bool stream_running;
static uint32_t last_progress;
static uint32_t retry_delay;
static LidarScan scan;

static void uart_pins(void)
{
    GPIO_InitTypeDef pins = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    pins.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &pins);
}

bool amr_lidar_init(void)
{
    uart_pins();
    USART1->CR1 = 0;
    USART1->BRR = (16000000u + 460800u / 2u) / 460800u;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    NVIC_SetPriority(USART1_IRQn, 6);
    NVIC_ClearPendingIRQ(USART1_IRQn);
    lidar_scan_reset(&scan);
    last_progress = HAL_GetTick();
    retry_delay = STALL_MS;
    return true;
}

static bool tx_byte(uint8_t byte)
{
    uint32_t guard = 200000u;
    while (!(USART1->SR & USART_SR_TXE)) {
        if (!--guard) { ++amr_lidar_stats.faults; return false; }
    }
    USART1->DR = byte;
    return true;
}

static bool lidar_command(uint8_t command)
{
    return tx_byte(0xA5) && tx_byte(command);
}

void amr_lidar_stop(void)
{
    stream_running = false;
    USART1->CR1 &= ~USART_CR1_RXNEIE;
    rx_head = rx_tail = 0u;
    lidar_scan_reset(&scan);
    (void)lidar_command(0x25);
}

bool amr_lidar_start(void)
{
    rx_head = rx_tail = 0u;
    lidar_scan_reset(&scan);
    (void)USART1->SR;
    (void)USART1->DR;
    USART1->CR1 |= USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART1_IRQn);
    last_progress = HAL_GetTick();    stream_running = true;
    return lidar_command(0x20);
}

void USART1_IRQHandler(void)
{
    uint32_t status = USART1->SR;
    uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE;

    if (status & (USART_SR_RXNE | errors)) {
        uint8_t byte = (uint8_t)USART1->DR;
        if (status & USART_SR_RXNE) {
            uint16_t next = (uint16_t)((rx_head + 1u) & (RX_RING - 1u));
            if (next != rx_tail) {
                rx_ring[rx_head] = byte;
                rx_head = next;            } else {
                ++amr_lidar_stats.queue_drops;
            }
        }
        if (status & errors) ++amr_lidar_stats.faults;
    }
}

void amr_lidar_poll(LidarSink sink, void *context)
{
    if (!stream_running) return;

    while (rx_tail != rx_head) {
        uint16_t count = 0;
        while (rx_tail != rx_head && count < CHUNK) {
            chunk[count++] = rx_ring[rx_tail];
            rx_tail = (uint16_t)((rx_tail + 1u) & (RX_RING - 1u));
        }
        lidar_scan_feed(&scan, chunk, count, sink, context);
        amr_lidar_stats.bytes += count;
        amr_lidar_stats.valid = scan.valid;
        amr_lidar_stats.scans = scan.scans;
        amr_lidar_stats.bad = scan.bad;
        last_progress = HAL_GetTick();
        retry_delay = STALL_MS;
    }

    if ((HAL_GetTick() - last_progress) > retry_delay) {
        ++amr_lidar_stats.restarts;
        rx_head = rx_tail = 0u;
        lidar_scan_reset(&scan);
        USART1->CR1 |= USART_CR1_RXNEIE;
        NVIC_EnableIRQ(USART1_IRQn);
        stream_running = true;
        (void)lidar_command(0x20);
        last_progress = HAL_GetTick();
        retry_delay = retry_delay < 4000u ? retry_delay * 2u : 4000u;
    }
}
