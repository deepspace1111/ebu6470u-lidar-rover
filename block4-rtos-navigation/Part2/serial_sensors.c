#include "serial_sensors.h"
#include "navigation_tasks.h"
#include "sensor_time.h"
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"

#define HALF_BYTES 1024u
#define HALF_READ_MAX_MS 20u
#define QUEUE_WAIT_MS 50u
#define SCAN_TIMEOUT_MS 5000u
#define RETRY_DELAY_MS 1000u

typedef struct {
    uint32_t sequence, tick;
    uint16_t timestamp_us, half;
} DmaBlock;

volatile LidarStats lidar_stats;
volatile BluetoothStats bluetooth_stats;
static UART_HandleTypeDef lidar_uart, bt_uart;
static DMA_HandleTypeDef lidar_dma, bt_dma;
static osMessageQueueId_t lidar_queue;
static volatile uint8_t raw[2 * HALF_BYTES];
static uint8_t snapshot[HALF_BYTES], tx_frame[TELEMETRY_SIZE];
static volatile uint32_t epoch;
static volatile bool lidar_fault, tx_busy, tx_recover;
static uint16_t tx_sequence;

static void setup_uart(UART_HandleTypeDef *uart, USART_TypeDef *instance, uint32_t baud,
                       uint32_t mode)
{
    uart->Instance = instance;
    uart->Init.BaudRate = baud;
    uart->Init.WordLength = UART_WORDLENGTH_8B;
    uart->Init.StopBits = UART_STOPBITS_1;
    uart->Init.Parity = UART_PARITY_NONE;
    uart->Init.Mode = mode;
    uart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart->Init.OverSampling = UART_OVERSAMPLING_16;
}

bool serial_sensors_init(void)
{
    static const osMessageQueueAttr_t queue_attr = { .name = "Q_Lidar" };
    GPIO_InitTypeDef pins = {0};
    lidar_queue = osMessageQueueNew(4, sizeof(DmaBlock), &queue_attr);
    if (!lidar_queue) return false;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    pins.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Pin = GPIO_PIN_10;
    pins.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &pins);
    pins.Pin = GPIO_PIN_11;
    pins.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &pins);

    setup_uart(&lidar_uart, USART1, 460800u, UART_MODE_TX_RX);
    lidar_dma.Instance = DMA2_Stream2;
    lidar_dma.Init.Channel = DMA_CHANNEL_4;
    lidar_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    lidar_dma.Init.MemInc = DMA_MINC_ENABLE;
    lidar_dma.Init.Mode = DMA_CIRCULAR;
    __HAL_LINKDMA(&lidar_uart, hdmarx, lidar_dma);
    setup_uart(&bt_uart, USART3, 9600u, UART_MODE_TX_RX);
    bt_dma.Instance = DMA1_Stream3;
    bt_dma.Init.Channel = DMA_CHANNEL_4;
    bt_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    bt_dma.Init.MemInc = DMA_MINC_ENABLE;
    bt_dma.Init.Mode = DMA_NORMAL;
    __HAL_LINKDMA(&bt_uart, hdmatx, bt_dma);

    if (HAL_DMA_Init(&lidar_dma) != HAL_OK || HAL_UART_Init(&lidar_uart) != HAL_OK ||
        HAL_DMA_Init(&bt_dma) != HAL_OK || HAL_UART_Init(&bt_uart) != HAL_OK)
        return false;
    NVIC_SetPriority(DMA2_Stream2_IRQn, 6);
    NVIC_SetPriority(USART1_IRQn, 6);
    NVIC_SetPriority(DMA1_Stream3_IRQn, 7);
    NVIC_SetPriority(USART3_IRQn, 7);
    NVIC_EnableIRQ(DMA1_Stream3_IRQn);
    NVIC_EnableIRQ(USART3_IRQn);
    return true;
}

void DMA2_Stream2_IRQHandler(void) { HAL_DMA_IRQHandler(&lidar_dma); }
void DMA1_Stream3_IRQHandler(void) { HAL_DMA_IRQHandler(&bt_dma); }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&lidar_uart); }

void bluetooth_rx_enable(void)
{
    (void)USART3->SR;
    (void)USART3->DR;
    USART3->CR3 |= USART_CR3_EIE;
    USART3->CR1 |= USART_CR1_RXNEIE;
}

void USART3_IRQHandler(void)
{
    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE;
    uint32_t status = USART3->SR;
    uint32_t control = USART3->CR1;
    if ((control & USART_CR1_RXNEIE) && (status & (USART_SR_RXNE | errors))) {
        uint8_t byte = (uint8_t)USART3->DR;
        navigation_rx_isr(byte, (status & errors) != 0);
    }
    if ((control & USART_CR1_TCIE) && (status & USART_SR_TC))
        HAL_UART_IRQHandler(&bt_uart);
}

static void record_block(uint8_t half)
{
    DmaBlock block;
    block.sequence = ++epoch;
    block.tick = osKernelGetTickCount();
    block.timestamp_us = sensor_time_us();
    block.half = half;
    if (osMessageQueuePut(lidar_queue, &block, 0, 0) != osOK) ++lidar_stats.queue_drops;
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &lidar_uart) {
        ++lidar_stats.half;
        record_block(0);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &lidar_uart) {
        ++lidar_stats.full;
        record_block(1);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &bt_uart && !tx_recover) {
        ++bluetooth_stats.frames;
        tx_busy = false;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &lidar_uart) {
        ++lidar_stats.faults;
        lidar_fault = true;
    } else if (uart == &bt_uart) {
        ++bluetooth_stats.faults;
        tx_recover = true;
    }
}

void bluetooth_send(int16_t heading, int valid, const TelemetryPoint *points, uint8_t count,
                    uint8_t tag, const uint16_t *words)
{
    if (tx_recover) {
        NVIC_DisableIRQ(DMA1_Stream3_IRQn);
        NVIC_DisableIRQ(USART3_IRQn);
        if (HAL_UART_AbortTransmit(&bt_uart) == HAL_OK) {
            tx_recover = false;
            tx_busy = false;
        }
        NVIC_ClearPendingIRQ(DMA1_Stream3_IRQn);
        NVIC_ClearPendingIRQ(USART3_IRQn);
        NVIC_EnableIRQ(DMA1_Stream3_IRQn);
        NVIC_EnableIRQ(USART3_IRQn);
        if (tx_recover) {
            ++bluetooth_stats.faults;
            return;
        }
    }
    if (tx_busy) {
        ++bluetooth_stats.busy;
        return;
    }
    telemetry_encode_aux(tx_frame, tx_sequence, heading, valid, points, count, tag, words);
    tx_busy = true;
    if (HAL_UART_Transmit_DMA(&bt_uart, tx_frame, sizeof(tx_frame)) == HAL_OK) {
        ++tx_sequence;
    } else {
        ++bluetooth_stats.faults;
        tx_recover = true;
    }
}

static bool lidar_command(uint8_t command)
{
    uint8_t bytes[] = {0xA5, command};
    if (HAL_UART_Transmit(&lidar_uart, bytes, sizeof bytes, 2) == HAL_OK) return true;
    ++lidar_stats.faults;
    return false;
}

static void lidar_stop(void)
{
    NVIC_DisableIRQ(DMA2_Stream2_IRQn);
    NVIC_DisableIRQ(USART1_IRQn);
    if (HAL_UART_AbortReceive(&lidar_uart) != HAL_OK) ++lidar_stats.faults;
    NVIC_ClearPendingIRQ(DMA2_Stream2_IRQn);
    NVIC_ClearPendingIRQ(USART1_IRQn);
    osMessageQueueReset(lidar_queue);
    lidar_command(0x25);
}

static bool lidar_start(void)
{
    lidar_fault = false;
    if (HAL_UART_Receive_DMA(&lidar_uart, (uint8_t *)raw, sizeof raw) != HAL_OK) {
        ++lidar_stats.faults;
        return false;
    }
    NVIC_EnableIRQ(DMA2_Stream2_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
    return lidar_command(0x20);
}

static bool block_accessible(const DmaBlock *block)
{
    uint32_t left = DMA2_Stream2->NDTR;
    return !lidar_fault && epoch == block->sequence && left != 0u &&
           (block->half == 0 ? left <= HALF_BYTES : left > HALF_BYTES) &&
           !(DMA2->LISR & (DMA_LISR_HTIF2 | DMA_LISR_TCIF2)) &&
           osKernelGetTickCount() - block->tick < HALF_READ_MAX_MS;
}

static bool copy_block(const DmaBlock *block)
{
    uint32_t latency;
    if (!block_accessible(block)) return false;
    for (size_t index = 0; index < HALF_BYTES; ++index)
        snapshot[index] = raw[block->half * HALF_BYTES + index];
    __DMB();
    if (!block_accessible(block)) return false;
    latency = sensor_elapsed_us(block->timestamp_us);
    if (latency > lidar_stats.max_latency_us) lidar_stats.max_latency_us = latency;
    return true;
}

void lidar_receive(LidarSink sink, void (*publish)(void), void (*clear)(void))
{
    LidarScan scan;
    uint32_t retry_delay = 20u;
    for (;;) {
        uint32_t last_progress, previous;
        lidar_stop();
        lidar_scan_reset(&scan);
        clear();
        osDelay(retry_delay);
        retry_delay = RETRY_DELAY_MS;
        previous = epoch;
        if (!lidar_start()) continue;
        last_progress = osKernelGetTickCount();
        while (!lidar_fault && (DMA2_Stream2->CR & DMA_SxCR_EN) &&
               osKernelGetTickCount() - last_progress < SCAN_TIMEOUT_MS) {
            DmaBlock block;
            uint16_t begin, elapsed;
            uint32_t valid, scans, bad;
            if (osMessageQueueGet(lidar_queue, &block, NULL, QUEUE_WAIT_MS) != osOK) continue;
            if (block.sequence != previous + 1u) {
                ++lidar_stats.gaps;
                lidar_scan_gap(&scan);
#ifdef BLOCK5_MAZE
                clear();
#endif
            }
            previous = block.sequence;
            if (!copy_block(&block)) {
                ++lidar_stats.gaps;
                lidar_scan_gap(&scan);
#ifdef BLOCK5_MAZE
                clear();
#endif
                continue;
            }
            valid = scan.valid;
            scans = scan.scans;
            bad = scan.bad;
            begin = sensor_time_us();
            lidar_scan_feed(&scan, snapshot, HALF_BYTES, sink, &block.tick);
#ifdef BLOCK5_MAZE
            if (scan.bad != bad) clear();
#endif
            elapsed = sensor_elapsed_us(begin);
            if (elapsed > lidar_stats.max_parse_us) lidar_stats.max_parse_us = elapsed;
            lidar_stats.bytes += HALF_BYTES;
            lidar_stats.valid += scan.valid - valid;
            lidar_stats.scans += scan.scans - scans;
            lidar_stats.bad += scan.bad - bad;
            last_progress = osKernelGetTickCount();
            publish();
        }
        ++lidar_stats.gaps;
    }
}
