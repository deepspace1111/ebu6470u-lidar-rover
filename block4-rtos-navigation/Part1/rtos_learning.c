#include "stm32f4xx.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

enum {
    PRODUCER_PERIOD_MS = 20,
    CONSUMER_TIME_MS = 47,
    SAMPLE_COUNT = 10,
    QUEUE_CAPACITY = 3,
    TIMER_PERIOD_MS = 10,
    REPORT_PERIOD_MS = 50,
    CORE_HZ = 16000000,
    UART_BAUD = 115200
};

typedef struct {
    uint32_t tick;
    uint32_t id;
    uint32_t value;
} Sample;

typedef struct {
    uint32_t tick;
    uint32_t waiting;
    osStatus_t status;
} PutEvent;

typedef struct {
    uint32_t tick;
    uint32_t id;
    uint32_t value;
    uint32_t age;
} GetEvent;

static osMessageQueueId_t samples;
static osSemaphoreId_t timer_signal;
static osMutexId_t resource_lock;
static osThreadId_t timer_worker;
static osThreadId_t producer;
static osThreadId_t consumer;
static uint32_t experiment_start;
static PutEvent put_events[SAMPLE_COUNT];
static GetEvent get_events[SAMPLE_COUNT];
static uint32_t get_count;
static volatile uint32_t timer_irqs;
static volatile uint32_t dropped_wakeups;
static uint32_t timer_wakeups;
static uint32_t max_mutex_wait;
static uint32_t max_timer_gap;

static void motor_inputs_low(void)
{
    const uint32_t pins = 0xF0u;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    GPIOB->BSRR = pins << 16;
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(0xFFu << 8)) | (0xAAu << 8);
    GPIOB->MODER = (GPIOB->MODER & ~(0xFFu << 8)) | (0x55u << 8);
}

void block4_kernel_assert(void)
{
    __disable_irq();
    motor_inputs_low();
    for (;;) { __NOP(); }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    block4_kernel_assert();
}

static void uart_write(const char *text)
{
    while (*text) {
        while (!(USART2->SR & USART_SR_TXE)) { __NOP(); }
        USART2->DR = (uint8_t)*text++;
    }
}

static void board_init(void)
{
    motor_inputs_low();
    SystemCoreClockUpdate();
    configASSERT(SystemCoreClock == CORE_HZ);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN | RCC_APB1ENR_TIM5EN;
    (void)RCC->APB1ENR;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFu << 8)) | (7u << 8);
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 4) | (3u << 10))) |
                   (2u << 4) | (1u << 10);
    USART2->BRR = (CORE_HZ + UART_BAUD / 2u) / UART_BAUD;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;

    TIM5->PSC = CORE_HZ / 1000u - 1u;
    TIM5->ARR = TIMER_PERIOD_MS - 1u;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->SR = 0;
    TIM5->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM5_IRQn, 6);
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    NVIC_EnableIRQ(TIM5_IRQn);
}

void TIM5_IRQHandler(void)
{
    TIM5->SR = 0;
    ++timer_irqs;
    if (osSemaphoreRelease(timer_signal) != osOK) ++dropped_wakeups;
}

static void timer_task(void *argument)
{
    uint32_t previous = osKernelGetTickCount();
    (void)argument;
    TIM5->CR1 = TIM_CR1_CEN;
    for (;;) {
        uint32_t now, gap, wait;
        configASSERT(osSemaphoreAcquire(timer_signal, osWaitForever) == osOK);
        now = osKernelGetTickCount();
        gap = now - previous;
        previous = now;
        configASSERT(osMutexAcquire(resource_lock, osWaitForever) == osOK);
        wait = osKernelGetTickCount() - now;
        if (wait > max_mutex_wait) max_mutex_wait = wait;
        if (gap > max_timer_gap) max_timer_gap = gap;
        ++timer_wakeups;
        configASSERT(osMutexRelease(resource_lock) == osOK);
    }
}

static void producer_task(void *argument)
{
    uint32_t deadline = osKernelGetTickCount();
    uint32_t index;
    (void)argument;
    experiment_start = deadline;
    for (index = 0; index < SAMPLE_COUNT; ++index) {
        Sample sample;
        sample.tick = osKernelGetTickCount() - experiment_start;
        sample.id = index + 1;
        sample.value = sample.id * 100u;
        put_events[index].tick = sample.tick;
        put_events[index].status = osMessageQueuePut(samples, &sample, 0, 0);
        put_events[index].waiting = osMessageQueueGetCount(samples);
        if (index + 1 < SAMPLE_COUNT) {
            deadline += PRODUCER_PERIOD_MS;
            configASSERT(osDelayUntil(deadline) == osOK);
        }
    }
    for (;;) osDelay(osWaitForever - 1u);
}

static void consumer_task(void *argument)
{
    (void)argument;
    for (;;) {
        Sample sample;
        configASSERT(osMessageQueueGet(samples, &sample, NULL, osWaitForever) == osOK);
        configASSERT(get_count < SAMPLE_COUNT);
        get_events[get_count].tick = osKernelGetTickCount() - experiment_start;
        get_events[get_count].id = sample.id;
        get_events[get_count].value = sample.value;
        get_events[get_count].age = get_events[get_count].tick - sample.tick;
        ++get_count;
        osDelay(CONSUMER_TIME_MS);
    }
}

static void print_queue_trace(void)
{
    uint32_t index;
    uint32_t rejected = 0;
    char line[96];
    for (index = 0; index < SAMPLE_COUNT; ++index) {
        if (put_events[index].status != osOK) ++rejected;
        snprintf(line, sizeof line, "PUT t=%lu id=%lu status=%d waiting=%lu\r\n",
                 (unsigned long)put_events[index].tick, (unsigned long)(index + 1),
                 (int)put_events[index].status, (unsigned long)put_events[index].waiting);
        uart_write(line);
    }
    for (index = 0; index < get_count; ++index) {
        snprintf(line, sizeof line, "GET t=%lu id=%lu value=%lu age_ms=%lu\r\n",
                 (unsigned long)get_events[index].tick, (unsigned long)get_events[index].id,
                 (unsigned long)get_events[index].value, (unsigned long)get_events[index].age);
        uart_write(line);
    }
    snprintf(line, sizeof line, "QUEUE produced=%u rejected=%lu received=%lu\r\n",
             (unsigned)SAMPLE_COUNT, (unsigned long)rejected, (unsigned long)get_count);
    uart_write(line);
}

static void report_task(void *argument)
{
    uint32_t deadline = osKernelGetTickCount() + REPORT_PERIOD_MS - 1u;
    uint32_t cycles = 0;
    char line[160];
    (void)argument;
    for (;;) {
        uint32_t wakeups, wait, gap;
        configASSERT(osDelayUntil(deadline) == osOK);
        deadline += REPORT_PERIOD_MS;
        configASSERT(osMutexAcquire(resource_lock, osWaitForever) == osOK);
        /* Hold a shared resource across a 2 ms simulated transaction. */
        osDelay(2);
        wakeups = timer_wakeups;
        wait = max_mutex_wait;
        gap = max_timer_gap;
        configASSERT(osMutexRelease(resource_lock) == osOK);
        ++cycles;
        if (cycles == 9) {
            uint32_t now;
            print_queue_trace();
            /* The single multi-line dump may span a scheduled report slot. */
            now = osKernelGetTickCount();
            if ((int32_t)(now - deadline) >= 0) {
                uint32_t skipped = (now - deadline) / REPORT_PERIOD_MS + 1u;
                deadline += skipped * REPORT_PERIOD_MS;
                cycles += skipped;
            }
        }
        if (cycles % 20 == 0) {
            GPIOA->ODR ^= 1u << 5;
            snprintf(line, sizeof line,
                     "RTOS tick=%lu irq=%lu wake=%lu dropped=%lu max_gap_ms=%lu "
                     "mutex_wait_ms=%lu stack_free_bytes=%lu/%lu/%lu\r\n",
                     (unsigned long)osKernelGetTickCount(), (unsigned long)timer_irqs,
                     (unsigned long)wakeups, (unsigned long)dropped_wakeups,
                     (unsigned long)gap, (unsigned long)wait,
                     (unsigned long)osThreadGetStackSpace(timer_worker),
                     (unsigned long)osThreadGetStackSpace(producer),
                     (unsigned long)osThreadGetStackSpace(consumer));
            uart_write(line);
        }
    }
}

int main(void)
{
    static const osThreadAttr_t timer_attr = {
        .name = "TIM5 worker", .priority = osPriorityHigh, .stack_size = 768
    };
    static const osThreadAttr_t producer_attr = {
        .name = "Producer", .priority = osPriorityAboveNormal, .stack_size = 768
    };
    static const osThreadAttr_t consumer_attr = {
        .name = "Consumer", .priority = osPriorityNormal, .stack_size = 768
    };
    static const osThreadAttr_t report_attr = {
        .name = "Report", .priority = osPriorityBelowNormal, .stack_size = 1536
    };
    static const osMutexAttr_t mutex_attr = {
        .name = "Learning resource", .attr_bits = osMutexPrioInherit
    };
    static const osMessageQueueAttr_t queue_attr = { .name = "Part 1 samples" };
    board_init();
    uart_write("\r\nBLOCK4 PART1 CMSIS-RTOS2 LAB - BATTERY OFF\r\n");
    configASSERT(osKernelInitialize() == osOK);
    samples = osMessageQueueNew(QUEUE_CAPACITY, sizeof(Sample), &queue_attr);
    timer_signal = osSemaphoreNew(1, 0, NULL);
    resource_lock = osMutexNew(&mutex_attr);
    configASSERT(samples && timer_signal && resource_lock);
    timer_worker = osThreadNew(timer_task, NULL, &timer_attr);
    producer = osThreadNew(producer_task, NULL, &producer_attr);
    consumer = osThreadNew(consumer_task, NULL, &consumer_attr);
    configASSERT(timer_worker && producer && consumer);
    configASSERT(osThreadNew(report_task, NULL, &report_attr) != NULL);
    uart_write("START tick_hz=1000 producer_ms=20 consumer_ms=47 queue=3\r\n");
    osKernelStart();
    block4_kernel_assert();
    return 1;
}
