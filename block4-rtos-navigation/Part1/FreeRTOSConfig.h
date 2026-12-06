#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>
#include "stm32f4xx.h"

#define configCPU_CLOCK_HZ                      SystemCoreClock
#define configTICK_RATE_HZ                      ((TickType_t)1000)
#define configMINIMAL_STACK_SIZE                128
#ifndef BLOCK4_RTOS_HEAP_BYTES
#define BLOCK4_RTOS_HEAP_BYTES                   8192
#endif
#define configTOTAL_HEAP_SIZE                    BLOCK4_RTOS_HEAP_BYTES
#define configMAX_PRIORITIES                    56
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#ifdef BLOCK5_MAZE
/* Block 5 uses TIM5 and task delays. It does not create FreeRTOS software timers. */
#define configSUPPORT_STATIC_ALLOCATION         0
#define configUSE_TIMERS                        0
#define configUSE_OS2_EVENTFLAGS_FROM_ISR        0
#define INCLUDE_xTimerPendFunctionCall          0
#else
#define configSUPPORT_STATIC_ALLOCATION         1
#define configUSE_TIMERS                        1
#define INCLUDE_xTimerPendFunctionCall          1
#endif
#define configTIMER_TASK_PRIORITY               40
#define configTIMER_TASK_STACK_DEPTH            128
#define configTIMER_QUEUE_LENGTH                5
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_TRACE_FACILITY                1
#define configUSE_16_BIT_TICKS                  0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0

/* Four implemented priority bits. ARMCC's inline assembly needs a literal. */
#define configKERNEL_INTERRUPT_PRIORITY         0xF0
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    0x50

#define INCLUDE_xEventGroupSetBitsFromISR       1
#define INCLUDE_xSemaphoreGetMutexHolder        1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_vTaskSuspend                    1

#define xPortPendSVHandler                      PendSV_Handler
#define vPortSVCHandler                         SVC_Handler

void block4_kernel_assert(void);
#define configASSERT(condition) do { if (!(condition)) block4_kernel_assert(); } while (0)

#endif
