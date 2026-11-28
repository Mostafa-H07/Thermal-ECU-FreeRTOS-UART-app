#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "stm32f1xx.h"

/* main() sets SystemCoreClock from Rcc_GetSysClockHz() after Rcc_Init selects
 * 72 MHz (HSE 8 MHz x 9; 64 MHz HSI fallback), before the scheduler starts. */
#define configCPU_CLOCK_HZ                       (SystemCoreClock)
#define configTICK_RATE_HZ                       1000U
#define configTICK_TYPE_WIDTH_IN_BITS            TICK_TYPE_WIDTH_32_BITS
#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   1
#define configMAX_PRIORITIES                     5U
#define configMINIMAL_STACK_SIZE                 128U /* Stack words, not bytes. */
#define configMAX_TASK_NAME_LEN                  16U
#define configIDLE_SHOULD_YIELD                  1
#define configUSE_TICKLESS_IDLE                  0

/* heap_1 supplies a private 8 KB RTOS heap within the MCU's 20 KB RAM.
 * Allocations are permanent: heap_1 does not support freeing memory. */
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configSUPPORT_STATIC_ALLOCATION          0
#define configTOTAL_HEAP_SIZE                    (8U * 1024U)

#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configUSE_MALLOC_FAILED_HOOK             1
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configUSE_TIMERS                         0
#define configUSE_CO_ROUTINES                    0
#define configUSE_EVENT_GROUPS                   0
#define configUSE_STREAM_BUFFERS                 0
#define configUSE_MUTEXES                        0
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            0
#define configUSE_QUEUE_SETS                     0
#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_TRACE_FACILITY                 0
#define configGENERATE_RUN_TIME_STATS            0

#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskDelayUntil                  1
#define INCLUDE_vTaskDelete                      0 /* heap_1 cannot free tasks. */
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define INCLUDE_xTaskGetIdleTaskHandle           1
#define INCLUDE_xTaskGetCurrentTaskHandle        1

/* Tick-wrap test: build with -DTHERMAL_TEST_TICK_WRAP=ON so the 32-bit tick
 * counter wraps 30 s after boot and wrap-unsafe time comparisons show up. */
#ifdef THERMAL_TEST_TICK_WRAP
#define configINITIAL_TICK_COUNT                 (0xFFFFFFFFUL - 30000UL)
#endif

/* CPU load: every context switch calls ThermalStats_TaskSwitchedIn(), which
 * accumulates DWT cycles spent in the idle task. Load = 100 % - idle share.
 * The guard keeps the prototype out of assembler sources. */
#if !defined(__ASSEMBLER__) && !defined(__IAR_SYSTEMS_ASM__)
void ThermalStats_TaskSwitchedIn(void);
#endif
#define traceTASK_SWITCHED_IN()                  ThermalStats_TaskSwitchedIn()

/* STM32F103 implements four interrupt priority bits. ISRs calling FreeRTOS
 * FromISR APIs must use a numerical priority of 5 through 15. */
#define configPRIO_BITS                          __NVIC_PRIO_BITS
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY  15U
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5U
#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8U - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8U - configPRIO_BITS))

/* Use the handler names already installed in the STM32 startup vector table. */
#define vPortSVCHandler                          SVC_Handler
#define xPortPendSVHandler                       PendSV_Handler
#define xPortSysTickHandler                      SysTick_Handler
#define configCHECK_HANDLER_INSTALLATION         1

/* Keep assertions active in every build configuration for manual debugging. */
#define configASSERT(condition)                 \
    do {                                        \
        if (!(condition)) {                     \
            __disable_irq();                    \
            for (;;) { }                        \
        }                                       \
    } while (0)

#endif
