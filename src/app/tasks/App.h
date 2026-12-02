#ifndef APP_H
#define APP_H

#include "Std_Types.h"
#include "FreeRTOS.h"
#include "task.h"

/* Thermal ECU application (Task 3, refactored).
 *
 * Call after the clock, DWT, board I/O, LCD pins, USART1, PWM and ADC are
 * initialised and before vTaskStartScheduler(). Creates every component
 * instance from its static pool, the command queue and the seven tasks;
 * routes PB0 to EXTI0, enables the USART1 RX interrupt and sets both NVIC
 * priorities. Halts with fail-safe outputs if anything cannot be created. */
void App_Init(void);

/* Queue the '#' boot banner (sent once the scheduler unmasks USART1). */
void App_SendBanner(uint8 AdcStatus);

/* Fatal hooks: relay ON, buzzer OFF, fault LED ON. */
void App_FailSafe(void);

/* Read-only accessors for the handles kept in App.c. */
TaskHandle_t App_GetAlarmTask(void);

/* Stack free (%) per task plus Idle, for STATS. Returns the entry count. */
#define APP_STACK_REPORT_MAX 8U
uint8 App_GetStackReport(const char *Names[], uint8 FreePercent[], uint8 Max);

#endif
