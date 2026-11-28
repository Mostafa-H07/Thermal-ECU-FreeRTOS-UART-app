#ifndef THERMAL_APP_H
#define THERMAL_APP_H

#include "Std_Types.h"

/* Thermal ECU, BASE version (Task 3, before refactoring).
 *
 * Call after the clock, DWT, board I/O, USART1, PWM and ADC are initialised
 * and before vTaskStartScheduler(). Creates the command queue and the seven
 * application tasks, routes PB0 to EXTI0, enables the USART1 RX interrupt and
 * sets both NVIC priorities. Halts on an allocation failure. */
void ThermalApp_Init(void);

/* Queue the '#' boot banner that describes the telemetry fields. It is sent
 * once the scheduler unmasks the USART1 interrupt. AdcStatus is the result
 * of Adc_Init (OK/NOK). */
void ThermalApp_SendBanner(uint8 AdcStatus);

/* Fail-safe outputs for the fatal hooks: relay ON, buzzer OFF, fault LED ON. */
void ThermalApp_FailSafeOutputs(void);

#endif
