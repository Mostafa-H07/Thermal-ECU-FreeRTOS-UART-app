#ifndef EXTI_H
#define EXTI_H

#include "Std_Types.h"

/* Edge selection */
#define EXTI_RISING  0x01U
#define EXTI_FALLING 0x02U
#define EXTI_BOTH    (EXTI_RISING | EXTI_FALLING)

/* Route GPIO line Line (0..15) of PortName (GPIO_A..GPIO_D) to EXTI through
 * AFIO_EXTICRx, select the edge(s), clear a stale pending bit and unmask it.
 * Configure the pin as an input with Gpio_Init first. The NVIC (priority,
 * enable) and the IRQ handler belong to the application. */
uint8 Exti_Init(uint8 PortName, uint8 Line, uint8 Edge);

/* PR is rc_w1: writing 1 clears the pending bit. */
void Exti_ClearPending(uint8 Line);
uint8 Exti_IsPending(uint8 Line);

/* IMR: masked lines keep latching PR but do not request an interrupt. */
void Exti_Mask(uint8 Line);
void Exti_Unmask(uint8 Line);

#endif
