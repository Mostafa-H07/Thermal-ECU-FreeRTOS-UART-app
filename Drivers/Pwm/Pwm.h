#ifndef PWM_H
#define PWM_H

#include "Std_Types.h"

/* TIM2 channel 2 (PA1) in PWM mode 1: 1 MHz counter, 1 kHz period, CCR2 and
 * ARR preload enabled. Starts at 0 % duty. Requires Rcc_Init. */
void Pwm_Init(void);

/* Duty in permille, 0..1000 (larger values are clamped). The new value is
 * loaded at the next update event, so a period is never cut short. */
void Pwm_SetDutyPermille(uint16 Permille);

#endif
