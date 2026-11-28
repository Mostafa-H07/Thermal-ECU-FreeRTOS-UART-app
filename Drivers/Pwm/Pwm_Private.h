#ifndef PWM_PRIVATE_H
#define PWM_PRIVATE_H

/* CMSIS TIM2 register struct; Bit_Math.h must not be included alongside. */
#include "stm32f1xx.h"

/* TIM2_CH2 on PA1 without remap (RM0008 9.3.7, TIM2_REMAP = 00). */
#define PWM_PORT              GPIO_A
#define PWM_PIN               1U

#define PWM_COUNTER_HZ        1000000UL /* 1 us per count */
#define PWM_FREQUENCY_HZ      1000UL
#define PWM_PERIOD_COUNTS     (PWM_COUNTER_HZ / PWM_FREQUENCY_HZ) /* 1000 */
#define PWM_PERMILLE_MAX      1000U

#endif
