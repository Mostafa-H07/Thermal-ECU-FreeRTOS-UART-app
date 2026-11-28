#ifndef ADC_PRIVATE_H
#define ADC_PRIVATE_H

/* CMSIS ADC1 register struct; Bit_Math.h must not be included alongside. */
#include "stm32f1xx.h"

#define ADC_MAX_CHANNEL        17U
/* SMPx = 111: 239.5 cycles. With 12.5 conversion cycles at 12 MHz ADCCLK one
 * conversion takes 252 / 12 MHz = 21 us (RM0008 11.6). */
#define ADC_SMP_239_5_CYCLES   0x7UL
#define ADC_SMPR_ALL_239_5 \
    (0x7UL | (0x7UL << 3U) | (0x7UL << 6U) | (0x7UL << 9U) | (0x7UL << 12U) \
     | (0x7UL << 15U) | (0x7UL << 18U) | (0x7UL << 21U))
#define ADC_SMPR2_ALL_239_5    (ADC_SMPR_ALL_239_5 | (0x7UL << 24U) | (0x7UL << 27U))

/* tSTAB is 1 us max (DS5319 table 46); wait a little longer. */
#define ADC_POWER_UP_US        2U
#define ADC_CAL_TIMEOUT_US     1000U
/* Conversion is about 21 us; allow margin for an interrupted poll. */
#define ADC_EOC_TIMEOUT_US     100U

#endif
