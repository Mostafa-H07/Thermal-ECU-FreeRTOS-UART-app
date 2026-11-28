#ifndef ADC_H
#define ADC_H

#include "Std_Types.h"

/* ADC1, single conversion started by software (EXTSEL = SWSTART, EXTTRIG = 1),
 * right-aligned 12-bit result, 239.5-cycle sample time on every channel.
 * Requires Rcc_Init (ADCCLK = PCLK2 / 6) and Dwt_Init. Configure the analog
 * pin with Gpio_Init(..., GPIO_ANALOG, ...) separately.
 * Returns OK, or NOK if calibration does not finish. */
uint8 Adc_Init(void);

/* Convert one regular channel by polling EOC with a bounded wait.
 * Returns NOK on a bad channel or an EOC timeout; *Value is then unchanged. */
uint8 Adc_ReadChannel(uint8 Channel, uint16 *Value);

#endif
