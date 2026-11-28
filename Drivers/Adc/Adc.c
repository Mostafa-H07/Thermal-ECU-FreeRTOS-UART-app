#include "Adc.h"
#include "Adc_Private.h"
#include "Dwt.h"
#include "Rcc.h"

/* Wait until (Register & Mask) == 0; NOK after TimeoutUs. */
static uint8 Adc_WaitClear(volatile uint32 *Register, uint32 Mask, uint32 TimeoutUs)
{
    uint32 Start = Dwt_Now();
    uint32 Limit = Dwt_UsToCycles(TimeoutUs);

    while ((*Register & Mask) != 0U) {
        if ((uint32)(Dwt_Now() - Start) >= Limit) {
            return NOK;
        }
    }
    return OK;
}

uint8 Adc_Init(void)
{
    Rcc_Enable(RCC_ADC1);

    /* Independent mode, no scan, single conversion of one regular channel. */
    ADC1->CR1 = 0U;
    ADC1->SQR1 = 0U; /* L = 0000: one conversion in the regular sequence */
    ADC1->SMPR1 = ADC_SMPR_ALL_239_5;
    ADC1->SMPR2 = ADC_SMPR2_ALL_239_5;

    /* Select the SWSTART trigger while ADON = 0. Writing ADON again later with
     * no other CR2 change would start a conversion (RM0008 11.12.3). */
    ADC1->CR2 = ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
    ADC1->CR2 |= ADC_CR2_ADON;
    Dwt_DelayUs(ADC_POWER_UP_US);

    /* RM0008 11.4: reset the calibration registers, then calibrate. The ADC
     * has been powered for more than two ADC clock cycles at this point. */
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    if (Adc_WaitClear(&ADC1->CR2, ADC_CR2_RSTCAL, ADC_CAL_TIMEOUT_US) != OK) {
        return NOK;
    }
    ADC1->CR2 |= ADC_CR2_CAL;
    if (Adc_WaitClear(&ADC1->CR2, ADC_CR2_CAL, ADC_CAL_TIMEOUT_US) != OK) {
        return NOK;
    }
    return OK;
}

uint8 Adc_ReadChannel(uint8 Channel, uint16 *Value)
{
    uint32 Start;
    uint32 Limit;

    if (Channel > ADC_MAX_CHANNEL || Value == NULL) {
        return NOK;
    }

    ADC1->SQR3 = Channel; /* SQ1 = channel */
    ADC1->SR = ~ADC_SR_EOC; /* rc_w0: clear a stale EOC */
    ADC1->CR2 |= ADC_CR2_SWSTART;

    Start = Dwt_Now();
    Limit = Dwt_UsToCycles(ADC_EOC_TIMEOUT_US);
    while ((ADC1->SR & ADC_SR_EOC) == 0U) {
        if ((uint32)(Dwt_Now() - Start) >= Limit) {
            return NOK;
        }
    }

    /* Reading DR clears EOC. */
    *Value = (uint16)(ADC1->DR & 0x0FFFU);
    return OK;
}
