#include "Pwm.h"
#include "Pwm_Private.h"
#include "Gpio.h"
#include "Rcc.h"

void Pwm_Init(void)
{
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_TIM2);

    TIM2->CR1 = 0U; /* counter off, edge-aligned, up-counting */
    TIM2->PSC = (uint16)((Rcc_GetApb1TimerClockHz() / PWM_COUNTER_HZ) - 1UL);
    TIM2->ARR = (uint16)(PWM_PERIOD_COUNTS - 1UL);
    TIM2->CCR2 = 0U;

    /* OC2M = 110 (PWM mode 1: active while CNT < CCR2), OC2PE = 1 so CCR2
     * changes take effect at the update event (RM0008 15.4.7). */
    TIM2->CCMR1 = (TIM2->CCMR1 & ~(TIM_CCMR1_OC2M | TIM_CCMR1_CC2S))
            | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM2->CCER = (TIM2->CCER & ~TIM_CCER_CC2P) | TIM_CCER_CC2E; /* active high */

    /* ARPE, then UG copies PSC/ARR/CCR2 into the shadow registers. */
    TIM2->CR1 |= TIM_CR1_ARPE;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;

    /* Switch the pin to the timer only after the output is defined. */
    Gpio_Init(PWM_PORT, PWM_PIN, GPIO_AF, GPIO_PUSH_PULL);
    TIM2->CR1 |= TIM_CR1_CEN;
}

void Pwm_SetDutyPermille(uint16 Permille)
{
    if (Permille > PWM_PERMILLE_MAX) {
        Permille = PWM_PERMILLE_MAX;
    }
    /* One count per permille: CCR2 = 1000 > ARR gives 100 % duty. */
    TIM2->CCR2 = Permille;
}
