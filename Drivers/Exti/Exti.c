#include "Exti.h"
#include "Exti_Private.h"
#include "Gpio.h"
#include "Rcc.h"

uint8 Exti_Init(uint8 PortName, uint8 Line, uint8 Edge)
{
    uint32 LineMask;
    uint32 Shift;

    if (PortName < GPIO_A || PortName > GPIO_D || Line > EXTI_MAX_GPIO_LINE
            || Edge == 0U || Edge > EXTI_BOTH) {
        return NOK;
    }
    LineMask = 1UL << Line;

    /* AFIO_EXTICRx: four bits per line, 0 = port A, 1 = port B, ...
     * (RM0008 9.4.3). AFIO must be clocked for the write to stick. */
    Rcc_Enable(RCC_AFIO);
    Shift = (Line % 4U) * 4U;
    AFIO->EXTICR[Line / 4U] = (AFIO->EXTICR[Line / 4U] & ~(0xFUL << Shift))
            | ((uint32)(PortName - GPIO_A) << Shift);

    EXTI->IMR &= ~LineMask; /* masked while the edges change */
    if ((Edge & EXTI_RISING) != 0U) {
        EXTI->RTSR |= LineMask;
    } else {
        EXTI->RTSR &= ~LineMask;
    }
    if ((Edge & EXTI_FALLING) != 0U) {
        EXTI->FTSR |= LineMask;
    } else {
        EXTI->FTSR &= ~LineMask;
    }
    EXTI->PR = LineMask;
    EXTI->IMR |= LineMask;
    return OK;
}

void Exti_ClearPending(uint8 Line)
{
    if (Line <= EXTI_MAX_GPIO_LINE) {
        EXTI->PR = 1UL << Line;
    }
}

uint8 Exti_IsPending(uint8 Line)
{
    if (Line > EXTI_MAX_GPIO_LINE) {
        return FALSE;
    }
    return (uint8)((EXTI->PR >> Line) & 1UL);
}

void Exti_Mask(uint8 Line)
{
    if (Line <= EXTI_MAX_GPIO_LINE) {
        EXTI->IMR &= ~(1UL << Line);
    }
}

void Exti_Unmask(uint8 Line)
{
    if (Line <= EXTI_MAX_GPIO_LINE) {
        EXTI->IMR |= 1UL << Line;
    }
}
