#include "Dwt.h"
#include "Dwt_Private.h"

static uint32 Dwt_CyclesPerUs = 8U;

void Dwt_Init(void)
{
    /* DEMCR.TRCENA powers the DWT unit; then CYCCNTENA starts the counter. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    Dwt_CyclesPerUs = SystemCoreClock / 1000000UL;
    if (Dwt_CyclesPerUs == 0U) {
        Dwt_CyclesPerUs = 1U;
    }
}

uint32 Dwt_Now(void)
{
    return DWT->CYCCNT;
}

uint32 Dwt_CyclesToUs(uint32 Cycles)
{
    return Cycles / Dwt_CyclesPerUs;
}

uint32 Dwt_UsToCycles(uint32 Us)
{
    return Us * Dwt_CyclesPerUs;
}

void Dwt_DelayUs(uint32 Us)
{
    uint32 Start = DWT->CYCCNT;
    uint32 Cycles = Us * Dwt_CyclesPerUs;

    /* Wrap-safe elapsed time: unsigned subtraction, never Now >= Start + x. */
    while ((uint32)(DWT->CYCCNT - Start) < Cycles) {
    }
}
