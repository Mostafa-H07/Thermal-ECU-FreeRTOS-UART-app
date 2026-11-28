#include "Rcc.h"
#include "Rcc_Private.h"
#include "Bit_Math.h"

/* Updated by Rcc_Init; reset values describe the 8 MHz HSI reset clock. */
static uint32 Rcc_SysClockHz = RCC_HSI_FREQUENCY;
static uint32 Rcc_Pclk1Hz = RCC_HSI_FREQUENCY;
static uint32 Rcc_Pclk2Hz = RCC_HSI_FREQUENCY;

/* Poll one RCC_CR flag until it equals Value; FALSE after Loops passes. */
static boolean Rcc_WaitCrFlag(uint8 BitPosition, uint32 Value, uint32 Loops)
{
    while (Loops > 0U) {
        if (READ_BIT(RCC_CR, BitPosition) == Value) {
            return TRUE;
        }
        --Loops;
    }
    return FALSE;
}

static boolean Rcc_WaitSws(uint32 Sws)
{
    uint32 Loops = RCC_SWS_TIMEOUT_LOOPS;
    while (Loops > 0U) {
        if ((RCC_CFGR & RCC_CFGR_SWS_MASK) == Sws) {
            return TRUE;
        }
        --Loops;
    }
    return FALSE;
}

void Rcc_Init(void)
{
    uint32 Cfgr;
    uint32 TargetHz;

    /* Run from HSI with the PLL off: PLLMUL/PLLSRC are writable only while
     * PLLON = 0 (RM0008 7.3.2). */
    SET_BIT(RCC_CR, RCC_CR_HSION_BIT);
    (void)Rcc_WaitCrFlag(RCC_CR_HSIRDY_BIT, 1UL, RCC_HSE_TIMEOUT_LOOPS);
    RCC_CFGR = (RCC_CFGR & ~RCC_CFGR_SW_MASK) | RCC_CFGR_SW_HSI;
    (void)Rcc_WaitSws(RCC_CFGR_SWS_HSI);
    CLEAR_BIT(RCC_CR, RCC_CR_PLLON_BIT);
    (void)Rcc_WaitCrFlag(RCC_CR_PLLRDY_BIT, 0UL, RCC_PLL_TIMEOUT_LOOPS);

    /* AHB /1, APB2 /1 (72 MHz max), APB1 /2 (36 MHz max) and ADC /6
     * (12 MHz, 14 MHz max) per RM0008 7.2 / 11.1. */
    Cfgr = RCC_CFGR & ~(RCC_CFGR_HPRE_MASK | RCC_CFGR_PPRE1_MASK | RCC_CFGR_PPRE2_MASK
            | RCC_CFGR_ADCPRE_MASK | RCC_CFGR_PLLMUL_MASK
            | (1UL << RCC_CFGR_PLLSRC_BIT) | (1UL << RCC_CFGR_PLLXTPRE_BIT));
    Cfgr |= RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_ADCPRE_DIV6;

    /* Crystal oscillator, not an external clock: HSEBYP = 0. */
    CLEAR_BIT(RCC_CR, RCC_CR_HSEBYP_BIT);
    SET_BIT(RCC_CR, RCC_CR_HSEON_BIT);
    if (Rcc_WaitCrFlag(RCC_CR_HSERDY_BIT, 1UL, RCC_HSE_TIMEOUT_LOOPS) == TRUE) {
        /* HSE 8 MHz x 9 = 72 MHz. */
        Cfgr |= (1UL << RCC_CFGR_PLLSRC_BIT) | RCC_CFGR_PLLMUL_X9;
        TargetHz = RCC_HSE_FREQUENCY * 9UL;
    } else {
        /* No crystal: HSI/2 x 16 = 64 MHz, the highest HSI-based PLL output. */
        CLEAR_BIT(RCC_CR, RCC_CR_HSEON_BIT);
        Cfgr |= RCC_CFGR_PLLMUL_X16;
        TargetHz = (RCC_HSI_FREQUENCY / 2UL) * 16UL;
    }
    RCC_CFGR = Cfgr;

    /* Two wait states and prefetch must be active before SYSCLK exceeds
     * 48 MHz (RM0008 3.3.3, PM0075 3.1). */
    FLASH_ACR = (FLASH_ACR & ~FLASH_ACR_LATENCY_MASK) | FLASH_ACR_LATENCY_2WS
            | (1UL << FLASH_ACR_PRFTBE_BIT);
    (void)FLASH_ACR;

    SET_BIT(RCC_CR, RCC_CR_PLLON_BIT);
    if (Rcc_WaitCrFlag(RCC_CR_PLLRDY_BIT, 1UL, RCC_PLL_TIMEOUT_LOOPS) == TRUE) {
        RCC_CFGR = (RCC_CFGR & ~RCC_CFGR_SW_MASK) | RCC_CFGR_SW_PLL;
        if (Rcc_WaitSws(RCC_CFGR_SWS_PLL) == TRUE) {
            Rcc_SysClockHz = TargetHz;
            Rcc_Pclk1Hz = TargetHz / 2UL;
            Rcc_Pclk2Hz = TargetHz;
            return;
        }
    }

    /* PLL failed: stay on HSI 8 MHz with zero wait states. */
    RCC_CFGR = (RCC_CFGR & ~RCC_CFGR_SW_MASK) | RCC_CFGR_SW_HSI;
    (void)Rcc_WaitSws(RCC_CFGR_SWS_HSI);
    CLEAR_BIT(RCC_CR, RCC_CR_PLLON_BIT);
    FLASH_ACR = (FLASH_ACR & ~FLASH_ACR_LATENCY_MASK) | FLASH_ACR_LATENCY_0WS;
    Rcc_SysClockHz = RCC_HSI_FREQUENCY;
    Rcc_Pclk1Hz = RCC_HSI_FREQUENCY / 2UL;
    Rcc_Pclk2Hz = RCC_HSI_FREQUENCY;
}

uint32 Rcc_GetSysClockHz(void)
{
    return Rcc_SysClockHz;
}

uint32 Rcc_GetPclk1Hz(void)
{
    return Rcc_Pclk1Hz;
}

uint32 Rcc_GetPclk2Hz(void)
{
    return Rcc_Pclk2Hz;
}

uint32 Rcc_GetApb1TimerClockHz(void)
{
    /* RM0008 7.2: TIM2..7 run at 2 x PCLK1 when the APB1 prescaler is not 1. */
    return (Rcc_Pclk1Hz == Rcc_SysClockHz) ? Rcc_Pclk1Hz : (2UL * Rcc_Pclk1Hz);
}

void Rcc_Enable(uint8 PeripheralId)
{
    uint8 BusId = PeripheralId / 32U;
    uint8 PeripheralBitPosition = PeripheralId % 32U;

    switch (BusId) {
        case RCC_AHB:
            SET_BIT(RCC_AHBENR, PeripheralBitPosition);
            (void)RCC_AHBENR;
            break;
        case RCC_APB1:
            SET_BIT(RCC_APB1ENR, PeripheralBitPosition);
            (void)RCC_APB1ENR;
            break;
        case RCC_APB2:
            SET_BIT(RCC_APB2ENR, PeripheralBitPosition);
            (void)RCC_APB2ENR;
            break;
        default:
            break;
    }
}

void Rcc_Disable(uint8 PeripheralId)
{
    uint8 BusId = PeripheralId / 32U;
    uint8 PeripheralBitPosition = PeripheralId % 32U;

    switch (BusId) {
        case RCC_AHB:
            CLEAR_BIT(RCC_AHBENR, PeripheralBitPosition);
            break;
        case RCC_APB1:
            CLEAR_BIT(RCC_APB1ENR, PeripheralBitPosition);
            break;
        case RCC_APB2:
            CLEAR_BIT(RCC_APB2ENR, PeripheralBitPosition);
            break;
        default:
            break;
    }
}
