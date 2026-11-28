#ifndef RCC_PRIVATE_H
#define RCC_PRIVATE_H

#include "Std_Types.h"

#define RCC_BASE_ADDR 0x40021000UL
#define RCC_CR       (*(volatile uint32 *)(RCC_BASE_ADDR + 0x00UL))
#define RCC_CFGR     (*(volatile uint32 *)(RCC_BASE_ADDR + 0x04UL))
#define RCC_AHBENR   (*(volatile uint32 *)(RCC_BASE_ADDR + 0x14UL))
#define RCC_APB2ENR  (*(volatile uint32 *)(RCC_BASE_ADDR + 0x18UL))
#define RCC_APB1ENR  (*(volatile uint32 *)(RCC_BASE_ADDR + 0x1CUL))

/* RM0008 3.3.3: flash access control register. */
#define FLASH_ACR    (*(volatile uint32 *)(0x40022000UL))
#define FLASH_ACR_LATENCY_MASK 0x7UL
#define FLASH_ACR_LATENCY_0WS  0x0UL /* SYSCLK <= 24 MHz */
#define FLASH_ACR_LATENCY_2WS  0x2UL /* 48 MHz < SYSCLK <= 72 MHz */
#define FLASH_ACR_PRFTBE_BIT   4U

/* RM0008 7.3.1 RCC_CR bit positions. */
#define RCC_CR_HSION_BIT   0U
#define RCC_CR_HSIRDY_BIT  1U
#define RCC_CR_HSEON_BIT   16U
#define RCC_CR_HSERDY_BIT  17U
#define RCC_CR_HSEBYP_BIT  18U
#define RCC_CR_PLLON_BIT   24U
#define RCC_CR_PLLRDY_BIT  25U

/* RM0008 7.3.2 RCC_CFGR fields. */
#define RCC_CFGR_SW_MASK       0x3UL
#define RCC_CFGR_SW_HSI        0x0UL
#define RCC_CFGR_SW_PLL        0x2UL
#define RCC_CFGR_SWS_MASK      (0x3UL << 2U)
#define RCC_CFGR_SWS_HSI       (0x0UL << 2U)
#define RCC_CFGR_SWS_PLL       (0x2UL << 2U)
#define RCC_CFGR_HPRE_MASK     (0xFUL << 4U)
#define RCC_CFGR_PPRE1_MASK    (0x7UL << 8U)
#define RCC_CFGR_PPRE1_DIV2    (0x4UL << 8U)
#define RCC_CFGR_PPRE2_MASK    (0x7UL << 11U)
#define RCC_CFGR_ADCPRE_MASK   (0x3UL << 14U)
#define RCC_CFGR_ADCPRE_DIV6   (0x2UL << 14U)
#define RCC_CFGR_PLLSRC_BIT    16U /* 0: HSI/2, 1: HSE (PREDIV1) */
#define RCC_CFGR_PLLXTPRE_BIT  17U /* 0: HSE not divided */
#define RCC_CFGR_PLLMUL_MASK   (0xFUL << 18U)
#define RCC_CFGR_PLLMUL_X9     (0x7UL << 18U)
#define RCC_CFGR_PLLMUL_X16    (0xEUL << 18U)

/* Bounded ready-flag polls. At the 8 MHz HSI reset clock one loop pass is a
 * few cycles, so 200000 passes is well over the 2 ms crystal start-up time. */
#define RCC_HSE_TIMEOUT_LOOPS  200000UL
#define RCC_PLL_TIMEOUT_LOOPS  50000UL
#define RCC_SWS_TIMEOUT_LOOPS  50000UL

#define RCC_HSE_FREQUENCY      8000000UL /* Blue Pill crystal */

#endif
