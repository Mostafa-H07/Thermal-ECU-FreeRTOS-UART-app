#ifndef RCC_H
#define RCC_H

#include "Std_Types.h"

#define RCC_AHB  0UL
#define RCC_APB1 1UL
#define RCC_APB2 2UL

#define RCC_TIM2   (RCC_APB1 * 32UL + 0UL)
#define RCC_AFIO   (RCC_APB2 * 32UL + 0UL)
#define RCC_GPIOA  (RCC_APB2 * 32UL + 2UL)
#define RCC_GPIOB  (RCC_APB2 * 32UL + 3UL)
#define RCC_GPIOC  (RCC_APB2 * 32UL + 4UL)
#define RCC_GPIOD  (RCC_APB2 * 32UL + 5UL)
#define RCC_ADC1   (RCC_APB2 * 32UL + 9UL)
#define RCC_USART1 (RCC_APB2 * 32UL + 14UL)

#define RCC_HSI_FREQUENCY 8000000UL

/* SYSCLK = HCLK = 72 MHz from the 8 MHz HSE crystal x 9 (HSI/2 x 16 =
 * 64 MHz if the crystal does not start). APB1 /2, APB2 /1, ADC /6.
 * Flash wait states are set before the PLL switch. Call SystemCoreClockUpdate
 * (or set SystemCoreClock from Rcc_GetSysClockHz) afterwards. */
void Rcc_Init(void);

/* Clock frequencies selected by Rcc_Init. */
uint32 Rcc_GetSysClockHz(void);
uint32 Rcc_GetPclk1Hz(void);
uint32 Rcc_GetPclk2Hz(void);
uint32 Rcc_GetApb1TimerClockHz(void);

void Rcc_Enable(uint8 PeripheralId);
void Rcc_Disable(uint8 PeripheralId);

#endif
