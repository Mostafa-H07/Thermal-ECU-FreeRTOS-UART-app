#ifndef DWT_H
#define DWT_H

#include "Std_Types.h"

/* DWT cycle counter (Cortex-M3 TRM / ARMv7-M ARM C1.8). It counts core
 * clocks and wraps after 2^32 cycles (59.6 s at 72 MHz). Compare times as
 * (uint32)(Now - Start) so a wrap between the two reads is harmless. */

/* Call once after SystemCoreClock holds the final core clock. */
void Dwt_Init(void);

uint32 Dwt_Now(void);
uint32 Dwt_CyclesToUs(uint32 Cycles);
uint32 Dwt_UsToCycles(uint32 Us);

/* Busy-wait; keeps the CPU. Us must stay below the wrap period. */
void Dwt_DelayUs(uint32 Us);

#endif
