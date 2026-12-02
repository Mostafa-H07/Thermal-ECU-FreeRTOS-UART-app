#ifndef CPU_LOAD_H
#define CPU_LOAD_H

#include "Std_Types.h"

/* CPU load = 100 % - share of DWT cycles spent in the idle task.
 * traceTASK_SWITCHED_IN() (FreeRTOSConfig.h) calls CpuLoad_TaskSwitchedIn on
 * every context switch. The Telemetry task owns the window and the peak. */

void CpuLoad_TaskSwitchedIn(void);

/* Telemetry task only: load over the window since the previous call. */
uint8 CpuLoad_Update(void);

uint8 CpuLoad_GetNow(void);
/* While a reset request is pending this already returns the current load. */
uint8 CpuLoad_GetPeak(void);

/* Command task: request a peak reset; Telemetry applies it at its next update. */
void CpuLoad_RequestPeakReset(void);

#endif
