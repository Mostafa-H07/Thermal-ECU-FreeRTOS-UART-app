#ifndef THERMAL_STATS_H
#define THERMAL_STATS_H

#include "Std_Types.h"

/* Release-gap monitor for one periodic task. All times in microseconds,
 * measured with the DWT cycle counter at each wake-up. Jitter is the gap
 * minus the nominal period. Written only by the owning task; readers and
 * STATS_RESET take a copy / clear it inside a critical section. */
typedef struct {
    uint32 NominalUs;
    uint32 LastStamp;    /* DWT cycles at the previous release */
    uint32 Releases;     /* releases recorded since the last reset */
    uint32 GapMinUs;
    uint32 GapMaxUs;
    sint32 JitterMinUs;
    sint32 JitterMaxUs;
    uint32 Misses;       /* xTaskDelayUntil returned pdFALSE */
} ThermalStats_ReleaseType;

/* Clear a monitor and set its nominal period. */
void ThermalStats_ResetRelease(ThermalStats_ReleaseType *Release, uint32 NominalUs);

/* Call right after xTaskDelayUntil with its return value (Delayed). */
void ThermalStats_RecordRelease(ThermalStats_ReleaseType *Release, uint32 NowCycles,
                                sint32 Delayed);

/* Called by traceTASK_SWITCHED_IN() inside the kernel (see FreeRTOSConfig.h). */
void ThermalStats_TaskSwitchedIn(void);

/* CPU load in percent over the window since the previous call (called by the
 * telemetry task every 100 ms). Also updates the peak. */
uint8 ThermalStats_UpdateCpuLoad(void);
uint8 ThermalStats_GetCpuLoadNow(void);
uint8 ThermalStats_GetCpuLoadPeak(void);
void ThermalStats_ResetCpuPeak(void);

#endif
