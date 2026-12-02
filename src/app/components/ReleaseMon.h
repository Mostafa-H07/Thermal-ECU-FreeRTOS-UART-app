#ifndef RELEASE_MON_H
#define RELEASE_MON_H

#include "Std_Types.h"

/* Release-gap monitor for one periodic task. Opaque; the owning task is the
 * only writer (ReleaseMon_Mark). Gaps between consecutive marks are measured
 * on a free-running cycle counter (DWT), wrap-safe; jitter = gap - nominal.
 * Other tasks read a copy (ReleaseMon_Get) and only *request* a reset; the
 * owner applies it at its next mark. */
typedef struct ReleaseMon ReleaseMon;

typedef struct {
    uint32 Releases;     /* marks since the last reset */
    uint32 GapMinUs;
    uint32 GapMaxUs;
    sint32 JitterMinUs;
    sint32 JitterMaxUs;
    uint32 Misses;       /* missed releases since the last reset */
    uint32 TotalMisses;  /* missed releases since boot (never reset) */
} ReleaseMon_StatsType;

/* CyclesPerUs converts counter cycles to microseconds (72 at 72 MHz). */
ReleaseMon *ReleaseMon_Create(uint32 NominalUs, uint32 CyclesPerUs);

/* Call at every release with the counter value and whether this release
 * missed its deadline (xTaskDelayUntil returned pdFALSE). */
void ReleaseMon_Mark(ReleaseMon *Mon, uint32 NowCycles, boolean Missed);

/* Copy of the statistics. While a reset is pending, the copy already shows
 * the reset values (TotalMisses is kept). */
void ReleaseMon_Get(const ReleaseMon *Mon, ReleaseMon_StatsType *Stats);

/* Any task may request; only the owner clears, at its next Mark. */
void ReleaseMon_RequestReset(ReleaseMon *Mon);

#endif
