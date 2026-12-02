#ifndef TIME_UTIL_H
#define TIME_UTIL_H

#include "Std_Types.h"

/* Wrap-safe time arithmetic for free-running 32-bit counters (FreeRTOS ticks,
 * DWT cycles). Unsigned subtraction gives the true elapsed time across a
 * wrap as long as the interval is shorter than 2^32 counts.
 * Never write "Now >= Start + Duration": it fails when Start + Duration
 * wraps past zero but Now has not yet. */
static inline uint32 Time_Elapsed(uint32 Now, uint32 Start)
{
    return (uint32)(Now - Start);
}

static inline boolean Time_HasElapsed(uint32 Now, uint32 Start, uint32 Duration)
{
    return (Time_Elapsed(Now, Start) >= Duration) ? TRUE : FALSE;
}

#endif
