#ifndef TEMP_FILTER_H
#define TEMP_FILTER_H

#include "Std_Types.h"

/* One moving-average filter per channel. Opaque: fields live in TempFilter.c.
 * 8-sample mean (integer division, truncated toward zero as in the base);
 * the last output is held through up to 2 consecutive invalid samples and
 * becomes invalid on the 3rd, which also restarts the window. */
typedef struct TempFilter TempFilter;

/* Claims an instance from the static pool; NULL when the pool is exhausted.
 * Call at init (before the scheduler) - the pool is never returned. */
TempFilter *TempFilter_Create(void);

void TempFilter_Reset(TempFilter *Filter);

/* Feed one sample; writes the (possibly held) output to *Output and returns
 * TRUE while the output is valid. */
boolean TempFilter_Update(TempFilter *Filter, sint16 Sample, boolean SampleValid, sint16 *Output);

boolean TempFilter_IsValid(const TempFilter *Filter);

#endif
