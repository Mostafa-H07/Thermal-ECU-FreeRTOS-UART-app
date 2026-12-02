#include "TempFilter.h"
#include "Platform.h"

#ifndef TEMP_FILTER_POOL_SIZE
#define TEMP_FILTER_POOL_SIZE 4U /* one per thermal channel */
#endif

#define TEMP_FILTER_WINDOW        8U
#define TEMP_FILTER_HOLD_SAMPLES  2U

struct TempFilter {
    sint16 Window[TEMP_FILTER_WINDOW];
    sint32 Sum;
    uint8 Count;
    uint8 Next;
    uint8 InvalidStreak;
    boolean OutputValid;
    sint16 Output;
    boolean InUse;
};

/* Static pool: no heap (heap_1 cannot free, and components stay host-testable). */
static TempFilter TempFilter_Pool[TEMP_FILTER_POOL_SIZE];

TempFilter *TempFilter_Create(void)
{
    TempFilter *Result = NULL;
    uint32 Index;

    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < TEMP_FILTER_POOL_SIZE; ++Index) {
        if (TempFilter_Pool[Index].InUse == FALSE) {
            TempFilter_Pool[Index].InUse = TRUE;
            Result = &TempFilter_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        TempFilter_Reset(Result);
    }
    return Result;
}

void TempFilter_Reset(TempFilter *Filter)
{
    uint8 Index;

    PLATFORM_ASSERT(Filter != NULL);
    for (Index = 0U; Index < TEMP_FILTER_WINDOW; ++Index) {
        Filter->Window[Index] = 0;
    }
    Filter->Sum = 0;
    Filter->Count = 0U;
    Filter->Next = 0U;
    Filter->InvalidStreak = 0U;
    Filter->OutputValid = FALSE;
    Filter->Output = 0;
}

boolean TempFilter_Update(TempFilter *Filter, sint16 Sample, boolean SampleValid, sint16 *Output)
{
    PLATFORM_ASSERT(Filter != NULL && Output != NULL);

    if (SampleValid == TRUE) {
        Filter->InvalidStreak = 0U;
        if (Filter->Count == TEMP_FILTER_WINDOW) {
            Filter->Sum -= Filter->Window[Filter->Next];
        } else {
            ++Filter->Count;
        }
        Filter->Window[Filter->Next] = Sample;
        Filter->Sum += Sample;
        Filter->Next = (uint8)((Filter->Next + 1U) % TEMP_FILTER_WINDOW);
        Filter->Output = (sint16)(Filter->Sum / (sint32)Filter->Count);
        Filter->OutputValid = TRUE;
    } else {
        if (Filter->InvalidStreak < 0xFFU) {
            ++Filter->InvalidStreak;
        }
        if (Filter->InvalidStreak > TEMP_FILTER_HOLD_SAMPLES) {
            /* Invalid, and restart the average from fresh samples. */
            Filter->OutputValid = FALSE;
            Filter->Count = 0U;
            Filter->Next = 0U;
            Filter->Sum = 0;
        }
    }

    *Output = Filter->Output;
    return Filter->OutputValid;
}

boolean TempFilter_IsValid(const TempFilter *Filter)
{
    PLATFORM_ASSERT(Filter != NULL);
    return Filter->OutputValid;
}
