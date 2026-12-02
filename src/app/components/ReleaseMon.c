#include "ReleaseMon.h"
#include "Platform.h"
#include "TimeUtil.h"

#ifndef RELEASE_MON_POOL_SIZE
#define RELEASE_MON_POOL_SIZE 2U /* ACQ and CTRL */
#endif

struct ReleaseMon {
    ReleaseMon_StatsType Stats;    /* written by the owner only */
    uint32 NominalUs;
    uint32 CyclesPerUs;
    uint32 LastStamp;
    volatile uint32 ResetRequests; /* written by requesters only */
    uint32 ResetsApplied;          /* written by the owner only */
    boolean InUse;
};

static ReleaseMon ReleaseMon_Pool[RELEASE_MON_POOL_SIZE];

static void ReleaseMon_ClearStats(ReleaseMon_StatsType *Stats)
{
    Stats->Releases = 0U;
    Stats->GapMinUs = 0xFFFFFFFFUL;
    Stats->GapMaxUs = 0U;
    Stats->JitterMinUs = 0x7FFFFFFFL;
    Stats->JitterMaxUs = -0x7FFFFFFFL;
    Stats->Misses = 0U;
    /* TotalMisses is cumulative and kept. */
}

ReleaseMon *ReleaseMon_Create(uint32 NominalUs, uint32 CyclesPerUs)
{
    ReleaseMon *Result = NULL;
    uint32 Index;

    PLATFORM_ASSERT(CyclesPerUs > 0U);
    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < RELEASE_MON_POOL_SIZE; ++Index) {
        if (ReleaseMon_Pool[Index].InUse == FALSE) {
            ReleaseMon_Pool[Index].InUse = TRUE;
            Result = &ReleaseMon_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        ReleaseMon_ClearStats(&Result->Stats);
        Result->Stats.TotalMisses = 0U;
        Result->NominalUs = NominalUs;
        Result->CyclesPerUs = CyclesPerUs;
        Result->LastStamp = 0U;
        Result->ResetRequests = 0U;
        Result->ResetsApplied = 0U;
    }
    return Result;
}

void ReleaseMon_Mark(ReleaseMon *Mon, uint32 NowCycles, boolean Missed)
{
    ReleaseMon_StatsType Next;
    uint32 Requests;

    PLATFORM_ASSERT(Mon != NULL);

    /* Work on a copy, then publish it in one short critical section. */
    Next = Mon->Stats;
    Requests = Mon->ResetRequests;
    if (Requests != Mon->ResetsApplied) {
        ReleaseMon_ClearStats(&Next);
    }

    if (Missed == TRUE) {
        ++Next.Misses;
        ++Next.TotalMisses;
    }
    if (Next.Releases > 0U) {
        uint32 GapUs = Time_Elapsed(NowCycles, Mon->LastStamp) / Mon->CyclesPerUs;
        sint32 JitterUs = (sint32)GapUs - (sint32)Mon->NominalUs;

        if (GapUs < Next.GapMinUs) {
            Next.GapMinUs = GapUs;
        }
        if (GapUs > Next.GapMaxUs) {
            Next.GapMaxUs = GapUs;
        }
        if (JitterUs < Next.JitterMinUs) {
            Next.JitterMinUs = JitterUs;
        }
        if (JitterUs > Next.JitterMaxUs) {
            Next.JitterMaxUs = JitterUs;
        }
    }
    Mon->LastStamp = NowCycles;
    ++Next.Releases;

    PLATFORM_CRITICAL_ENTER();
    Mon->Stats = Next;
    Mon->ResetsApplied = Requests;
    PLATFORM_CRITICAL_EXIT();
}

void ReleaseMon_Get(const ReleaseMon *Mon, ReleaseMon_StatsType *Stats)
{
    boolean ResetPending;

    PLATFORM_ASSERT(Mon != NULL && Stats != NULL);
    PLATFORM_CRITICAL_ENTER();
    *Stats = Mon->Stats;
    ResetPending = (Mon->ResetRequests != Mon->ResetsApplied) ? TRUE : FALSE;
    PLATFORM_CRITICAL_EXIT();

    if (ResetPending == TRUE) {
        ReleaseMon_ClearStats(Stats);
    }
}

void ReleaseMon_RequestReset(ReleaseMon *Mon)
{
    PLATFORM_ASSERT(Mon != NULL);
    PLATFORM_CRITICAL_ENTER();
    Mon->ResetRequests = Mon->ResetRequests + 1U;
    PLATFORM_CRITICAL_EXIT();
}
