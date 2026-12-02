#include "AlarmSeq.h"
#include "Platform.h"
#include "TimeUtil.h"

#ifndef ALARM_SEQ_POOL_SIZE
#define ALARM_SEQ_POOL_SIZE 1U
#endif

struct AlarmSeq {
    AlarmSeq_StateType State;
    uint32 PhaseStart;
    uint32 OnMs;
    uint32 OffMs;
    uint8 Beeps;
    uint8 BeepsDone;
    boolean InUse;
};

static AlarmSeq AlarmSeq_Pool[ALARM_SEQ_POOL_SIZE];

AlarmSeq *AlarmSeq_Create(uint32 OnMs, uint32 OffMs, uint8 Beeps)
{
    AlarmSeq *Result = NULL;
    uint32 Index;

    PLATFORM_ASSERT(Beeps > 0U);
    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < ALARM_SEQ_POOL_SIZE; ++Index) {
        if (AlarmSeq_Pool[Index].InUse == FALSE) {
            AlarmSeq_Pool[Index].InUse = TRUE;
            Result = &AlarmSeq_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->State = ALARM_SEQ_IDLE;
        Result->PhaseStart = 0U;
        Result->OnMs = OnMs;
        Result->OffMs = OffMs;
        Result->Beeps = Beeps;
        Result->BeepsDone = 0U;
    }
    return Result;
}

void AlarmSeq_Start(AlarmSeq *Seq, uint32 NowMs)
{
    PLATFORM_ASSERT(Seq != NULL);
    Seq->State = ALARM_SEQ_BEEP_ON;
    Seq->PhaseStart = NowMs;
    Seq->BeepsDone = 0U;
}

void AlarmSeq_Clear(AlarmSeq *Seq)
{
    PLATFORM_ASSERT(Seq != NULL);
    Seq->State = ALARM_SEQ_IDLE;
    Seq->BeepsDone = 0U;
}

boolean AlarmSeq_Step(AlarmSeq *Seq, uint32 NowMs)
{
    PLATFORM_ASSERT(Seq != NULL);

    /* At most one transition: a single very late call cannot skip phases. */
    switch (Seq->State) {
        case ALARM_SEQ_BEEP_ON:
            if (Time_HasElapsed(NowMs, Seq->PhaseStart, Seq->OnMs) == TRUE) {
                Seq->PhaseStart += Seq->OnMs;
                Seq->State = ALARM_SEQ_BEEP_OFF;
            }
            break;
        case ALARM_SEQ_BEEP_OFF:
            if (Time_HasElapsed(NowMs, Seq->PhaseStart, Seq->OffMs) == TRUE) {
                Seq->PhaseStart += Seq->OffMs;
                ++Seq->BeepsDone;
                Seq->State = (Seq->BeepsDone >= Seq->Beeps) ? ALARM_SEQ_LATCHED
                                                            : ALARM_SEQ_BEEP_ON;
            }
            break;
        case ALARM_SEQ_IDLE:
        case ALARM_SEQ_LATCHED:
        default:
            break;
    }
    return (Seq->State == ALARM_SEQ_BEEP_ON) ? TRUE : FALSE;
}

boolean AlarmSeq_IsActive(const AlarmSeq *Seq)
{
    PLATFORM_ASSERT(Seq != NULL);
    return (Seq->State == ALARM_SEQ_BEEP_ON || Seq->State == ALARM_SEQ_BEEP_OFF) ? TRUE : FALSE;
}

AlarmSeq_StateType AlarmSeq_GetState(const AlarmSeq *Seq)
{
    PLATFORM_ASSERT(Seq != NULL);
    return Seq->State;
}
