/* =============================================================================
 * Control.c - decision logic: cooling demand/relay and the alarm beep pattern
 *
 * Pure C: no FreeRTOS, no hardware. Used by the Control task and the Alarm task,
 * and tested on the PC (tests/host).
 *
 * Contents
 *   SECTION 1  Cooling controller (CoolingCtrl): demand %, relay hysteresis, fail-safe
 *   SECTION 2  Alarm sequence (AlarmSeq): non-blocking beep state machine
 * ============================================================================= */
#include "Control.h"

/* =============================================================================
 * SECTION 1: COOLING CONTROLLER (CoolingCtrl)
 * What:  demand = (Tmax - low) * 100 / (high - low), clamped; relay ON at >=
 *        low, OFF below low - 0.5 degC; 100 % and relay ON when the snapshot
 *        is missing, stale or has no valid channel.
 * Why:   FR3, and a fail-safe that cools when the sensors cannot be trusted.
 * Owner: Control task only.
 * ============================================================================= */

#ifndef COOLING_CTRL_POOL_SIZE
#define COOLING_CTRL_POOL_SIZE 1U
#endif

struct CoolingCtrl {
    boolean RelayRequest; /* hysteresis memory */
    boolean InUse;
};

static CoolingCtrl CoolingCtrl_Pool[COOLING_CTRL_POOL_SIZE];

CoolingCtrl *CoolingCtrl_Create(void)
{
    CoolingCtrl *Result = NULL;
    uint32 Index;

    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < COOLING_CTRL_POOL_SIZE; ++Index) {
        if (CoolingCtrl_Pool[Index].InUse == FALSE) {
            CoolingCtrl_Pool[Index].InUse = TRUE;
            Result = &CoolingCtrl_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->RelayRequest = FALSE;
    }
    return Result;
}

void CoolingCtrl_Update(CoolingCtrl *Ctrl, const Thermal_SnapshotType *Snapshot,
                        uint32 NowTicks, uint32 MaxAgeTicks, sint16 Low, sint16 High,
                        CoolingCtrl_OutputType *Output)
{
    PLATFORM_ASSERT(Ctrl != NULL && Snapshot != NULL && Output != NULL);

    /* Wrap-safe age: unsigned tick difference. */
    if (Snapshot->Sequence == 0U
            || Time_Elapsed(NowTicks, Snapshot->Timestamp) > MaxAgeTicks
            || Snapshot->MaxChannel == THERMAL_NO_CHANNEL) {
        /* Fail-safe: no valid or fresh data -> full cooling. */
        Output->Demand = 100U;
        Ctrl->RelayRequest = TRUE;
        Output->SensorFault = TRUE;
    } else {
        sint32 Tmax = Snapshot->MaxTemp;

        Output->SensorFault = FALSE;
        if (Tmax <= Low) {
            Output->Demand = 0U;
        } else if (Tmax >= High) {
            Output->Demand = 100U;
        } else {
            Output->Demand = (uint8)(((Tmax - Low) * 100) / ((sint32)High - Low));
        }

        /* Hysteresis: ON at >= low, OFF below low - 0.5 degC, else keep. */
        if (Tmax >= Low) {
            Ctrl->RelayRequest = TRUE;
        } else if (Tmax < (sint32)Low - COOLING_CTRL_HYSTERESIS_TENTHS) {
            Ctrl->RelayRequest = FALSE;
        }
    }
    Output->RelayRequest = Ctrl->RelayRequest;
}

/* =============================================================================
 * SECTION 2: ALARM SEQUENCE (AlarmSeq)
 * What:  plays 3 x (300 ms ON, 200 ms OFF) on the buzzer, then stays latched.
 * Why:   replaces a 1.5 s busy-wait that blocked every other task.
 * Owner: Alarm task only. Each step does at most one state change, then
 *        returns.
 * ============================================================================= */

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
