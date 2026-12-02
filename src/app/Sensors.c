/* =============================================================================
 * Sensors.c - temperature filter, thermal model and snapshot store
 *
 * Pure C: no FreeRTOS, no hardware. Each type is opaque: its struct is defined
 * only here and instances come from a static pool (no heap).
 *
 * Contents
 *   SECTION 1  Temperature filter (TempFilter): 8-sample mean, hold 2 invalid samples
 *   SECTION 2  Thermal model (ThermalModel): first-order lag for simulated channels
 *   SECTION 3  Snapshot store (SnapshotStore): latest coherent snapshot + max channel
 * ============================================================================= */
#include "Sensors.h"

/* =============================================================================
 * SECTION 1: TEMPERATURE FILTER (TempFilter)
 * What:  8-sample moving average (truncating); holds the last output through
 *        up to 2 invalid samples and goes invalid on the 3rd, which also
 *        restarts the window.
 * Why:   one instance per channel, so no channel can disturb another.
 * Owner: Acquisition task only (4 instances).
 * ============================================================================= */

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

/* =============================================================================
 * SECTION 2: THERMAL MODEL (ThermalModel)
 * What:  deterministic first-order lag T += (u - T) * dt / tau in 0.1 degC x
 *        65536 fixed point.
 * Why:   channels 1..3 are simulated; each instance has its own tau (2 s, 4 s,
 *        8 s).
 * Owner: Acquisition task only (3 instances).
 * ============================================================================= */

#ifndef THERMAL_MODEL_POOL_SIZE
#define THERMAL_MODEL_POOL_SIZE 3U /* simulated channels 1..3 */
#endif

#define THERMAL_MODEL_ONE 65536L

struct ThermalModel {
    sint32 State;  /* 0.1 degC * 65536 */
    uint32 TauMs;
    uint32 DtMs;
    boolean InUse;
};

static ThermalModel ThermalModel_Pool[THERMAL_MODEL_POOL_SIZE];

ThermalModel *ThermalModel_Create(uint32 TauMs, uint32 DtMs, sint16 InitialTenths)
{
    ThermalModel *Result = NULL;
    uint32 Index;

    PLATFORM_ASSERT(TauMs > 0U && DtMs > 0U);
    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < THERMAL_MODEL_POOL_SIZE; ++Index) {
        if (ThermalModel_Pool[Index].InUse == FALSE) {
            ThermalModel_Pool[Index].InUse = TRUE;
            Result = &ThermalModel_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->State = (sint32)InitialTenths * THERMAL_MODEL_ONE;
        Result->TauMs = TauMs;
        Result->DtMs = DtMs;
    }
    return Result;
}

sint16 ThermalModel_Step(ThermalModel *Model, sint16 InputTenths)
{
    sint32 Input;
    sint64 Delta;
    sint32 State;

    PLATFORM_ASSERT(Model != NULL);
    Input = (sint32)InputTenths * THERMAL_MODEL_ONE;
    Delta = ((sint64)Input - Model->State) * (sint64)Model->DtMs;
    Model->State += (sint32)(Delta / (sint64)Model->TauMs);

    /* Round to the nearest tenth. */
    State = Model->State;
    return (sint16)((State >= 0) ? ((State + THERMAL_MODEL_ONE / 2) / THERMAL_MODEL_ONE)
                                 : ((State - THERMAL_MODEL_ONE / 2) / THERMAL_MODEL_ONE));
}

/* =============================================================================
 * SECTION 3: SNAPSHOT STORE (SnapshotStore)
 * What:  keeps the latest snapshot (4 temperatures, validity, timestamp,
 *        hottest valid channel).
 * Why:   readers always get a whole, coherent copy (FR2).
 * Owner: Acquisition task writes; Control, Telemetry and Display read copies.
 * ============================================================================= */

#ifndef SNAPSHOT_STORE_POOL_SIZE
#define SNAPSHOT_STORE_POOL_SIZE 1U
#endif

struct SnapshotStore {
    Thermal_SnapshotType Latest;
    uint32 Sequence;
    boolean InUse;
};

static SnapshotStore SnapshotStore_Pool[SNAPSHOT_STORE_POOL_SIZE];

SnapshotStore *SnapshotStore_Create(void)
{
    SnapshotStore *Result = NULL;
    uint32 Index;
    uint8 Channel;

    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < SNAPSHOT_STORE_POOL_SIZE; ++Index) {
        if (SnapshotStore_Pool[Index].InUse == FALSE) {
            SnapshotStore_Pool[Index].InUse = TRUE;
            Result = &SnapshotStore_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->Sequence = 0U;
        Result->Latest.Sequence = 0U; /* "nothing published yet" */
        Result->Latest.Timestamp = 0U;
        for (Channel = 0U; Channel < THERMAL_CHANNELS; ++Channel) {
            Result->Latest.Temp[Channel] = 0;
        }
        Result->Latest.ValidMask = 0U;
        Result->Latest.MaxChannel = THERMAL_NO_CHANNEL;
        Result->Latest.MaxTemp = 0;
    }
    return Result;
}

void SnapshotStore_Build(Thermal_SnapshotType *Out, uint32 Timestamp,
                         const sint16 Temp[THERMAL_CHANNELS], uint8 ValidMask)
{
    uint8 Channel;

    PLATFORM_ASSERT(Out != NULL && Temp != NULL);
    Out->Sequence = 0U;
    Out->Timestamp = Timestamp;
    Out->ValidMask = 0U;
    Out->MaxChannel = THERMAL_NO_CHANNEL;
    Out->MaxTemp = 0;

    for (Channel = 0U; Channel < THERMAL_CHANNELS; ++Channel) {
        Out->Temp[Channel] = Temp[Channel];
        if ((ValidMask & (1U << Channel)) != 0U) {
            Out->ValidMask = (uint8)(Out->ValidMask | (1U << Channel));
            if (Out->MaxChannel == THERMAL_NO_CHANNEL || Temp[Channel] > Out->MaxTemp) {
                Out->MaxChannel = Channel;
                Out->MaxTemp = Temp[Channel];
            }
        }
    }
}

void SnapshotStore_Publish(SnapshotStore *Store, const Thermal_SnapshotType *Snapshot)
{
    PLATFORM_ASSERT(Store != NULL && Snapshot != NULL);
    PLATFORM_CRITICAL_ENTER();
    ++Store->Sequence;
    Store->Latest = *Snapshot;
    Store->Latest.Sequence = Store->Sequence;
    PLATFORM_CRITICAL_EXIT();
}

void SnapshotStore_Read(const SnapshotStore *Store, Thermal_SnapshotType *Copy)
{
    PLATFORM_ASSERT(Store != NULL && Copy != NULL);
    PLATFORM_CRITICAL_ENTER();
    *Copy = Store->Latest;
    PLATFORM_CRITICAL_EXIT();
}
