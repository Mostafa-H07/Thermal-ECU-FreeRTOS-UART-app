#include "SnapshotStore.h"
#include "Platform.h"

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
