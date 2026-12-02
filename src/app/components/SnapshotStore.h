#ifndef SNAPSHOT_STORE_H
#define SNAPSHOT_STORE_H

#include "Std_Types.h"
#include "ThermalTypes.h"

/* FR2: the latest coherent snapshot. Opaque. Single writer: the Acq task
 * (SnapshotStore_Publish). Readers get a whole copy (SnapshotStore_Read).
 * Both copy inside a critical section, so no reader sees a half update. */
typedef struct SnapshotStore SnapshotStore;

SnapshotStore *SnapshotStore_Create(void);

/* Pure helper: fill Out from four channel values. The maximum is taken over
 * valid channels only (lowest channel wins a tie); Sequence is left 0 and is
 * assigned by Publish. */
void SnapshotStore_Build(Thermal_SnapshotType *Out, uint32 Timestamp,
                         const sint16 Temp[THERMAL_CHANNELS], uint8 ValidMask);

/* Assigns the next sequence number (1, 2, ...) and stores a copy. */
void SnapshotStore_Publish(SnapshotStore *Store, const Thermal_SnapshotType *Snapshot);

void SnapshotStore_Read(const SnapshotStore *Store, Thermal_SnapshotType *Copy);

#endif
