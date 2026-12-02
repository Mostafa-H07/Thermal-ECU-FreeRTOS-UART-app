/* =============================================================================
 * Sensors.h - temperature filter, thermal model and snapshot store
 *
 * Pure C: no FreeRTOS, no hardware. Used by the Acquisition task (writer) and
 * by Control, Telemetry and Display (snapshot readers); tested on the PC.
 *
 * Contents
 *   SECTION 1  Temperature filter (TempFilter)
 *   SECTION 2  Thermal model (ThermalModel)
 *   SECTION 3  Snapshot store (SnapshotStore)
 * ============================================================================= */
#ifndef SENSORS_H
#define SENSORS_H

#include "App.h"

/* =============================================================================
 * SECTION 1: TEMPERATURE FILTER (TempFilter)
 * ============================================================================= */

/* One moving-average filter per channel. Opaque: fields live in Sensors.c.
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

/* =============================================================================
 * SECTION 2: THERMAL MODEL (ThermalModel)
 * ============================================================================= */

/* Deterministic first-order lag T += (u - T) * dt / tau for one simulated
 * channel. Opaque; one instance per channel, each with its own tau.
 * State is 0.1 degC x 65536 fixed point so small differences keep moving. */
typedef struct ThermalModel ThermalModel;

/* NULL when the pool is exhausted. TauMs and DtMs must be > 0. */
ThermalModel *ThermalModel_Create(uint32 TauMs, uint32 DtMs, sint16 InitialTenths);

/* Advance one dt toward InputTenths; returns T rounded to 0.1 degC. */
sint16 ThermalModel_Step(ThermalModel *Model, sint16 InputTenths);

/* =============================================================================
 * SECTION 3: SNAPSHOT STORE (SnapshotStore)
 * ============================================================================= */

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
