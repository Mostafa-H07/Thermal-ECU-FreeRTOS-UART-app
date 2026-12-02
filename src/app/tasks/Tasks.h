#ifndef TASKS_H
#define TASKS_H

/* Task entry points, their wiring (pointers to opaque contexts, created in
 * App.c) and the few read-only accessors other tasks need. */

#include "Std_Types.h"
#include "FreeRTOS.h"
#include "task.h"

#include "AlarmSeq.h"
#include "CoolingCtrl.h"
#include "LcdWriter.h"
#include "ReleaseMon.h"
#include "SnapshotStore.h"
#include "TempFilter.h"
#include "ThermalConfig.h"
#include "ThermalModel.h"
#include "ThermalTypes.h"

/* Periods */
#define ACQ_PERIOD_MS             10U
#define CTRL_PERIOD_MS            50U
#define TELEM_PERIOD_MS           100U
#define LCD_PERIOD_MS             250U
#define STRESS_PERIOD_MS          10U
#define SNAPSHOT_MAX_AGE_MS       (3U * ACQ_PERIOD_MS) /* older = not fresh */

/* Alarm task notification bits */
#define ALARM_NOTIFY_UART         0x01UL
#define ALARM_NOTIFY_GPIO         0x02UL
#define ALARM_NOTIFY_CLEAR        0x04UL
#define ALARM_NOTIFY_URGENT       (ALARM_NOTIFY_UART | ALARM_NOTIFY_GPIO)

/* ---- Wiring (each pointer is an instance owned by that task) ---- */

typedef struct {
    TempFilter *Filter[THERMAL_CHANNELS];   /* one instance per channel */
    ThermalModel *Model[THERMAL_CHANNELS];  /* [0] unused: channel 0 is the ADC */
    SnapshotStore *Store;
    const ThermalConfig *Config;
    ReleaseMon *Release;
} TaskAcq_ParamType;

typedef struct {
    const SnapshotStore *Store;
    const ThermalConfig *Config;
    CoolingCtrl *Cooling;
    ReleaseMon *Release;
} TaskControl_ParamType;

typedef struct {
    AlarmSeq *Seq;
} TaskAlarm_ParamType;

typedef struct {
    const SnapshotStore *Store;
    const ReleaseMon *AcqRelease;
    const ReleaseMon *CtrlRelease;
} TaskTelemetry_ParamType;

typedef struct {
    ThermalConfig *Config;           /* the Command task is its only writer */
    ReleaseMon *AcqRelease;          /* read + reset requests only */
    ReleaseMon *CtrlRelease;
} TaskCommand_ParamType;

typedef struct {
    const SnapshotStore *Store;
    LcdWriter *Writer;
} TaskDisplay_ParamType;

typedef struct {
    const ThermalConfig *Config;
} TaskStress_ParamType;

/* ---- Entry points ---- */
void TaskAcq_Run(void *Parameter);
void TaskControl_Run(void *Parameter);
void TaskAlarm_Run(void *Parameter);
void TaskTelemetry_Run(void *Parameter);
void TaskCommand_Run(void *Parameter);
void TaskDisplay_Run(void *Parameter);
void TaskStress_Run(void *Parameter);

/* LcdWriter callback implemented by the Display task. */
void TaskDisplay_WriteLcdByte(uint8 Byte, boolean IsData);

/* ---- Acq counters (single writer: Acq) ---- */
uint32 TaskAcq_GetSensorFaults(void);
uint32 TaskAcq_GetAdcErrors(void);

/* ---- Alarm ---- */
typedef struct {
    uint32 Count;
    uint32 LatencyLastUs;
    uint32 LatencyMaxUs;
} TaskAlarm_StatsType;

/* From an ISR (EXTI0 or USART1): timestamp the event and notify Alarm. */
void TaskAlarm_UrgentFromIsr(uint32 Source, BaseType_t *HigherPriorityTaskWoken);
void TaskAlarm_UrgentFromUartIsr(BaseType_t *HigherPriorityTaskWoken);
void TaskAlarm_GetStats(TaskAlarm_StatsType *Stats);
/* Latency statistics reset (the event count is kept, as in the base). */
void TaskAlarm_RequestStatsReset(void);

#endif
