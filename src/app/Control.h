/* =============================================================================
 * Control.h - decision logic: cooling demand/relay and the alarm beep pattern
 *
 * Pure C: no FreeRTOS, no hardware. Used by the Control task and the Alarm task,
 * and tested on the PC (tests/host).
 *
 * Contents
 *   SECTION 1  Cooling controller (CoolingCtrl): demand %, relay hysteresis, fail-safe
 *   SECTION 2  Alarm sequence (AlarmSeq): non-blocking beep state machine
 * ============================================================================= */
#ifndef CONTROL_H
#define CONTROL_H

#include "App.h"

/* =============================================================================
 * SECTION 1: COOLING CONTROLLER (CoolingCtrl)
 * ============================================================================= */

/* FR3 control law with relay hysteresis. Opaque; owned by the Control task.
 *  demand = clamp((Tmax - low) * 100 / (high - low), 0, 100), truncated;
 *  relay requested at Tmax >= low, released below low - 0.5 degC;
 *  fail-safe (100 %, relay on, sensor fault) when no snapshot was published,
 *  it is older than MaxAgeTicks (wrap-safe), or no channel is valid. */
typedef struct CoolingCtrl CoolingCtrl;

typedef struct {
    uint8 Demand;          /* 0..100 % */
    boolean RelayRequest;
    boolean SensorFault;
} CoolingCtrl_OutputType;

#define COOLING_CTRL_HYSTERESIS_TENTHS 5

CoolingCtrl *CoolingCtrl_Create(void);

void CoolingCtrl_Update(CoolingCtrl *Ctrl, const Thermal_SnapshotType *Snapshot,
                        uint32 NowTicks, uint32 MaxAgeTicks, sint16 Low, sint16 High,
                        CoolingCtrl_OutputType *Output);

/* =============================================================================
 * SECTION 2: ALARM SEQUENCE (AlarmSeq)
 * ============================================================================= */

/* Non-blocking buzzer pattern:
 *   IDLE --Start--> BEEP_ON --on--> BEEP_OFF --off--> BEEP_ON ... --> LATCHED
 *   any state --Clear--> IDLE
 * Every call is O(1) and makes at most one transition. Time is a free-running
 * 32-bit millisecond counter (FreeRTOS ticks at 1 kHz), compared wrap-safely.
 * On a transition the phase start advances by the phase duration (not to
 * "now"), so late steps catch up without drift. Opaque; owned by Alarm. */
typedef struct AlarmSeq AlarmSeq;

typedef enum {
    ALARM_SEQ_IDLE = 0,
    ALARM_SEQ_BEEP_ON,
    ALARM_SEQ_BEEP_OFF,
    ALARM_SEQ_LATCHED
} AlarmSeq_StateType;

/* NULL when the pool is exhausted. Beeps >= 1. */
AlarmSeq *AlarmSeq_Create(uint32 OnMs, uint32 OffMs, uint8 Beeps);

/* (Re)start the pattern from BEEP_ON at NowMs, from any state. */
void AlarmSeq_Start(AlarmSeq *Seq, uint32 NowMs);

void AlarmSeq_Clear(AlarmSeq *Seq);

/* One bounded step. Returns the buzzer state to drive (TRUE = on). */
boolean AlarmSeq_Step(AlarmSeq *Seq, uint32 NowMs);

/* TRUE while the pattern is running (BEEP_ON or BEEP_OFF). */
boolean AlarmSeq_IsActive(const AlarmSeq *Seq);

AlarmSeq_StateType AlarmSeq_GetState(const AlarmSeq *Seq);

#endif
