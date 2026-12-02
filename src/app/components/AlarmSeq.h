#ifndef ALARM_SEQ_H
#define ALARM_SEQ_H

#include "Std_Types.h"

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
