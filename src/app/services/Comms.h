#ifndef COMMS_H
#define COMMS_H

#include "Std_Types.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "LineAsm.h"
#include "TextFmt.h"

/* UART glue between the USART1 driver and the tasks.
 *  RX: the USART1 ISR feeds LineAsm; complete lines go to the command queue.
 *      A complete INJECT_FAULT line also calls UrgentFromIsr right in the ISR.
 *  TX: replies wait for ring space; telemetry is dropped (and counted) if
 *      it would leave less than COMMS_REPLY_RESERVE bytes free.
 * Fault counters have one writer each and are summed when read. */

#define COMMS_REPLY_RESERVE 64U

typedef void (*Comms_UrgentFnType)(BaseType_t *HigherPriorityTaskWoken);

/* Before the scheduler starts. Enables the USART1 RX interrupt. */
void Comms_Init(QueueHandle_t LineQueue, LineAsm *Assembler, Comms_UrgentFnType UrgentFromIsr);

/* Command task: block until the next line. */
void Comms_ReceiveLine(LineAsm_LineType *Line);

/* Command task: wait up to about 500 ms for room, then drop and count. */
void Comms_SendReply(const TextFmt_BufType *Text);

/* Telemetry task: never blocks. */
void Comms_SendTelemetry(const TextFmt_BufType *Text);

/* Boot banner, before the scheduler. */
void Comms_SendRaw(const TextFmt_BufType *Text);

/* RX errors + overlong lines + RX queue full + dropped telemetry/replies. */
uint32 Comms_GetFaultCount(void);
uint32 Comms_GetTelemetryDrops(void);

#endif
