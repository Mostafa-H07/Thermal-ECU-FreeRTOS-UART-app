/* =============================================================================
 * Io.h - hardware and RTOS glue: outputs, UART sending, CPU load, release monitor
 *
 * Target only (FreeRTOS + drivers). Used by Tasks.c.
 *
 * Contents
 *   SECTION 1  Actuators: relay = control OR alarm, PWM, buzzer, fault LED, probes
 *   SECTION 2  UART send helpers
 *   SECTION 3  CPU load
 *   SECTION 4  Release-gap monitor (ReleaseMon)
 * ============================================================================= */
#ifndef IO_H
#define IO_H

#include "App.h"
#include "Protocol.h"

/* =============================================================================
 * SECTION 1: ACTUATORS
 * ============================================================================= */

/* Single owner of every actuator output: Relay 1, PWM LED, buzzer, fault LED
 * and the probe pins. Relay 1 = control request OR alarm latched, decided in
 * one place under a critical section. Task context only.
 *   control fields: written by the Control task (Actuators_SetControl)
 *   alarm latch:    written by the Alarm task (AlarmAssert / AlarmRelease) */

typedef struct {
    uint8 Demand;
    boolean RelayRequest;
    boolean SensorFault;
    boolean AlarmLatched;
} Actuators_StatusType;

/* Control task: PWM duty = Demand * 10 permille, relay request, fault flag. */
void Actuators_SetControl(uint8 Demand, boolean RelayRequest, boolean SensorFault);

/* Alarm task: latch the alarm, relay ON, buzzer ON, fault LED ON. */
void Actuators_AlarmAssert(void);
/* Alarm task: release the latch, buzzer OFF, fault LED OFF, relay re-arbitrated. */
void Actuators_AlarmRelease(void);
void Actuators_SetBuzzer(boolean On);

void Actuators_ToggleControlProbe(void);   /* PB6 */
void Actuators_SetAlarmProbe(boolean On);  /* PB7 */

/* Coherent copy for Telemetry and Display. */
void Actuators_GetStatus(Actuators_StatusType *Status);

/* Fatal hooks (interrupts already disabled): relay ON, buzzer OFF, LED ON. */
void Actuators_FailSafe(void);

/* =============================================================================
 * SECTION 2: UART SEND HELPERS
 * ============================================================================= */

/* TX side of the UART link. Replies wait for ring space; telemetry is dropped
 * (and counted) if it would leave less than COMMS_REPLY_RESERVE bytes free.
 * The RX side (ISR -> LineAsm -> command queue) lives in Tasks.c. */

#define COMMS_REPLY_RESERVE 64U

/* Command task: wait up to about 500 ms for room, then drop and count. */
void Comms_SendReply(const TextFmt_BufType *Text);

/* Telemetry task: never blocks. */
void Comms_SendTelemetry(const TextFmt_BufType *Text);

/* Boot banner, before the scheduler. */
void Comms_SendRaw(const TextFmt_BufType *Text);

/* Dropped telemetry lines + dropped replies. */
uint32 Comms_GetTxFaultCount(void);
uint32 Comms_GetTelemetryDrops(void);

/* =============================================================================
 * SECTION 3: CPU LOAD
 * ============================================================================= */

/* CPU load = 100 % - share of DWT cycles spent in the idle task.
 * traceTASK_SWITCHED_IN() (FreeRTOSConfig.h) calls CpuLoad_TaskSwitchedIn on
 * every context switch. The Telemetry task owns the window and the peak. */

void CpuLoad_TaskSwitchedIn(void);

/* Telemetry task only: load over the window since the previous call. */
uint8 CpuLoad_Update(void);

uint8 CpuLoad_GetNow(void);
/* While a reset request is pending this already returns the current load. */
uint8 CpuLoad_GetPeak(void);

/* Command task: request a peak reset; Telemetry applies it at its next update. */
void CpuLoad_RequestPeakReset(void);

/* =============================================================================
 * SECTION 4: RELEASE-GAP MONITOR (ReleaseMon)
 * ============================================================================= */

/* Release-gap monitor for one periodic task. Opaque; the owning task is the
 * only writer (ReleaseMon_Mark). Gaps between consecutive marks are measured
 * on a free-running cycle counter (DWT), wrap-safe; jitter = gap - nominal.
 * Other tasks read a copy (ReleaseMon_Get) and only *request* a reset; the
 * owner applies it at its next mark. */
typedef struct ReleaseMon ReleaseMon;

/* CyclesPerUs converts counter cycles to microseconds (72 at 72 MHz). */
ReleaseMon *ReleaseMon_Create(uint32 NominalUs, uint32 CyclesPerUs);

/* Call at every release with the counter value and whether this release
 * missed its deadline (xTaskDelayUntil returned pdFALSE). */
void ReleaseMon_Mark(ReleaseMon *Mon, uint32 NowCycles, boolean Missed);

/* Copy of the statistics. While a reset is pending, the copy already shows
 * the reset values (TotalMisses is kept). */
void ReleaseMon_Get(const ReleaseMon *Mon, ReleaseMon_StatsType *Stats);

/* Any task may request; only the owner clears, at its next Mark. */
void ReleaseMon_RequestReset(ReleaseMon *Mon);

#endif
