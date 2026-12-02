/* =============================================================================
 * Io.c - hardware and RTOS glue: outputs, UART sending, CPU load, release monitor
 *
 * Target only: uses FreeRTOS, the GPIO/PWM/USART/DWT drivers and the board pins.
 *
 * Contents
 *   SECTION 1  Actuators: relay = control OR alarm, PWM, buzzer, fault LED, probes
 *   SECTION 2  UART send helpers
 *   SECTION 3  CPU load
 *   SECTION 4  Release-gap monitor (ReleaseMon)
 * ============================================================================= */
#include "Io.h"

#include "FreeRTOS.h"
#include "task.h"

#include "board.h"
#include "Dwt.h"
#include "Gpio.h"
#include "Pwm.h"
#include "Usart.h"

/* =============================================================================
 * SECTION 1: ACTUATORS
 * What:  the single owner of Relay 1, the PWM LED, the buzzer, the fault LED
 *        and the probe pins.
 * Why:   Relay 1 = control request OR alarm latched, decided in one place
 *        under a critical section.
 * Owner: Control task writes the control fields, Alarm task the latch;
 *        Telemetry and Display read copies.
 * ============================================================================= */

static Actuators_StatusType Actuators_Status;

/* Caller holds the critical section. */
static void Actuators_ApplyRelayLocked(void)
{
    Gpio_WritePin(PANDA_RELAY1_PORT, PANDA_RELAY1_PIN,
                  (Actuators_Status.RelayRequest == TRUE || Actuators_Status.AlarmLatched == TRUE)
                      ? HIGH : LOW);
}

void Actuators_SetControl(uint8 Demand, boolean RelayRequest, boolean SensorFault)
{
    Pwm_SetDutyPermille((uint16)(Demand * 10U));

    taskENTER_CRITICAL();
    Actuators_Status.Demand = Demand;
    Actuators_Status.RelayRequest = RelayRequest;
    Actuators_Status.SensorFault = SensorFault;
    Actuators_ApplyRelayLocked();
    taskEXIT_CRITICAL();
}

void Actuators_AlarmAssert(void)
{
    /* FR4 order: relay, buzzer, fault LED. */
    taskENTER_CRITICAL();
    Actuators_Status.AlarmLatched = TRUE;
    Actuators_ApplyRelayLocked();
    taskEXIT_CRITICAL();
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, HIGH);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, HIGH);
}

void Actuators_AlarmRelease(void)
{
    taskENTER_CRITICAL();
    Actuators_Status.AlarmLatched = FALSE;
    Actuators_ApplyRelayLocked();
    taskEXIT_CRITICAL();
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, LOW);
}

void Actuators_SetBuzzer(boolean On)
{
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, (On == TRUE) ? HIGH : LOW);
}

void Actuators_ToggleControlProbe(void)
{
    Gpio_TogglePin(PANDA_PROBE_CTRL_PORT, PANDA_PROBE_CTRL_PIN);
}

void Actuators_SetAlarmProbe(boolean On)
{
    Gpio_WritePin(PANDA_PROBE_ALARM_PORT, PANDA_PROBE_ALARM_PIN, (On == TRUE) ? HIGH : LOW);
}

void Actuators_GetStatus(Actuators_StatusType *Status)
{
    taskENTER_CRITICAL();
    *Status = Actuators_Status;
    taskEXIT_CRITICAL();
}

void Actuators_FailSafe(void)
{
    Gpio_WritePin(PANDA_RELAY1_PORT, PANDA_RELAY1_PIN, HIGH);
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, HIGH);
}

/* =============================================================================
 * SECTION 2: UART SEND HELPERS
 * What:  puts complete lines into the USART1 TX ring.
 * Why:   replies must never be lost; telemetry may be dropped (and counted) to
 *        keep room for them.
 * Owner: Command task (replies), Telemetry task (telemetry), main (banner).
 * ============================================================================= */

#define COMMS_REPLY_RETRY_MS  10U
#define COMMS_REPLY_RETRIES   50U

/* One writer each. */
static volatile uint32 Comms_TelemetryDrops; /* Telemetry task */
static volatile uint32 Comms_ReplyDrops;   /* Command task */

void Comms_SendReply(const TextFmt_BufType *Text)
{
    uint8 Tries = 0U;

    while (Usart1_WriteBuffered((const uint8 *)Text->Buf, Text->Len, 0U) != OK) {
        if (++Tries > COMMS_REPLY_RETRIES) {
            ++Comms_ReplyDrops;
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(COMMS_REPLY_RETRY_MS));
    }
}

void Comms_SendTelemetry(const TextFmt_BufType *Text)
{
    if (Usart1_WriteBuffered((const uint8 *)Text->Buf, Text->Len, COMMS_REPLY_RESERVE) != OK) {
        ++Comms_TelemetryDrops;
    }
}

void Comms_SendRaw(const TextFmt_BufType *Text)
{
    (void)Usart1_WriteBuffered((const uint8 *)Text->Buf, Text->Len, 0U);
}

/* Dropped telemetry lines + dropped replies (the RX-side faults are counted
 * in Tasks.c and added there). */
uint32 Comms_GetTxFaultCount(void)
{
    return Comms_TelemetryDrops + Comms_ReplyDrops;
}

uint32 Comms_GetTelemetryDrops(void)
{
    return Comms_TelemetryDrops;
}

/* =============================================================================
 * SECTION 3: CPU LOAD
 * What:  CPU load = 100 % - share of DWT cycles spent in the idle task, over
 *        each 100 ms window.
 * Why:   QA3 measurement; the kernel calls CpuLoad_TaskSwitchedIn on every
 *        context switch.
 * Owner: trace hook writes the idle cycles; Telemetry owns the window and the
 *        peak.
 * ============================================================================= */

/* Written only from the kernel context-switch hook (scheduler locked). */
static volatile uint32 CpuLoad_IdleCycles;
static uint32 CpuLoad_SwitchStamp;
static boolean CpuLoad_IdleRunning;
static TaskHandle_t CpuLoad_IdleHandle;

/* Written only by the Telemetry task. */
static uint32 CpuLoad_WindowStart;
static uint32 CpuLoad_WindowIdle;
static boolean CpuLoad_WindowStarted;
static volatile uint8 CpuLoad_Now;
static volatile uint8 CpuLoad_Peak;
static volatile uint32 CpuLoad_ResetsApplied;

/* Written only by the Command task. */
static volatile uint32 CpuLoad_ResetRequests;

void CpuLoad_TaskSwitchedIn(void)
{
    uint32 Now = Dwt_Now();

    /* Charge the time since the last switch to idle if idle was running. */
    if (CpuLoad_IdleRunning == TRUE) {
        CpuLoad_IdleCycles += (uint32)(Now - CpuLoad_SwitchStamp);
    }
    CpuLoad_SwitchStamp = Now;

    if (CpuLoad_IdleHandle == NULL) {
        CpuLoad_IdleHandle = xTaskGetIdleTaskHandle();
    }
    CpuLoad_IdleRunning = (xTaskGetCurrentTaskHandle() == CpuLoad_IdleHandle) ? TRUE : FALSE;
}

uint8 CpuLoad_Update(void)
{
    uint32 Now;
    uint32 Idle;
    uint32 Total;
    uint32 IdleDelta;
    uint32 Load;
    uint32 Requests;

    /* The caller is running, so idle is not: the accumulator is complete. */
    taskENTER_CRITICAL();
    Now = Dwt_Now();
    Idle = CpuLoad_IdleCycles;
    taskEXIT_CRITICAL();

    Total = (uint32)(Now - CpuLoad_WindowStart);
    IdleDelta = (uint32)(Idle - CpuLoad_WindowIdle);
    CpuLoad_WindowStart = Now;
    CpuLoad_WindowIdle = Idle;

    /* The first window would include the boot sequence: open it only. */
    if (CpuLoad_WindowStarted == FALSE) {
        CpuLoad_WindowStarted = TRUE;
        return 0U;
    }

    if (Total == 0U || IdleDelta > Total) {
        Load = 0U;
    } else {
        Load = 100U - (uint32)(((uint64)IdleDelta * 100U) / Total);
    }

    CpuLoad_Now = (uint8)Load;
    Requests = CpuLoad_ResetRequests;
    if (Requests != CpuLoad_ResetsApplied) {
        CpuLoad_Peak = (uint8)Load;
        CpuLoad_ResetsApplied = Requests;
    } else if (Load > CpuLoad_Peak) {
        CpuLoad_Peak = (uint8)Load;
    }
    return (uint8)Load;
}

uint8 CpuLoad_GetNow(void)
{
    return CpuLoad_Now;
}

uint8 CpuLoad_GetPeak(void)
{
    return (CpuLoad_ResetRequests != CpuLoad_ResetsApplied) ? CpuLoad_Now : CpuLoad_Peak;
}

void CpuLoad_RequestPeakReset(void)
{
    CpuLoad_ResetRequests = CpuLoad_ResetRequests + 1U;
}

/* =============================================================================
 * SECTION 4: RELEASE-GAP MONITOR (ReleaseMon)
 * What:  gap, jitter and missed deadlines between consecutive releases of a
 *        periodic task, on the DWT cycle counter.
 * Why:   proves QA2 and the before/after comparison of the refactor.
 * Owner: the owning task marks; others read copies and only request a reset.
 * ============================================================================= */

#ifndef RELEASE_MON_POOL_SIZE
#define RELEASE_MON_POOL_SIZE 2U /* ACQ and CTRL */
#endif

struct ReleaseMon {
    ReleaseMon_StatsType Stats;    /* written by the owner only */
    uint32 NominalUs;
    uint32 CyclesPerUs;
    uint32 LastStamp;
    volatile uint32 ResetRequests; /* written by requesters only */
    uint32 ResetsApplied;          /* written by the owner only */
    boolean InUse;
};

static ReleaseMon ReleaseMon_Pool[RELEASE_MON_POOL_SIZE];

static void ReleaseMon_ClearStats(ReleaseMon_StatsType *Stats)
{
    Stats->Releases = 0U;
    Stats->GapMinUs = 0xFFFFFFFFUL;
    Stats->GapMaxUs = 0U;
    Stats->JitterMinUs = 0x7FFFFFFFL;
    Stats->JitterMaxUs = -0x7FFFFFFFL;
    Stats->Misses = 0U;
    /* TotalMisses is cumulative and kept. */
}

ReleaseMon *ReleaseMon_Create(uint32 NominalUs, uint32 CyclesPerUs)
{
    ReleaseMon *Result = NULL;
    uint32 Index;

    PLATFORM_ASSERT(CyclesPerUs > 0U);
    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < RELEASE_MON_POOL_SIZE; ++Index) {
        if (ReleaseMon_Pool[Index].InUse == FALSE) {
            ReleaseMon_Pool[Index].InUse = TRUE;
            Result = &ReleaseMon_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        ReleaseMon_ClearStats(&Result->Stats);
        Result->Stats.TotalMisses = 0U;
        Result->NominalUs = NominalUs;
        Result->CyclesPerUs = CyclesPerUs;
        Result->LastStamp = 0U;
        Result->ResetRequests = 0U;
        Result->ResetsApplied = 0U;
    }
    return Result;
}

void ReleaseMon_Mark(ReleaseMon *Mon, uint32 NowCycles, boolean Missed)
{
    ReleaseMon_StatsType Next;
    uint32 Requests;

    PLATFORM_ASSERT(Mon != NULL);

    /* Work on a copy, then publish it in one short critical section. */
    Next = Mon->Stats;
    Requests = Mon->ResetRequests;
    if (Requests != Mon->ResetsApplied) {
        ReleaseMon_ClearStats(&Next);
    }

    if (Missed == TRUE) {
        ++Next.Misses;
        ++Next.TotalMisses;
    }
    if (Next.Releases > 0U) {
        uint32 GapUs = Time_Elapsed(NowCycles, Mon->LastStamp) / Mon->CyclesPerUs;
        sint32 JitterUs = (sint32)GapUs - (sint32)Mon->NominalUs;

        if (GapUs < Next.GapMinUs) {
            Next.GapMinUs = GapUs;
        }
        if (GapUs > Next.GapMaxUs) {
            Next.GapMaxUs = GapUs;
        }
        if (JitterUs < Next.JitterMinUs) {
            Next.JitterMinUs = JitterUs;
        }
        if (JitterUs > Next.JitterMaxUs) {
            Next.JitterMaxUs = JitterUs;
        }
    }
    Mon->LastStamp = NowCycles;
    ++Next.Releases;

    PLATFORM_CRITICAL_ENTER();
    Mon->Stats = Next;
    Mon->ResetsApplied = Requests;
    PLATFORM_CRITICAL_EXIT();
}

void ReleaseMon_Get(const ReleaseMon *Mon, ReleaseMon_StatsType *Stats)
{
    boolean ResetPending;

    PLATFORM_ASSERT(Mon != NULL && Stats != NULL);
    PLATFORM_CRITICAL_ENTER();
    *Stats = Mon->Stats;
    ResetPending = (Mon->ResetRequests != Mon->ResetsApplied) ? TRUE : FALSE;
    PLATFORM_CRITICAL_EXIT();

    if (ResetPending == TRUE) {
        ReleaseMon_ClearStats(Stats);
    }
}

void ReleaseMon_RequestReset(ReleaseMon *Mon)
{
    PLATFORM_ASSERT(Mon != NULL);
    PLATFORM_CRITICAL_ENTER();
    Mon->ResetRequests = Mon->ResetRequests + 1U;
    PLATFORM_CRITICAL_EXIT();
}
