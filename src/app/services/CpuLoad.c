/* Moved from the base thermal_stats.c; the reset now goes through a request
 * counter so every variable has exactly one writer. */
#include "CpuLoad.h"
#include "Dwt.h"
#include "FreeRTOS.h"
#include "task.h"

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
