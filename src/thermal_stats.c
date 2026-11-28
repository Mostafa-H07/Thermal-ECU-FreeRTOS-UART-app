/* Timing instrumentation shared by the BASE and the refactored version:
 * CPU load from idle-task DWT cycles and per-task release-gap monitors. */
#include "thermal_stats.h"
#include "Dwt.h"
#include "FreeRTOS.h"
#include "task.h"

/* Written only from the kernel's context-switch hook (scheduler locked). */
static volatile uint32 g_idleCycles;
static uint32 g_switchStamp;
static boolean g_idleRunning;
static TaskHandle_t g_idleHandle;

/* Written only by the telemetry task; 8-bit reads are atomic. */
static uint32 g_cpuWindowStart;
static uint32 g_cpuWindowIdle;
static boolean g_cpuWindowStarted;
static volatile uint8 g_cpuLoadNow;
static volatile uint8 g_cpuLoadPeak;

void ThermalStats_ResetRelease(ThermalStats_ReleaseType *Release, uint32 NominalUs)
{
    Release->NominalUs = NominalUs;
    Release->LastStamp = 0U;
    Release->Releases = 0U;
    Release->GapMinUs = 0xFFFFFFFFUL;
    Release->GapMaxUs = 0U;
    Release->JitterMinUs = 0x7FFFFFFFL;
    Release->JitterMaxUs = -0x7FFFFFFFL;
    Release->Misses = 0U;
}

void ThermalStats_RecordRelease(ThermalStats_ReleaseType *Release, uint32 NowCycles,
                                sint32 Delayed)
{
    if (Delayed == pdFALSE) {
        ++Release->Misses;
    }

    if (Release->Releases > 0U) {
        /* Wrap-safe: unsigned difference of two DWT samples. */
        uint32 GapUs = Dwt_CyclesToUs((uint32)(NowCycles - Release->LastStamp));
        sint32 JitterUs = (sint32)GapUs - (sint32)Release->NominalUs;

        if (GapUs < Release->GapMinUs) {
            Release->GapMinUs = GapUs;
        }
        if (GapUs > Release->GapMaxUs) {
            Release->GapMaxUs = GapUs;
        }
        if (JitterUs < Release->JitterMinUs) {
            Release->JitterMinUs = JitterUs;
        }
        if (JitterUs > Release->JitterMaxUs) {
            Release->JitterMaxUs = JitterUs;
        }
    }
    Release->LastStamp = NowCycles;
    ++Release->Releases;
}

void ThermalStats_TaskSwitchedIn(void)
{
    uint32 Now = Dwt_Now();

    /* Charge the time since the last switch to idle if idle was running. */
    if (g_idleRunning == TRUE) {
        g_idleCycles += (uint32)(Now - g_switchStamp);
    }
    g_switchStamp = Now;

    if (g_idleHandle == NULL) {
        g_idleHandle = xTaskGetIdleTaskHandle();
    }
    g_idleRunning = (xTaskGetCurrentTaskHandle() == g_idleHandle) ? TRUE : FALSE;
}

uint8 ThermalStats_UpdateCpuLoad(void)
{
    uint32 Now;
    uint32 Idle;
    uint32 Total;
    uint32 IdleDelta;
    uint32 Load;

    /* The caller is running, so idle is not: the accumulator is complete. */
    taskENTER_CRITICAL();
    Now = Dwt_Now();
    Idle = g_idleCycles;
    taskEXIT_CRITICAL();

    Total = (uint32)(Now - g_cpuWindowStart);
    IdleDelta = (uint32)(Idle - g_cpuWindowIdle);
    g_cpuWindowStart = Now;
    g_cpuWindowIdle = Idle;

    /* The first window would include the boot sequence: open it only. */
    if (g_cpuWindowStarted == FALSE) {
        g_cpuWindowStarted = TRUE;
        return 0U;
    }

    if (Total == 0U || IdleDelta > Total) {
        Load = 0U;
    } else {
        Load = 100U - (uint32)(((uint64)IdleDelta * 100U) / Total);
    }

    g_cpuLoadNow = (uint8)Load;
    if (Load > g_cpuLoadPeak) {
        g_cpuLoadPeak = (uint8)Load;
    }
    return (uint8)Load;
}

uint8 ThermalStats_GetCpuLoadNow(void)
{
    return g_cpuLoadNow;
}

uint8 ThermalStats_GetCpuLoadPeak(void)
{
    return g_cpuLoadPeak;
}

void ThermalStats_ResetCpuPeak(void)
{
    g_cpuLoadPeak = g_cpuLoadNow;
}
