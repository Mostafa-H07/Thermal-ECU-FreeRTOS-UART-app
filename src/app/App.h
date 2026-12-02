/* =============================================================================
 * App.h - shared definitions for the whole Thermal ECU application
 *
 * Included by every app file. Sections 1-4 and 6 are plain C and also build on
 * the PC (tests/host, -DTHERMAL_HOST_TEST). Section 5 adds the target-only API.
 *
 * Contents
 *   SECTION 1  Build options
 *   SECTION 2  Types and limits
 *   SECTION 3  Time helpers (wrap-safe)
 *   SECTION 4  Critical section / assert
 *   SECTION 5  Task table
 *   SECTION 6  Notification bits and queue item
 * ============================================================================= */
#ifndef APP_H
#define APP_H

#include "Std_Types.h"

/* =============================================================================
 * SECTION 1: BUILD OPTIONS
 * What:  compile-time switches, set from CMake or the host test build.
 * Why:   one code base builds the normal firmware, the 'before' firmware and
 *        the PC tests.
 * ============================================================================= */

/* THERMAL_HOST_TEST       PC build of the pure modules (Sensors, Control,
 *                         Protocol): critical sections become no-ops.
 * THERMAL_BLOCKING_ALARM  -DTHERMAL_BLOCKING_ALARM=ON: the old blocking
 *                         1.5 s beep sequence, for the before/after test.
 * THERMAL_TEST_TICK_WRAP  -DTHERMAL_TEST_TICK_WRAP=ON: the FreeRTOS tick
 *                         starts 30 s before its 32-bit wrap
 *                         (configINITIAL_TICK_COUNT in FreeRTOSConfig.h). */

/* =============================================================================
 * SECTION 2: TYPES AND LIMITS
 * What:  temperatures (sint16, 0.1 degC), the snapshot, the configuration, the
 *        mode letter, and the release statistics.
 * Why:   plain value types are copied between tasks, never shared by pointer.
 * ============================================================================= */

#define THERMAL_CHANNELS          4U   /* ch0 = ADC, ch1..3 = models */
#define THERMAL_FIRST_SIM_CHANNEL 1U
#define THERMAL_NO_CHANNEL        0xFFU

#define THERMAL_THRESHOLD_MIN     0
#define THERMAL_THRESHOLD_MAX     1000
#define THERMAL_LOW_DEFAULT       400
#define THERMAL_HIGH_DEFAULT      600
#define THERMAL_SIM_MIN           (-400)
#define THERMAL_SIM_MAX           1250
#define THERMAL_STRESS_MAX        80U

/* FR2: one coherent snapshot. */
typedef struct {
    uint32 Sequence;                 /* 0 = nothing published yet */
    uint32 Timestamp;                /* tick count at publication */
    sint16 Temp[THERMAL_CHANNELS];   /* 0.1 degC; meaningful only if valid */
    uint8 ValidMask;                 /* bit n = channel n valid */
    uint8 MaxChannel;                /* THERMAL_NO_CHANNEL if none valid */
    sint16 MaxTemp;
} Thermal_SnapshotType;

/* FR6 configuration (copy). SimInput[0] is unused: channel 0 is the ADC. */
typedef struct {
    sint16 Low;
    sint16 High;
    sint16 SimInput[THERMAL_CHANNELS];
    uint8 StressPercent;
} Thermal_ConfigType;

typedef enum {
    THERMAL_MODE_NORMAL       = 'N',
    THERMAL_MODE_COOLING      = 'C',
    THERMAL_MODE_SENSOR_FAULT = 'F',
    THERMAL_MODE_ALARM        = 'A'
} Thermal_ModeType;

/* Priority: alarm latched > sensor fault (fail-safe) > cooling > normal. */
static inline Thermal_ModeType Thermal_GetMode(boolean AlarmLatched, boolean SensorFault,
                                               boolean RelayRequest)
{
    if (AlarmLatched == TRUE) {
        return THERMAL_MODE_ALARM;
    }
    if (SensorFault == TRUE) {
        return THERMAL_MODE_SENSOR_FAULT;
    }
    if (RelayRequest == TRUE) {
        return THERMAL_MODE_COOLING;
    }
    return THERMAL_MODE_NORMAL;
}

/* ---- 2.1 Release-gap statistics (value type, filled by ReleaseMon in Io.c) ---- */

typedef struct {
    uint32 Releases;     /* marks since the last reset */
    uint32 GapMinUs;
    uint32 GapMaxUs;
    sint32 JitterMinUs;
    sint32 JitterMaxUs;
    uint32 Misses;       /* missed releases since the last reset */
    uint32 TotalMisses;  /* missed releases since boot (never reset) */
} ReleaseMon_StatsType;

/* =============================================================================
 * SECTION 3: TIME HELPERS (WRAP-SAFE)
 * What:  elapsed time on free-running 32-bit counters (ticks, DWT cycles).
 * Why:   unsigned subtraction stays correct across a counter wrap.
 * ============================================================================= */

/* Wrap-safe time arithmetic for free-running 32-bit counters (FreeRTOS ticks,
 * DWT cycles). Unsigned subtraction gives the true elapsed time across a
 * wrap as long as the interval is shorter than 2^32 counts.
 * Never write "Now >= Start + Duration": it fails when Start + Duration
 * wraps past zero but Now has not yet. */
static inline uint32 Time_Elapsed(uint32 Now, uint32 Start)
{
    return (uint32)(Now - Start);
}

static inline boolean Time_HasElapsed(uint32 Now, uint32 Start, uint32 Duration)
{
    return (Time_Elapsed(Now, Start) >= Duration) ? TRUE : FALSE;
}

/* =============================================================================
 * SECTION 4: CRITICAL SECTION / ASSERT
 * What:  the only place the pure modules learn about their environment.
 * Why:   target: FreeRTOS critical sections and configASSERT; PC tests: no-ops
 *        and abort().
 * ============================================================================= */

/* The only place components learn about their environment.
 * Target: FreeRTOS critical sections (BASEPRI) and configASSERT.
 * Host tests (-DTHERMAL_HOST_TEST): single-threaded, so no-ops and abort(). */
#ifdef THERMAL_HOST_TEST
#include <stdlib.h>
#define PLATFORM_CRITICAL_ENTER() ((void)0)
#define PLATFORM_CRITICAL_EXIT()  ((void)0)
#define PLATFORM_ASSERT(Condition) \
    do { if (!(Condition)) { abort(); } } while (0)
#else
#include "FreeRTOS.h"
#include "task.h"
/* Task context only: none of the component calls that use these run in an ISR. */
#define PLATFORM_CRITICAL_ENTER() taskENTER_CRITICAL()
#define PLATFORM_CRITICAL_EXIT()  taskEXIT_CRITICAL()
#define PLATFORM_ASSERT(Condition) configASSERT(Condition)
#endif

/* =============================================================================
 * SECTION 5: TASK TABLE
 * What:  every task's name, priority, period or trigger and stack size, plus
 *        the target-only API used by main.c.
 * Why:   one place to read and change the whole schedule.
 * Owner: Tasks.c creates the tasks from these numbers.
 * ============================================================================= */

/*  Task    Prio  Period / trigger                      Stack (words)
 *  Alarm    4    event: task notification              160
 *  Acq      3    10 ms  (ADC + models + filters)        192
 *  Ctrl     2    50 ms  (demand, PWM, relay)            160
 *  Telem    1    100 ms (CSV telemetry, CPU load)       224
 *  Cmd      1    event: command queue                   288
 *  Lcd      1    250 ms (one LCD byte per tick)         192
 *  Stress   1    10 ms  (lab extra: STRESS %)           128
 *  Idle     0    -                                      128 (configMINIMAL_STACK_SIZE)
 * Stack sizes keep >= 25 % free in the -O0 worst case (QA4). */

/* Periods */
#define ACQ_PERIOD_MS             10U
#define CTRL_PERIOD_MS            50U
#define TELEM_PERIOD_MS           100U
#define LCD_PERIOD_MS             250U
#define STRESS_PERIOD_MS          10U
#define SNAPSHOT_MAX_AGE_MS       (3U * ACQ_PERIOD_MS) /* older = not fresh */

#define PRIO_ALARM                4U
#define PRIO_ACQ                  3U
#define PRIO_CTRL                 2U
#define PRIO_LOW                  1U

#define STACK_ALARM               160U
#define STACK_ACQ                 192U
#define STACK_CTRL                160U
#define STACK_TELEM               224U
#define STACK_CMD                 288U
#define STACK_LCD                 192U
#define STACK_STRESS              128U

#ifndef THERMAL_HOST_TEST
/* Called by main() after the drivers are initialised and before
 * vTaskStartScheduler(): creates every context, the queue and the tasks, and
 * enables the EXTI0 and USART1 interrupts. Halts with fail-safe outputs if
 * anything cannot be created. */
void App_Init(void);

/* Queue the '#' boot banner (sent once the scheduler unmasks USART1). */
void App_SendBanner(uint8 AdcStatus);

/* Fatal hooks: relay ON, buzzer OFF, fault LED ON. */
void App_FailSafe(void);
#endif

/* =============================================================================
 * SECTION 6: NOTIFICATION BITS AND QUEUE ITEM
 * What:  the bits the ISRs and the Command task send to the Alarm task, and
 *        the line the UART ISR sends to the Command task.
 * ============================================================================= */

/* Alarm task notification bits */
#define ALARM_NOTIFY_UART         0x01UL
#define ALARM_NOTIFY_GPIO         0x02UL
#define ALARM_NOTIFY_CLEAR        0x04UL
#define ALARM_NOTIFY_URGENT       (ALARM_NOTIFY_UART | ALARM_NOTIFY_GPIO)

#define LINE_ASM_MAX        32U

/* PushByte results */
#define LINE_ASM_NONE       0U  /* no complete line yet */
#define LINE_ASM_OK         1U
#define LINE_ASM_TOO_LONG   2U
#define LINE_ASM_RX_ERROR   3U

/* A completed line, copied by value through the command queue. */
typedef struct {
    char Text[LINE_ASM_MAX + 1U];
    uint8 Status;                  /* LINE_ASM_OK / _TOO_LONG / _RX_ERROR */
} LineAsm_LineType;

#endif
