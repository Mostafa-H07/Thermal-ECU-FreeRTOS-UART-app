/* Alarm (priority 4, event driven): FR4 / QA1.
 *
 * Default build: the buzzer pattern is the AlarmSeq state machine, stepped
 * every 10 ms; each wake-up does a bounded amount of work, so Acq and Control
 * keep their releases during the pattern, and a second urgent event is
 * serviced immediately (it restarts the pattern).
 *
 * -DTHERMAL_BLOCKING_ALARM=ON: the BASE busy-wait sequence, kept to reproduce
 * the "before" measurements from the same code base. */
#include "Tasks.h"

#include "Actuators.h"
#include "App.h"
#include "board.h"
#include "Dwt.h"
#include "Exti.h"
#include "TimeUtil.h"

#if (configTICK_RATE_HZ != 1000)
#error "AlarmSeq timing assumes 1 ms ticks"
#endif

#define ALARM_BEEPS          3U
#define ALARM_ON_MS          300U
#define ALARM_OFF_MS         200U
#define ALARM_STEP_MS        10U   /* AlarmSeq_Step period while active */
#define ALARM_EXTI_REARM_MS  50U   /* PB0 debounce */

/* Event timestamps (DWT cycles): one writer each, the matching ISR. */
static volatile uint32 TaskAlarm_UartStamp;
static volatile uint32 TaskAlarm_GpioStamp;

/* Latency statistics: written by this task; reset requested by Command. */
static TaskAlarm_StatsType TaskAlarm_Stats;
static volatile uint32 TaskAlarm_ResetRequests;
static uint32 TaskAlarm_ResetsApplied;

void TaskAlarm_UrgentFromIsr(uint32 Source, BaseType_t *HigherPriorityTaskWoken)
{
    TaskHandle_t Alarm = App_GetAlarmTask();

    if (Source == ALARM_NOTIFY_GPIO) {
        TaskAlarm_GpioStamp = Dwt_Now();
    } else {
        TaskAlarm_UartStamp = Dwt_Now();
    }
    if (Alarm != NULL) {
        (void)xTaskNotifyFromISR(Alarm, Source, eSetBits, HigherPriorityTaskWoken);
    }
}

void TaskAlarm_UrgentFromUartIsr(BaseType_t *HigherPriorityTaskWoken)
{
    TaskAlarm_UrgentFromIsr(ALARM_NOTIFY_UART, HigherPriorityTaskWoken);
}

/* PB0 falling edge (priority 5). Masked here as anti-bounce; the Alarm task
 * re-arms it. */
void EXTI0_IRQHandler(void)
{
    BaseType_t Woken = pdFALSE;

    Exti_ClearPending(PANDA_URGENT_EXTI);
    Exti_Mask(PANDA_URGENT_EXTI);
    TaskAlarm_UrgentFromIsr(ALARM_NOTIFY_GPIO, &Woken);
    portYIELD_FROM_ISR(Woken);
}

/* Event -> last output command, in us. With both sources, the older event. */
static void TaskAlarm_RecordLatency(uint32 Sources)
{
    uint32 Now = Dwt_Now();
    uint32 LatencyUs = 0U;
    uint32 Requests = TaskAlarm_ResetRequests;

    if ((Sources & ALARM_NOTIFY_UART) != 0U) {
        LatencyUs = Dwt_CyclesToUs(Time_Elapsed(Now, TaskAlarm_UartStamp));
    }
    if ((Sources & ALARM_NOTIFY_GPIO) != 0U) {
        uint32 GpioUs = Dwt_CyclesToUs(Time_Elapsed(Now, TaskAlarm_GpioStamp));
        if (GpioUs > LatencyUs) {
            LatencyUs = GpioUs;
        }
    }

    taskENTER_CRITICAL();
    if (Requests != TaskAlarm_ResetsApplied) {
        TaskAlarm_Stats.LatencyLastUs = 0U;
        TaskAlarm_Stats.LatencyMaxUs = 0U;
        TaskAlarm_ResetsApplied = Requests;
    }
    ++TaskAlarm_Stats.Count;
    TaskAlarm_Stats.LatencyLastUs = LatencyUs;
    if (LatencyUs > TaskAlarm_Stats.LatencyMaxUs) {
        TaskAlarm_Stats.LatencyMaxUs = LatencyUs;
    }
    taskEXIT_CRITICAL();
}

/* FR4: command relay, buzzer and fault LED first, then measure. */
static void TaskAlarm_Assert(uint32 Sources)
{
    Actuators_AlarmAssert();
    TaskAlarm_RecordLatency(Sources);
    Actuators_SetAlarmProbe(TRUE);
}

static void TaskAlarm_RearmExti(void)
{
    Exti_ClearPending(PANDA_URGENT_EXTI);
    Exti_Unmask(PANDA_URGENT_EXTI);
}

#if defined(THERMAL_BLOCKING_ALARM)

void TaskAlarm_Run(void *Parameter)
{
    (void)Parameter;

    for (;;) {
        uint32 Bits = 0U;
        uint8 Beep;

        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &Bits, portMAX_DELAY);

        if ((Bits & ALARM_NOTIFY_CLEAR) != 0U) {
            Actuators_AlarmRelease();
        }
        if ((Bits & ALARM_NOTIFY_URGENT) != 0U) {
            TaskAlarm_Assert(Bits);

            /* BASELINE (before refactor): blocking sequence.
             * 3 x (buzzer ON 300 ms, OFF 200 ms) as busy waits at the
             * highest task priority: Acq and Control cannot run for ~1.5 s. */
            for (Beep = 0U; Beep < ALARM_BEEPS; ++Beep) {
                Actuators_SetBuzzer(TRUE);
                Dwt_DelayUs(ALARM_ON_MS * 1000U);
                Actuators_SetBuzzer(FALSE);
                Dwt_DelayUs(ALARM_OFF_MS * 1000U);
            }
            Actuators_SetAlarmProbe(FALSE);
            /* Fault LED and relay stay on until CLEAR_FAULT. */

            if ((Bits & ALARM_NOTIFY_GPIO) != 0U) {
                TaskAlarm_RearmExti(); /* the 1.5 s sequence was the debounce */
            }
        }
    }
}

#else

void TaskAlarm_Run(void *Parameter)
{
    AlarmSeq *Seq = ((const TaskAlarm_ParamType *)Parameter)->Seq;
    boolean RearmPending = FALSE;
    uint32 GpioEventTick = 0U;

    for (;;) {
        uint32 Bits = 0U;
        uint32 Now;
        TickType_t Wait = (AlarmSeq_IsActive(Seq) == TRUE || RearmPending == TRUE)
                ? pdMS_TO_TICKS(ALARM_STEP_MS) : portMAX_DELAY;

        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &Bits, Wait);
        Now = (uint32)xTaskGetTickCount();

        /* Clear first, so an urgent event in the same wake-up is never lost. */
        if ((Bits & ALARM_NOTIFY_CLEAR) != 0U) {
            AlarmSeq_Clear(Seq);
            Actuators_AlarmRelease();
            Actuators_SetAlarmProbe(FALSE);
        }
        if ((Bits & ALARM_NOTIFY_URGENT) != 0U) {
            TaskAlarm_Assert(Bits);
            AlarmSeq_Start(Seq, Now); /* also restarts a running pattern */
            if ((Bits & ALARM_NOTIFY_GPIO) != 0U) {
                RearmPending = TRUE;
                GpioEventTick = Now;
            }
        }

        /* One bounded step; the buzzer follows the state machine. */
        Actuators_SetBuzzer(AlarmSeq_Step(Seq, (uint32)xTaskGetTickCount()));
        if (AlarmSeq_IsActive(Seq) == FALSE) {
            Actuators_SetAlarmProbe(FALSE);
            /* LATCHED: fault LED and relay stay on until CLEAR_FAULT. */
        }

        if (RearmPending == TRUE && Time_HasElapsed(Now, GpioEventTick, ALARM_EXTI_REARM_MS) == TRUE) {
            TaskAlarm_RearmExti();
            RearmPending = FALSE;
        }
    }
}

#endif

void TaskAlarm_GetStats(TaskAlarm_StatsType *Stats)
{
    boolean ResetPending;

    taskENTER_CRITICAL();
    *Stats = TaskAlarm_Stats;
    ResetPending = (TaskAlarm_ResetRequests != TaskAlarm_ResetsApplied) ? TRUE : FALSE;
    taskEXIT_CRITICAL();

    if (ResetPending == TRUE) {
        Stats->LatencyLastUs = 0U;
        Stats->LatencyMaxUs = 0U;
    }
}

void TaskAlarm_RequestStatsReset(void)
{
    TaskAlarm_ResetRequests = TaskAlarm_ResetRequests + 1U;
}
