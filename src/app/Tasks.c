/* =============================================================================
 * Tasks.c - the application: creates everything and runs the seven tasks
 *
 * Target only (FreeRTOS + drivers). main() calls App_Init() and App_SendBanner(),
 * then starts the scheduler. The FreeRTOS hooks stay in main.c.
 *
 * Contents
 *   SECTION 1  Shared contexts and handles
 *   SECTION 2  App_Init: create contexts, queue, tasks, interrupts
 *   SECTION 3  Interrupts: UART RX line, EXTI0 (PB0)
 *   SECTION 4  Alarm task
 *   SECTION 5  Acquisition task
 *   SECTION 6  Control task
 *   SECTION 7  Telemetry task
 *   SECTION 8  Command task
 *   SECTION 9  Display task
 *   SECTION 10  Stress task
 * ============================================================================= */
#include "App.h"
#include "Control.h"
#include "Io.h"
#include "Protocol.h"
#include "Sensors.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "Adc.h"
#include "board.h"
#include "Dwt.h"
#include "Exti.h"
#include "Lcd.h"
#include "Rcc.h"
#include "Usart.h"

/* =============================================================================
 * SECTION 1: SHARED CONTEXTS AND HANDLES
 * What:  the wiring of every task (pointers to its opaque contexts), the task
 *        handles and the per-task tables.
 * Why:   every context is created once in App_Init; each task then gets only
 *        the pointers it needs.
 * Owner: written by App_Init before the scheduler starts, then read-only.
 * ============================================================================= */

/* ---- 1.1 Task wiring (each pointer is an instance owned by that task) ---- */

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

typedef struct {
    uint32 Count;
    uint32 LatencyLastUs;
    uint32 LatencyMaxUs;
} TaskAlarm_StatsType;

/* ---- 1.2 Constants used by App_Init ---- */

/* Model parameters (same as the base). */
#define MODEL_INITIAL_TENTHS      200 /* 20.0 degC ambient at boot */
static const uint32 App_ModelTauMs[THERMAL_CHANNELS] = { 0U, 2000U, 4000U, 8000U };

/* Alarm beep pattern: 3 x (300 ms ON, 200 ms OFF). */
#define ALARM_BEEPS               3U
#define ALARM_ON_MS               300U
#define ALARM_OFF_MS              200U

#define CMD_QUEUE_LENGTH          4U

/* NVIC: both ISRs call FromISR APIs, so their numerical priority must be
 * >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5). */
#define NVIC_PRIO_EXTI0           5U
#define NVIC_PRIO_USART1          6U

#define APP_TASK_COUNT            7U
#define APP_TASK_ALARM            0U
#define APP_STACK_REPORT_MAX      8U

/* Task wiring: set once in App_Init, then only read by the tasks. */
static TaskAcq_ParamType App_AcqParam;
static TaskControl_ParamType App_ControlParam;
static TaskAlarm_ParamType App_AlarmParam;
static TaskTelemetry_ParamType App_TelemetryParam;
static TaskCommand_ParamType App_CommandParam;
static TaskDisplay_ParamType App_DisplayParam;
static TaskStress_ParamType App_StressParam;

static TaskHandle_t App_TaskHandles[APP_TASK_COUNT];
static const char *const App_TaskNames[APP_TASK_COUNT] = {
    "Alarm", "Acq", "Ctrl", "Telem", "Cmd", "Lcd", "Stress"
};
static const uint16 App_TaskStackWords[APP_TASK_COUNT] = {
    STACK_ALARM, STACK_ACQ, STACK_CTRL, STACK_TELEM, STACK_CMD, STACK_LCD, STACK_STRESS
};

/* Forward declarations: App_Init (Section 2) wires up functions defined later. */
static void TaskAlarm_Run(void *Parameter);
static void TaskAcq_Run(void *Parameter);
static void TaskControl_Run(void *Parameter);
static void TaskTelemetry_Run(void *Parameter);
static void TaskCommand_Run(void *Parameter);
static void TaskDisplay_Run(void *Parameter);
static void TaskStress_Run(void *Parameter);
static void TaskDisplay_WriteLcdByte(uint8 Byte, boolean IsData);
static void TaskAlarm_UrgentFromUartIsr(BaseType_t *HigherPriorityTaskWoken);
typedef void (*Comms_UrgentFnType)(BaseType_t *HigherPriorityTaskWoken);
static void Comms_Init(QueueHandle_t LineQueue, LineAsm *Assembler, Comms_UrgentFnType UrgentFromIsr);

static TaskHandle_t App_GetAlarmTask(void)
{
    return App_TaskHandles[APP_TASK_ALARM];
}

/* =============================================================================
 * SECTION 2: APP_INIT: CREATE CONTEXTS, QUEUE, TASKS, INTERRUPTS
 * What:  claims every opaque context from its static pool, creates the command
 *        queue and the seven tasks, then enables EXTI0 and USART1.
 * Why:   one composition root: the only place that knows which task owns which
 *        context.
 * Owner: main(), once, before the scheduler starts.
 * ============================================================================= */

/* ---- 2.1 Helpers ---- */

static void App_Halt(void)
{
    taskDISABLE_INTERRUPTS();
    Actuators_FailSafe();
    for (;;) {
    }
}

static void App_Require(const void *Pointer)
{
    if (Pointer == NULL) {
        App_Halt(); /* a static pool is too small */
    }
}

static void App_CreateTask(TaskFunction_t Function, uint8 Index, void *Parameter,
                           UBaseType_t Priority)
{
    if (xTaskCreate(Function, App_TaskNames[Index], App_TaskStackWords[Index], Parameter,
                    Priority, &App_TaskHandles[Index]) != pdPASS) {
        App_Halt();
    }
}

/* ---- 2.2 App_Init ---- */

void App_Init(void)
{
    SnapshotStore *Store;
    ThermalConfig *Config;
    ReleaseMon *AcqRelease;
    ReleaseMon *CtrlRelease;
    LineAsm *Assembler;
    QueueHandle_t LineQueue;
    uint32 CyclesPerUs = Dwt_UsToCycles(1U);
    uint8 Channel;

    /* ---- Component instances (static pools, no heap) ---- */
    Store = SnapshotStore_Create();
    Config = ThermalConfig_Create();
    AcqRelease = ReleaseMon_Create(ACQ_PERIOD_MS * 1000U, CyclesPerUs);
    CtrlRelease = ReleaseMon_Create(CTRL_PERIOD_MS * 1000U, CyclesPerUs);
    Assembler = LineAsm_Create();
    App_Require(Store);
    App_Require(Config);
    App_Require(AcqRelease);
    App_Require(CtrlRelease);
    App_Require(Assembler);

    for (Channel = 0U; Channel < THERMAL_CHANNELS; ++Channel) {
        App_AcqParam.Filter[Channel] = TempFilter_Create(); /* one per channel */
        App_Require(App_AcqParam.Filter[Channel]);
        App_AcqParam.Model[Channel] = NULL;
    }
    for (Channel = THERMAL_FIRST_SIM_CHANNEL; Channel < THERMAL_CHANNELS; ++Channel) {
        App_AcqParam.Model[Channel] = ThermalModel_Create(App_ModelTauMs[Channel], ACQ_PERIOD_MS,
                                                          MODEL_INITIAL_TENTHS);
        App_Require(App_AcqParam.Model[Channel]);
    }
    App_AcqParam.Store = Store;
    App_AcqParam.Config = Config;
    App_AcqParam.Release = AcqRelease;

    App_ControlParam.Store = Store;
    App_ControlParam.Config = Config;
    App_ControlParam.Cooling = CoolingCtrl_Create();
    App_ControlParam.Release = CtrlRelease;
    App_Require(App_ControlParam.Cooling);

    App_AlarmParam.Seq = AlarmSeq_Create(ALARM_ON_MS, ALARM_OFF_MS, ALARM_BEEPS);
    App_Require(App_AlarmParam.Seq);

    App_TelemetryParam.Store = Store;
    App_TelemetryParam.AcqRelease = AcqRelease;
    App_TelemetryParam.CtrlRelease = CtrlRelease;

    App_CommandParam.Config = Config;
    App_CommandParam.AcqRelease = AcqRelease;
    App_CommandParam.CtrlRelease = CtrlRelease;

    App_DisplayParam.Store = Store;
    App_DisplayParam.Writer = LcdWriter_Create(TaskDisplay_WriteLcdByte);
    App_Require(App_DisplayParam.Writer);

    App_StressParam.Config = Config;

    /* ---- RTOS objects ---- */
    LineQueue = xQueueCreate(CMD_QUEUE_LENGTH, sizeof(LineAsm_LineType));
    App_Require(LineQueue);

    App_CreateTask(TaskAlarm_Run, APP_TASK_ALARM, &App_AlarmParam, PRIO_ALARM);
    App_CreateTask(TaskAcq_Run, 1U, &App_AcqParam, PRIO_ACQ);
    App_CreateTask(TaskControl_Run, 2U, &App_ControlParam, PRIO_CTRL);
    App_CreateTask(TaskTelemetry_Run, 3U, &App_TelemetryParam, PRIO_LOW);
    App_CreateTask(TaskCommand_Run, 4U, &App_CommandParam, PRIO_LOW);
    App_CreateTask(TaskDisplay_Run, 5U, &App_DisplayParam, PRIO_LOW);
    App_CreateTask(TaskStress_Run, 6U, &App_StressParam, PRIO_LOW);

    /* ---- Interrupt sources. The kernel keeps BASEPRI raised from the first
     * API call until vTaskStartScheduler, so neither ISR runs before then. */
    Comms_Init(LineQueue, Assembler, TaskAlarm_UrgentFromUartIsr);
    (void)Exti_Init(PANDA_URGENT_PORT, PANDA_URGENT_EXTI, EXTI_FALLING);
    NVIC_SetPriority(EXTI0_IRQn, NVIC_PRIO_EXTI0);
    NVIC_SetPriority(USART1_IRQn, NVIC_PRIO_USART1);
    NVIC_ClearPendingIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
}

/* ---- 2.3 Boot banner, fail-safe and stack report ---- */

void App_SendBanner(uint8 AdcStatus)
{
    TextFmt_BufType Text;

    TextFmt_Clear(&Text);
#if defined(THERMAL_BLOCKING_ALARM)
    TextFmt_AddStr(&Text, "# Thermal ECU REFACTOR alarm=blocking sysclk=");
#else
    TextFmt_AddStr(&Text, "# Thermal ECU REFACTOR alarm=state-machine sysclk=");
#endif
    TextFmt_AddUint(&Text, Rcc_GetSysClockHz());
    TextFmt_AddStr(&Text, (AdcStatus == OK) ? " adc=ok\r\n" : " adc=CAL_FAIL\r\n");
    Comms_SendRaw(&Text);

    TextFmt_Clear(&Text);
    TextFmt_AddStr(&Text, "# T,mode,t0,t1,t2,t3,maxCh,maxT,dem%,cpu%,"
                          "fSensor,fDeadline,fComm,nUrgent\r\n");
    Comms_SendRaw(&Text);
}

void App_FailSafe(void)
{
    Actuators_FailSafe();
}

static uint8 App_FreePercent(TaskHandle_t Task, uint32 StackWords)
{
    uint32 FreeWords = (Task != NULL) ? (uint32)uxTaskGetStackHighWaterMark(Task) : 0U;
    return (uint8)((FreeWords * 100U) / StackWords);
}

static uint8 App_GetStackReport(const char *Names[], uint8 FreePercent[], uint8 Max)
{
    uint8 Index;
    uint8 Count = 0U;

    for (Index = 0U; Index < APP_TASK_COUNT && Count < Max; ++Index) {
        Names[Count] = App_TaskNames[Index];
        FreePercent[Count] = App_FreePercent(App_TaskHandles[Index], App_TaskStackWords[Index]);
        ++Count;
    }
    if (Count < Max) {
        Names[Count] = "Idle";
        FreePercent[Count] = App_FreePercent(xTaskGetIdleTaskHandle(), configMINIMAL_STACK_SIZE);
        ++Count;
    }
    return Count;
}

/* =============================================================================
 * SECTION 3: INTERRUPTS: UART RX LINE, EXTI0 (PB0)
 * What:  the two urgent sources (FR4) and the command input. Each ISR
 *        timestamps the event, notifies the Alarm task and yields.
 * Why:   the alarm outputs are commanded by the highest-priority task within
 *        microseconds, without waiting for the control release.
 * Owner: USART1 RX ISR (priority 6) and EXTI0 ISR (priority 5).
 * ============================================================================= */

/* ---- 3.1 Urgent-event entry (shared by both ISRs) ---- */

/* Event timestamps (DWT cycles): one writer each, the matching ISR. */
static volatile uint32 TaskAlarm_UartStamp;
static volatile uint32 TaskAlarm_GpioStamp;

/* Timestamp the event (for the QA1 latency) and wake the Alarm task. */
static void TaskAlarm_UrgentFromIsr(uint32 Source, BaseType_t *HigherPriorityTaskWoken)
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

static void TaskAlarm_UrgentFromUartIsr(BaseType_t *HigherPriorityTaskWoken)
{
    TaskAlarm_UrgentFromIsr(ALARM_NOTIFY_UART, HigherPriorityTaskWoken);
}

/* ---- 3.2 EXTI0 ISR: PB0 urgent input ---- */

/* EXTI0 ISR: PB0 falling edge (SW4 or a wire from B0 to GND), NVIC priority 5.
 * Trigger: the urgent GPIO event (FR4).
 * Reads:   nothing. Writes: the GPIO timestamp, a notification to Alarm.
 * Masks EXTI0 as anti-bounce; the Alarm task re-arms it 50 ms later. */
void EXTI0_IRQHandler(void)
{
    BaseType_t Woken = pdFALSE;

    Exti_ClearPending(PANDA_URGENT_EXTI);
    Exti_Mask(PANDA_URGENT_EXTI);
    TaskAlarm_UrgentFromIsr(ALARM_NOTIFY_GPIO, &Woken);
    portYIELD_FROM_ISR(Woken);
}

/* ---- 3.3 USART1 RX: line assembly and the command queue ---- */

static QueueHandle_t Comms_Queue;
static LineAsm *Comms_Assembler;           /* used by the USART1 ISR only */
static Comms_UrgentFnType Comms_Urgent;

/* One writer: the USART1 RX ISR. */
static volatile uint32 Comms_IsrFaults;    /* USART1 ISR */

/* USART1 RX ISR callback, NVIC priority 6, called once per received byte.
 * Trigger: every byte on PA10. Feeds LineAsm; on a complete line it
 * writes the line (by value) to the command queue, and for INJECT_FAULT it
 * also notifies the Alarm task directly (urgent path, FR4).
 * Writes: Comms_IsrFaults (bad lines, full queue). */
static void Comms_RxCallback(uint8 Byte, uint8 HasError)
{
    BaseType_t Woken = pdFALSE;
    LineAsm_LineType Line;
    uint8 Status = LineAsm_PushByte(Comms_Assembler, Byte, HasError, &Line);

    if (Status == LINE_ASM_NONE) {
        return;
    }

    /* FR4 urgent path: recognise INJECT_FAULT here, not in the command task. */
    if (Status == LINE_ASM_OK && Command_IsInjectFault(Line.Text) == TRUE
            && Comms_Urgent != NULL) {
        Comms_Urgent(&Woken);
    }
    if (Status != LINE_ASM_OK) {
        ++Comms_IsrFaults;
    }
    if (xQueueSendFromISR(Comms_Queue, &Line, &Woken) != pdPASS) {
        ++Comms_IsrFaults;
    }
    portYIELD_FROM_ISR(Woken);
}

static void Comms_Init(QueueHandle_t LineQueue, LineAsm *Assembler, Comms_UrgentFnType UrgentFromIsr)
{
    Comms_Queue = LineQueue;
    Comms_Assembler = Assembler;
    Comms_Urgent = UrgentFromIsr;
    Usart1_EnableRxInterrupt(Comms_RxCallback);
}

static void Comms_ReceiveLine(LineAsm_LineType *Line)
{
    while (xQueueReceive(Comms_Queue, Line, portMAX_DELAY) != pdTRUE) {
    }
}

/* RX errors + overlong lines + RX queue full + dropped telemetry/replies. */
static uint32 Comms_GetFaultCount(void)
{
    return Comms_IsrFaults + Comms_GetTxFaultCount();
}

/* =============================================================================
 * SECTION 4: ALARM TASK
 * What:  commands relay, buzzer and fault LED on an urgent event, measures the
 *        latency, then steps the beep state machine.
 * Why:   FR4 / QA1; the state machine keeps every step short so no other task
 *        is blocked.
 * Owner: Alarm task (priority 4).
 * ============================================================================= */

/* ---- 4.1 Timing and latency statistics ---- */

#if (configTICK_RATE_HZ != 1000)
#error "AlarmSeq timing assumes 1 ms ticks"
#endif

#define ALARM_STEP_MS        10U   /* AlarmSeq_Step period while active */
#define ALARM_EXTI_REARM_MS  50U   /* PB0 debounce */

/* Latency statistics: written by this task; reset requested by Command. */
static TaskAlarm_StatsType TaskAlarm_Stats;
static volatile uint32 TaskAlarm_ResetRequests;
static uint32 TaskAlarm_ResetsApplied;

/* ---- 4.2 Event handling ---- */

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

/* ---- 4.3 Task loop ---- */

#if defined(THERMAL_BLOCKING_ALARM)

/* Alarm task, BASELINE (before refactor) variant: -DTHERMAL_BLOCKING_ALARM=ON.
 * Priority 4. Trigger: task notification (UART/GPIO urgent bit, CLEAR bit).
 * Writes the alarm outputs, then busy-waits the beep pattern for 1.5 s,
 * which blocks Acq and Control: kept only for the before/after measurement. */
static void TaskAlarm_Run(void *Parameter)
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

/* Alarm task. Priority 4 (highest). Trigger: task notification (UART/GPIO
 * urgent bit from the ISRs, CLEAR bit from Command); wakes every 10 ms while
 * the beep pattern runs. Reads: notification bits, tick count, event stamps.
 * Writes: alarm outputs via Actuators, its AlarmSeq, latency statistics.
 * Every pass does a fixed, small amount of work. */
static void TaskAlarm_Run(void *Parameter)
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

/* ---- 4.4 Statistics access (Telemetry, Command) ---- */

static void TaskAlarm_GetStats(TaskAlarm_StatsType *Stats)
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

static void TaskAlarm_RequestStatsReset(void)
{
    TaskAlarm_ResetRequests = TaskAlarm_ResetRequests + 1U;
}

/* =============================================================================
 * SECTION 5: ACQUISITION TASK
 * What:  samples ADC channel 0, steps the three thermal models, filters all
 *        four channels and publishes one snapshot.
 * Why:   FR1 + FR2.
 * Owner: Acquisition task; it owns the 4 TempFilter and 3 ThermalModel
 *        instances.
 * ============================================================================= */

/* Channel 0: raw 0..4095 maps to 0.0..100.0 degC; the ends mean open/short. */
#define ADC_FULL_SCALE      4095U
#define ADC_RAW_MIN_VALID   20U
#define ADC_RAW_MAX_VALID   4075U
#define CH0_SPAN_TENTHS     1000U

/* Single writer: this task. */
static volatile uint32 TaskAcq_SensorFaults; /* a channel filter became invalid */
static volatile uint32 TaskAcq_AdcErrors;    /* EOC timeouts */

static void TaskAcq_Filter(TempFilter *Filter, uint8 Channel, sint16 Sample, boolean SampleValid,
                           sint16 Temp[THERMAL_CHANNELS], uint8 *ValidMask)
{
    boolean WasValid = TempFilter_IsValid(Filter);
    boolean IsValid = TempFilter_Update(Filter, Sample, SampleValid, &Temp[Channel]);

    if (WasValid == TRUE && IsValid == FALSE) {
        TaskAcq_SensorFaults = TaskAcq_SensorFaults + 1U;
    }
    if (IsValid == TRUE) {
        *ValidMask = (uint8)(*ValidMask | (1U << Channel));
    }
}

/* Acquisition task. Priority 3, every 10 ms (xTaskDelayUntil).
 * Reads:  ADC1 channel 0, the simulation inputs (ThermalConfig copy).
 * Writes: its filters and models, the SnapshotStore, its ReleaseMon,
 *         the sensor-fault and ADC-error counters. */
static void TaskAcq_Run(void *Parameter)
{
    const TaskAcq_ParamType *Param = (const TaskAcq_ParamType *)Parameter;
    TickType_t LastWake = xTaskGetTickCount();

    for (;;) {
        BaseType_t Delayed = xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(ACQ_PERIOD_MS));
        Thermal_ConfigType Config;
        Thermal_SnapshotType Snapshot;
        sint16 Temp[THERMAL_CHANNELS];
        uint8 ValidMask = 0U;
        uint16 Raw = 0U;
        boolean Valid;
        uint8 Channel;

        ReleaseMon_Mark(Param->Release, Dwt_Now(), (Delayed == pdFALSE) ? TRUE : FALSE);
        ThermalConfig_Get(Param->Config, &Config);

        /* FR1: channel 0 from ADC1; out-of-range raw means open/short. */
        if (Adc_ReadChannel(PANDA_POT_ADC_CHANNEL, &Raw) == OK) {
            Valid = (Raw >= ADC_RAW_MIN_VALID && Raw <= ADC_RAW_MAX_VALID) ? TRUE : FALSE;
        } else {
            Valid = FALSE;
            TaskAcq_AdcErrors = TaskAcq_AdcErrors + 1U;
        }
        TaskAcq_Filter(Param->Filter[0], 0U,
                       (sint16)(((uint32)Raw * CH0_SPAN_TENTHS + ADC_FULL_SCALE / 2U)
                                / ADC_FULL_SCALE),
                       Valid, Temp, &ValidMask);

        /* FR1: channels 1..3 from their own lag-model instances. */
        for (Channel = THERMAL_FIRST_SIM_CHANNEL; Channel < THERMAL_CHANNELS; ++Channel) {
            TaskAcq_Filter(Param->Filter[Channel], Channel,
                           ThermalModel_Step(Param->Model[Channel], Config.SimInput[Channel]),
                           TRUE, Temp, &ValidMask);
        }

        /* FR2: one coherent snapshot. */
        SnapshotStore_Build(&Snapshot, (uint32)xTaskGetTickCount(), Temp, ValidMask);
        SnapshotStore_Publish(Param->Store, &Snapshot);
    }
}

static uint32 TaskAcq_GetSensorFaults(void)
{
    return TaskAcq_SensorFaults;
}

static uint32 TaskAcq_GetAdcErrors(void)
{
    return TaskAcq_AdcErrors;
}

/* =============================================================================
 * SECTION 6: CONTROL TASK
 * What:  turns the latest snapshot into cooling demand, PWM duty and a relay
 *        request.
 * Why:   FR3, with hysteresis and a fail-safe on missing/stale data.
 * Owner: Control task; it owns the CoolingCtrl instance.
 * ============================================================================= */

/* Control task. Priority 2, every 50 ms (xTaskDelayUntil).
 * Reads:  the snapshot (copy) and the thresholds (ThermalConfig copy).
 * Writes: demand, relay request and fault flag via Actuators (PWM and
 *         relay), its ReleaseMon, and toggles the PB6 probe. */
static void TaskControl_Run(void *Parameter)
{
    const TaskControl_ParamType *Param = (const TaskControl_ParamType *)Parameter;
    TickType_t LastWake = xTaskGetTickCount();

    for (;;) {
        BaseType_t Delayed = xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
        Thermal_SnapshotType Snapshot;
        Thermal_ConfigType Config;
        CoolingCtrl_OutputType Output;

        ReleaseMon_Mark(Param->Release, Dwt_Now(), (Delayed == pdFALSE) ? TRUE : FALSE);
        Actuators_ToggleControlProbe();

        SnapshotStore_Read(Param->Store, &Snapshot);
        ThermalConfig_Get(Param->Config, &Config);
        CoolingCtrl_Update(Param->Cooling, &Snapshot, (uint32)xTaskGetTickCount(),
                           pdMS_TO_TICKS(SNAPSHOT_MAX_AGE_MS), Config.Low, Config.High, &Output);

        /* PWM, relay request (arbitrated with the alarm latch), fault flag. */
        Actuators_SetControl(Output.Demand, Output.RelayRequest, Output.SensorFault);
    }
}

/* =============================================================================
 * SECTION 7: TELEMETRY TASK
 * What:  sends one CSV telemetry line and closes the CPU-load window.
 * Why:   FR5 (telemetry every 100 ms) and QA3 (CPU load).
 * Owner: Telemetry task.
 * ============================================================================= */

/* Telemetry task. Priority 1, every 100 ms (xTaskDelayUntil).
 * Reads:  snapshot, actuator status, release monitors, alarm statistics,
 *         fault counters (all as copies).
 * Writes: one T,... line to the TX ring (dropped if short of room) and the
 *         CPU-load window. */
static void TaskTelemetry_Run(void *Parameter)
{
    const TaskTelemetry_ParamType *Param = (const TaskTelemetry_ParamType *)Parameter;
    TickType_t LastWake = xTaskGetTickCount();
    TextFmt_BufType Text;

    for (;;) {
        TextFmt_TelemetryType Data;
        Actuators_StatusType Status;
        ReleaseMon_StatsType Acq;
        ReleaseMon_StatsType Ctrl;
        TaskAlarm_StatsType Alarm;

        (void)xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(TELEM_PERIOD_MS));
        Data.Cpu = CpuLoad_Update();

        SnapshotStore_Read(Param->Store, &Data.Snapshot);
        Actuators_GetStatus(&Status);
        ReleaseMon_Get(Param->AcqRelease, &Acq);
        ReleaseMon_Get(Param->CtrlRelease, &Ctrl);
        TaskAlarm_GetStats(&Alarm);

        Data.Mode = Thermal_GetMode(Status.AlarmLatched, Status.SensorFault, Status.RelayRequest);
        Data.Demand = Status.Demand;
        /* Each counter has one writer; they are only summed here. */
        Data.FaultSensor = TaskAcq_GetSensorFaults();
        Data.FaultDeadline = Acq.TotalMisses + Ctrl.TotalMisses;
        Data.FaultComm = Comms_GetFaultCount();
        Data.UrgentCount = Alarm.Count;

        TextFmt_Telemetry(&Text, &Data);
        Comms_SendTelemetry(&Text); /* dropped and counted if the ring is short */
    }
}

/* =============================================================================
 * SECTION 8: COMMAND TASK
 * What:  parses each received line and replies ACK/NACK; applies settings
 *        through the validated ThermalConfig setters.
 * Why:   FR6, and the lab extras (CLEAR_FAULT, GET_CFG, STATS, STRESS).
 * Owner: Command task; the only writer of ThermalConfig.
 * ============================================================================= */

static void TaskCommand_Ack(const char *Word)
{
    TextFmt_BufType Text;
    TextFmt_Reply(&Text, "ACK ", Word);
    Comms_SendReply(&Text);
}

static void TaskCommand_Nack(Command_ReasonType Reason)
{
    TextFmt_BufType Text;
    TextFmt_Reply(&Text, "NACK ", Command_ReasonText(Reason));
    Comms_SendReply(&Text);
}

/* Map a ThermalConfig result onto ACK / NACK. */
static void TaskCommand_ReplyConfig(Command_IdType Id, ThermalConfig_ResultType Result)
{
    switch (Result) {
        case THERMAL_CONFIG_OK:      TaskCommand_Ack(Command_Name(Id)); break;
        case THERMAL_CONFIG_ORDER:   TaskCommand_Nack(COMMAND_REASON_LOW_NOT_BELOW_HIGH); break;
        case THERMAL_CONFIG_CHANNEL: TaskCommand_Nack(COMMAND_REASON_CHANNEL); break;
        case THERMAL_CONFIG_RANGE:
        default:                     TaskCommand_Nack(COMMAND_REASON_RANGE); break;
    }
}

static void TaskCommand_GetConfig(const TaskCommand_ParamType *Param)
{
    Thermal_ConfigType Config;
    TextFmt_BufType Text;

    ThermalConfig_Get(Param->Config, &Config);
    TextFmt_Config(&Text, &Config);
    Comms_SendReply(&Text);
    TaskCommand_Ack("GET_CFG");
}

static void TaskCommand_Stats(const TaskCommand_ParamType *Param)
{
    TextFmt_BufType Text;
    ReleaseMon_StatsType Release;
    TaskAlarm_StatsType Alarm;
    const char *Names[APP_STACK_REPORT_MAX];
    uint8 FreePercent[APP_STACK_REPORT_MAX];
    uint8 Count;

    ReleaseMon_Get(Param->AcqRelease, &Release);
    TextFmt_StatsRelease(&Text, "ACQ", &Release);
    Comms_SendReply(&Text);
    ReleaseMon_Get(Param->CtrlRelease, &Release);
    TextFmt_StatsRelease(&Text, "CTRL", &Release);
    Comms_SendReply(&Text);

    TaskAlarm_GetStats(&Alarm);
    TextFmt_StatsCpu(&Text, CpuLoad_GetNow(), CpuLoad_GetPeak(),
                     Alarm.Count, Alarm.LatencyLastUs, Alarm.LatencyMaxUs);
    Comms_SendReply(&Text);

    Count = App_GetStackReport(Names, FreePercent, APP_STACK_REPORT_MAX);
    TextFmt_StatsStack(&Text, Names, FreePercent, Count);
    Comms_SendReply(&Text);

    TextFmt_StatsHeap(&Text, (uint32)xPortGetFreeHeapSize(), Comms_GetTelemetryDrops(),
                      TaskAcq_GetAdcErrors(), Rcc_GetSysClockHz());
    Comms_SendReply(&Text);

    TaskCommand_Ack("STATS");
}

static void TaskCommand_Handle(const TaskCommand_ParamType *Param, const LineAsm_LineType *Line)
{
    Command_ParsedType Parsed;

    if (Line->Status == LINE_ASM_TOO_LONG) {
        TaskCommand_Nack(COMMAND_REASON_TOO_LONG);
        return;
    }
    if (Line->Status == LINE_ASM_RX_ERROR) {
        TaskCommand_Nack(COMMAND_REASON_RX_ERROR);
        return;
    }

    Command_Parse(Line->Text, &Parsed);
    switch (Parsed.Id) {
        case COMMAND_NONE:
            break; /* blank line */
        case COMMAND_ERROR:
            TaskCommand_Nack(Parsed.Reason);
            break;
        case COMMAND_SET_LOW:
            TaskCommand_ReplyConfig(Parsed.Id, ThermalConfig_SetLow(Param->Config, Parsed.Value));
            break;
        case COMMAND_SET_HIGH:
            TaskCommand_ReplyConfig(Parsed.Id, ThermalConfig_SetHigh(Param->Config, Parsed.Value));
            break;
        case COMMAND_SET_SIM_CH:
            TaskCommand_ReplyConfig(Parsed.Id, ThermalConfig_SetSimInput(Param->Config,
                                                                         Parsed.Channel,
                                                                         Parsed.Value));
            break;
        case COMMAND_STRESS:
            TaskCommand_ReplyConfig(Parsed.Id, ThermalConfig_SetStress(Param->Config,
                                                                       (uint32)Parsed.Value));
            break;
        case COMMAND_INJECT_FAULT:
            /* The RX ISR already raised the alarm; this only confirms it. */
            TaskCommand_Ack(Command_Name(Parsed.Id));
            break;
        case COMMAND_CLEAR_FAULT:
            /* The Alarm task owns the alarm state: ask it to clear. */
            (void)xTaskNotify(App_GetAlarmTask(), ALARM_NOTIFY_CLEAR, eSetBits);
            TaskCommand_Ack(Command_Name(Parsed.Id));
            break;
        case COMMAND_GET_CFG:
            TaskCommand_GetConfig(Param);
            break;
        case COMMAND_STATS:
            TaskCommand_Stats(Param);
            break;
        case COMMAND_STATS_RESET:
            ReleaseMon_RequestReset(Param->AcqRelease);
            ReleaseMon_RequestReset(Param->CtrlRelease);
            TaskAlarm_RequestStatsReset();
            CpuLoad_RequestPeakReset();
            TaskCommand_Ack(Command_Name(Parsed.Id));
            break;
        default:
            TaskCommand_Nack(COMMAND_REASON_UNKNOWN_CMD);
            break;
    }
}

/* Command task. Priority 1. Trigger: a line in the command queue (from the
 * USART1 RX ISR). Reads: the line, ThermalConfig, statistics for STATS.
 * Writes: ThermalConfig (validated), reset requests, the CLEAR notification
 * to Alarm, and the replies. */
static void TaskCommand_Run(void *Parameter)
{
    const TaskCommand_ParamType *Param = (const TaskCommand_ParamType *)Parameter;
    LineAsm_LineType Line;

    for (;;) {
        Comms_ReceiveLine(&Line);
        TaskCommand_Handle(Param, &Line);
    }
}

/* =============================================================================
 * SECTION 9: DISPLAY TASK
 * What:  builds the two LCD lines and writes them one byte per tick.
 * Why:   FR5 (LCD refresh no faster than every 250 ms) without long
 *        busy-waits.
 * Owner: Display task; it owns the LcdWriter instance.
 * ============================================================================= */

/* >= 1 full tick between two LCD bytes: vTaskDelay(2) blocks at least one
 * whole 1 ms tick period (vTaskDelay(1) can return microseconds later if it
 * is called just before a tick), and the HD44780 needs >= 37 us per byte. */
#define DISPLAY_STEP_TICKS 2U

static void TaskDisplay_DelayMs(uint32 Milliseconds)
{
    /* +1 tick: vTaskDelay(n) can return up to one tick early. */
    vTaskDelay(pdMS_TO_TICKS(Milliseconds) + 1U);
}

/* LcdWriter callback: one byte, no waiting (the >= 1 tick between steps covers
 * the HD44780 execution time). */
static void TaskDisplay_WriteLcdByte(uint8 Byte, boolean IsData)
{
    if (IsData == TRUE) {
        Lcd_WriteData(Byte);
    } else {
        Lcd_WriteCommand(Byte);
    }
}

/* Display task. Priority 1, every 250 ms (xTaskDelayUntil); the refresh
 * itself is 34 one-byte steps, one every >= 1 tick.
 * Reads:  the snapshot and the actuator status (copies).
 * Writes: the LCD through its LcdWriter. LCD init uses vTaskDelay waits. */
static void TaskDisplay_Run(void *Parameter)
{
    const TaskDisplay_ParamType *Param = (const TaskDisplay_ParamType *)Parameter;
    TickType_t LastWake;
    char Line1[TEXT_FMT_LCD_COLUMNS + 1U];
    char Line2[TEXT_FMT_LCD_COLUMNS + 1U];

    Lcd_Init(TaskDisplay_DelayMs);
    LastWake = xTaskGetTickCount();

    for (;;) {
        Thermal_SnapshotType Snapshot;
        Actuators_StatusType Status;

        SnapshotStore_Read(Param->Store, &Snapshot);
        Actuators_GetStatus(&Status);
        TextFmt_LcdLines(Line1, Line2,
                         Thermal_GetMode(Status.AlarmLatched, Status.SensorFault,
                                         Status.RelayRequest),
                         Status.Demand, &Snapshot);

        /* 34 bounded steps, each one byte, with a tick in between. */
        (void)LcdWriter_Begin(Param->Writer, Line1, Line2);
        while (LcdWriter_Step(Param->Writer) == TRUE) {
            vTaskDelay(DISPLAY_STEP_TICKS);
        }

        (void)xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(LCD_PERIOD_MS));
    }
}

/* =============================================================================
 * SECTION 10: STRESS TASK
 * What:  busy-burns STRESS % of every 10 ms (lab extra).
 * Why:   the injected load for QA3; this busy-wait is the load itself.
 * Owner: Stress task.
 * ============================================================================= */

/* Stress task. Priority 1, every 10 ms (xTaskDelayUntil).
 * Reads:  StressPercent (ThermalConfig copy).
 * Writes: nothing; it only consumes CPU time. */
static void TaskStress_Run(void *Parameter)
{
    const TaskStress_ParamType *Param = (const TaskStress_ParamType *)Parameter;
    TickType_t LastWake = xTaskGetTickCount();

    for (;;) {
        Thermal_ConfigType Config;

        (void)xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(STRESS_PERIOD_MS));
        ThermalConfig_Get(Param->Config, &Config);
        if (Config.StressPercent > 0U) {
            Dwt_DelayUs((uint32)Config.StressPercent * STRESS_PERIOD_MS * 10U); /* % of 10 ms */
        }
    }
}
