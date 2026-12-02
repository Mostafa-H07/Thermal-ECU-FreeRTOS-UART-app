/* Composition root: creates every opaque context, the queue and the tasks,
 * and wires them together. Nothing here is written after App_Init except by
 * the kernel (task handles are set once, before the scheduler starts). */
#include "App.h"
#include "Tasks.h"

#include "queue.h"

#include "Actuators.h"
#include "Comms.h"
#include "LineAsm.h"
#include "TextFmt.h"

#include "board.h"
#include "Dwt.h"
#include "Exti.h"
#include "Rcc.h"

/* Model parameters (same as the base). */
#define MODEL_INITIAL_TENTHS      200 /* 20.0 degC ambient at boot */
static const uint32 App_ModelTauMs[THERMAL_CHANNELS] = { 0U, 2000U, 4000U, 8000U };

#define ALARM_BEEPS               3U
#define ALARM_ON_MS               300U
#define ALARM_OFF_MS              200U

#define CMD_QUEUE_LENGTH          4U

/* NVIC: both ISRs call FromISR APIs, so their numerical priority must be
 * >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5). */
#define NVIC_PRIO_EXTI0           5U
#define NVIC_PRIO_USART1          6U

#define PRIO_ALARM                (tskIDLE_PRIORITY + 4U)
#define PRIO_ACQ                  (tskIDLE_PRIORITY + 3U)
#define PRIO_CTRL                 (tskIDLE_PRIORITY + 2U)
#define PRIO_LOW                  (tskIDLE_PRIORITY + 1U)

/* Stack sizes in words; see docs/Task3_Refactor.md for the worst-case
 * call-chain figures (>= 25 % free required by QA4). */
#define STACK_ALARM               160U
#define STACK_ACQ                 192U
#define STACK_CTRL                160U
#define STACK_TELEM               224U
#define STACK_CMD                 288U
#define STACK_LCD                 192U
#define STACK_STRESS              128U

#define APP_TASK_COUNT            7U
#define APP_TASK_ALARM            0U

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

TaskHandle_t App_GetAlarmTask(void)
{
    return App_TaskHandles[APP_TASK_ALARM];
}

static uint8 App_FreePercent(TaskHandle_t Task, uint32 StackWords)
{
    uint32 FreeWords = (Task != NULL) ? (uint32)uxTaskGetStackHighWaterMark(Task) : 0U;
    return (uint8)((FreeWords * 100U) / StackWords);
}

uint8 App_GetStackReport(const char *Names[], uint8 FreePercent[], uint8 Max)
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
