/* Command (priority 1, event driven): FR6 plus the lab extras. */
#include "Tasks.h"

#include "App.h"
#include "Command.h"
#include "Comms.h"
#include "CpuLoad.h"
#include "Rcc.h"
#include "TextFmt.h"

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

void TaskCommand_Run(void *Parameter)
{
    const TaskCommand_ParamType *Param = (const TaskCommand_ParamType *)Parameter;
    LineAsm_LineType Line;

    for (;;) {
        Comms_ReceiveLine(&Line);
        TaskCommand_Handle(Param, &Line);
    }
}
