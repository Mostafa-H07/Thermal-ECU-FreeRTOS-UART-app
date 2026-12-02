/* Telemetry (priority 1, 100 ms): FR5. */
#include "Tasks.h"

#include "Actuators.h"
#include "Comms.h"
#include "CpuLoad.h"
#include "TextFmt.h"

void TaskTelemetry_Run(void *Parameter)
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
