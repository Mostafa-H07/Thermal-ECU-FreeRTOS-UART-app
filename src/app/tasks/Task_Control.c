/* Control (priority 2, 50 ms): FR3. */
#include "Tasks.h"

#include "Actuators.h"
#include "Dwt.h"

void TaskControl_Run(void *Parameter)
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
