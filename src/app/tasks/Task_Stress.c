/* Stress (priority 1, 10 ms, lab extra): busy-burns STRESS % of each period.
 * This busy wait is the injected load itself (QA3 stress scenario). */
#include "Tasks.h"

#include "Dwt.h"

void TaskStress_Run(void *Parameter)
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
