/* Acquisition (priority 3, 10 ms): FR1 + FR2. */
#include "Tasks.h"

#include "Adc.h"
#include "board.h"
#include "Dwt.h"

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

void TaskAcq_Run(void *Parameter)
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

uint32 TaskAcq_GetSensorFaults(void)
{
    return TaskAcq_SensorFaults;
}

uint32 TaskAcq_GetAdcErrors(void)
{
    return TaskAcq_AdcErrors;
}
