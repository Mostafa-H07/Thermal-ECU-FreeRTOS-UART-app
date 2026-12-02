#include "ThermalConfig.h"
#include "Platform.h"

#ifndef THERMAL_CONFIG_POOL_SIZE
#define THERMAL_CONFIG_POOL_SIZE 1U
#endif

struct ThermalConfig {
    Thermal_ConfigType Data;
    boolean InUse;
};

static ThermalConfig ThermalConfig_Pool[THERMAL_CONFIG_POOL_SIZE];

ThermalConfig *ThermalConfig_Create(void)
{
    ThermalConfig *Result = NULL;
    uint32 Index;

    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < THERMAL_CONFIG_POOL_SIZE; ++Index) {
        if (ThermalConfig_Pool[Index].InUse == FALSE) {
            ThermalConfig_Pool[Index].InUse = TRUE;
            Result = &ThermalConfig_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->Data.Low = THERMAL_LOW_DEFAULT;
        Result->Data.High = THERMAL_HIGH_DEFAULT;
        Result->Data.SimInput[0] = 0;
        Result->Data.SimInput[1] = 250;
        Result->Data.SimInput[2] = 280;
        Result->Data.SimInput[3] = 320;
        Result->Data.StressPercent = 0U;
    }
    return Result;
}

void ThermalConfig_Get(const ThermalConfig *Config, Thermal_ConfigType *Copy)
{
    PLATFORM_ASSERT(Config != NULL && Copy != NULL);
    PLATFORM_CRITICAL_ENTER();
    *Copy = Config->Data;
    PLATFORM_CRITICAL_EXIT();
}

ThermalConfig_ResultType ThermalConfig_SetLow(ThermalConfig *Config, sint32 Tenths)
{
    ThermalConfig_ResultType Result = THERMAL_CONFIG_ORDER;

    PLATFORM_ASSERT(Config != NULL);
    if (Tenths < THERMAL_THRESHOLD_MIN || Tenths > THERMAL_THRESHOLD_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    /* Compare with the other threshold and apply in one step. */
    PLATFORM_CRITICAL_ENTER();
    if (Tenths < Config->Data.High) {
        Config->Data.Low = (sint16)Tenths;
        Result = THERMAL_CONFIG_OK;
    }
    PLATFORM_CRITICAL_EXIT();
    return Result;
}

ThermalConfig_ResultType ThermalConfig_SetHigh(ThermalConfig *Config, sint32 Tenths)
{
    ThermalConfig_ResultType Result = THERMAL_CONFIG_ORDER;

    PLATFORM_ASSERT(Config != NULL);
    if (Tenths < THERMAL_THRESHOLD_MIN || Tenths > THERMAL_THRESHOLD_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    PLATFORM_CRITICAL_ENTER();
    if (Tenths > Config->Data.Low) {
        Config->Data.High = (sint16)Tenths;
        Result = THERMAL_CONFIG_OK;
    }
    PLATFORM_CRITICAL_EXIT();
    return Result;
}

ThermalConfig_ResultType ThermalConfig_SetSimInput(ThermalConfig *Config, uint8 Channel,
                                                   sint32 Tenths)
{
    PLATFORM_ASSERT(Config != NULL);
    if (Channel < THERMAL_FIRST_SIM_CHANNEL || Channel >= THERMAL_CHANNELS) {
        return THERMAL_CONFIG_CHANNEL;
    }
    if (Tenths < THERMAL_SIM_MIN || Tenths > THERMAL_SIM_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    PLATFORM_CRITICAL_ENTER();
    Config->Data.SimInput[Channel] = (sint16)Tenths;
    PLATFORM_CRITICAL_EXIT();
    return THERMAL_CONFIG_OK;
}

ThermalConfig_ResultType ThermalConfig_SetStress(ThermalConfig *Config, uint32 Percent)
{
    PLATFORM_ASSERT(Config != NULL);
    if (Percent > THERMAL_STRESS_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    PLATFORM_CRITICAL_ENTER();
    Config->Data.StressPercent = (uint8)Percent;
    PLATFORM_CRITICAL_EXIT();
    return THERMAL_CONFIG_OK;
}
