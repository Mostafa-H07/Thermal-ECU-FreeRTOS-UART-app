#include "ThermalModel.h"
#include "Platform.h"

#ifndef THERMAL_MODEL_POOL_SIZE
#define THERMAL_MODEL_POOL_SIZE 3U /* simulated channels 1..3 */
#endif

#define THERMAL_MODEL_ONE 65536L

struct ThermalModel {
    sint32 State;  /* 0.1 degC * 65536 */
    uint32 TauMs;
    uint32 DtMs;
    boolean InUse;
};

static ThermalModel ThermalModel_Pool[THERMAL_MODEL_POOL_SIZE];

ThermalModel *ThermalModel_Create(uint32 TauMs, uint32 DtMs, sint16 InitialTenths)
{
    ThermalModel *Result = NULL;
    uint32 Index;

    PLATFORM_ASSERT(TauMs > 0U && DtMs > 0U);
    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < THERMAL_MODEL_POOL_SIZE; ++Index) {
        if (ThermalModel_Pool[Index].InUse == FALSE) {
            ThermalModel_Pool[Index].InUse = TRUE;
            Result = &ThermalModel_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->State = (sint32)InitialTenths * THERMAL_MODEL_ONE;
        Result->TauMs = TauMs;
        Result->DtMs = DtMs;
    }
    return Result;
}

sint16 ThermalModel_Step(ThermalModel *Model, sint16 InputTenths)
{
    sint32 Input;
    sint64 Delta;
    sint32 State;

    PLATFORM_ASSERT(Model != NULL);
    Input = (sint32)InputTenths * THERMAL_MODEL_ONE;
    Delta = ((sint64)Input - Model->State) * (sint64)Model->DtMs;
    Model->State += (sint32)(Delta / (sint64)Model->TauMs);

    /* Round to the nearest tenth. */
    State = Model->State;
    return (sint16)((State >= 0) ? ((State + THERMAL_MODEL_ONE / 2) / THERMAL_MODEL_ONE)
                                 : ((State - THERMAL_MODEL_ONE / 2) / THERMAL_MODEL_ONE));
}
