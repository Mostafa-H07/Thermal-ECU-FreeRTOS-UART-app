#include "CoolingCtrl.h"
#include "Platform.h"
#include "TimeUtil.h"

#ifndef COOLING_CTRL_POOL_SIZE
#define COOLING_CTRL_POOL_SIZE 1U
#endif

struct CoolingCtrl {
    boolean RelayRequest; /* hysteresis memory */
    boolean InUse;
};

static CoolingCtrl CoolingCtrl_Pool[COOLING_CTRL_POOL_SIZE];

CoolingCtrl *CoolingCtrl_Create(void)
{
    CoolingCtrl *Result = NULL;
    uint32 Index;

    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < COOLING_CTRL_POOL_SIZE; ++Index) {
        if (CoolingCtrl_Pool[Index].InUse == FALSE) {
            CoolingCtrl_Pool[Index].InUse = TRUE;
            Result = &CoolingCtrl_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->RelayRequest = FALSE;
    }
    return Result;
}

void CoolingCtrl_Update(CoolingCtrl *Ctrl, const Thermal_SnapshotType *Snapshot,
                        uint32 NowTicks, uint32 MaxAgeTicks, sint16 Low, sint16 High,
                        CoolingCtrl_OutputType *Output)
{
    PLATFORM_ASSERT(Ctrl != NULL && Snapshot != NULL && Output != NULL);

    /* Wrap-safe age: unsigned tick difference. */
    if (Snapshot->Sequence == 0U
            || Time_Elapsed(NowTicks, Snapshot->Timestamp) > MaxAgeTicks
            || Snapshot->MaxChannel == THERMAL_NO_CHANNEL) {
        /* Fail-safe: no valid or fresh data -> full cooling. */
        Output->Demand = 100U;
        Ctrl->RelayRequest = TRUE;
        Output->SensorFault = TRUE;
    } else {
        sint32 Tmax = Snapshot->MaxTemp;

        Output->SensorFault = FALSE;
        if (Tmax <= Low) {
            Output->Demand = 0U;
        } else if (Tmax >= High) {
            Output->Demand = 100U;
        } else {
            Output->Demand = (uint8)(((Tmax - Low) * 100) / ((sint32)High - Low));
        }

        /* Hysteresis: ON at >= low, OFF below low - 0.5 degC, else keep. */
        if (Tmax >= Low) {
            Ctrl->RelayRequest = TRUE;
        } else if (Tmax < (sint32)Low - COOLING_CTRL_HYSTERESIS_TENTHS) {
            Ctrl->RelayRequest = FALSE;
        }
    }
    Output->RelayRequest = Ctrl->RelayRequest;
}
