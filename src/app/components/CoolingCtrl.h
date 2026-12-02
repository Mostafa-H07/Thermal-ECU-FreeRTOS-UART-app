#ifndef COOLING_CTRL_H
#define COOLING_CTRL_H

#include "Std_Types.h"
#include "ThermalTypes.h"

/* FR3 control law with relay hysteresis. Opaque; owned by the Control task.
 *  demand = clamp((Tmax - low) * 100 / (high - low), 0, 100), truncated;
 *  relay requested at Tmax >= low, released below low - 0.5 degC;
 *  fail-safe (100 %, relay on, sensor fault) when no snapshot was published,
 *  it is older than MaxAgeTicks (wrap-safe), or no channel is valid. */
typedef struct CoolingCtrl CoolingCtrl;

typedef struct {
    uint8 Demand;          /* 0..100 % */
    boolean RelayRequest;
    boolean SensorFault;
} CoolingCtrl_OutputType;

#define COOLING_CTRL_HYSTERESIS_TENTHS 5

CoolingCtrl *CoolingCtrl_Create(void);

void CoolingCtrl_Update(CoolingCtrl *Ctrl, const Thermal_SnapshotType *Snapshot,
                        uint32 NowTicks, uint32 MaxAgeTicks, sint16 Low, sint16 High,
                        CoolingCtrl_OutputType *Output);

#endif
