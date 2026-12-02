#ifndef THERMAL_MODEL_H
#define THERMAL_MODEL_H

#include "Std_Types.h"

/* Deterministic first-order lag T += (u - T) * dt / tau for one simulated
 * channel. Opaque; one instance per channel, each with its own tau.
 * State is 0.1 degC x 65536 fixed point so small differences keep moving. */
typedef struct ThermalModel ThermalModel;

/* NULL when the pool is exhausted. TauMs and DtMs must be > 0. */
ThermalModel *ThermalModel_Create(uint32 TauMs, uint32 DtMs, sint16 InitialTenths);

/* Advance one dt toward InputTenths; returns T rounded to 0.1 degC. */
sint16 ThermalModel_Step(ThermalModel *Model, sint16 InputTenths);

#endif
