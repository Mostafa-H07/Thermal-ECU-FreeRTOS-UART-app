#ifndef THERMAL_CONFIG_H
#define THERMAL_CONFIG_H

#include "Std_Types.h"
#include "ThermalTypes.h"

/* FR6 configuration: thresholds, simulation inputs and stress level.
 * Opaque. Single writer: the Command task. Readers take a whole-struct copy
 * with ThermalConfig_Get. Every setter validates and applies inside one
 * critical section, so a rejected value changes nothing and readers never
 * see low >= high. */
typedef struct ThermalConfig ThermalConfig;

typedef enum {
    THERMAL_CONFIG_OK = 0,
    THERMAL_CONFIG_RANGE,     /* value outside its allowed range */
    THERMAL_CONFIG_ORDER,     /* would break low < high */
    THERMAL_CONFIG_CHANNEL    /* not a simulated channel (1..3) */
} ThermalConfig_ResultType;

/* Defaults: low 40.0, high 60.0, sim inputs 25.0 / 28.0 / 32.0, stress 0. */
ThermalConfig *ThermalConfig_Create(void);

void ThermalConfig_Get(const ThermalConfig *Config, Thermal_ConfigType *Copy);

ThermalConfig_ResultType ThermalConfig_SetLow(ThermalConfig *Config, sint32 Tenths);
ThermalConfig_ResultType ThermalConfig_SetHigh(ThermalConfig *Config, sint32 Tenths);
ThermalConfig_ResultType ThermalConfig_SetSimInput(ThermalConfig *Config, uint8 Channel,
                                                   sint32 Tenths);
ThermalConfig_ResultType ThermalConfig_SetStress(ThermalConfig *Config, uint32 Percent);

#endif
