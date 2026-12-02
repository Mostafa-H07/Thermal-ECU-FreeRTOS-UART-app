#ifndef THERMAL_TYPES_H
#define THERMAL_TYPES_H

#include "Std_Types.h"

/* Plain value types shared between components. Temperatures are sint16 in
 * 0.1 degC units. These are copied, never shared by pointer across tasks. */

#define THERMAL_CHANNELS          4U   /* ch0 = ADC, ch1..3 = models */
#define THERMAL_FIRST_SIM_CHANNEL 1U
#define THERMAL_NO_CHANNEL        0xFFU

#define THERMAL_THRESHOLD_MIN     0
#define THERMAL_THRESHOLD_MAX     1000
#define THERMAL_LOW_DEFAULT       400
#define THERMAL_HIGH_DEFAULT      600
#define THERMAL_SIM_MIN           (-400)
#define THERMAL_SIM_MAX           1250
#define THERMAL_STRESS_MAX        80U

/* FR2: one coherent snapshot. */
typedef struct {
    uint32 Sequence;                 /* 0 = nothing published yet */
    uint32 Timestamp;                /* tick count at publication */
    sint16 Temp[THERMAL_CHANNELS];   /* 0.1 degC; meaningful only if valid */
    uint8 ValidMask;                 /* bit n = channel n valid */
    uint8 MaxChannel;                /* THERMAL_NO_CHANNEL if none valid */
    sint16 MaxTemp;
} Thermal_SnapshotType;

/* FR6 configuration (copy). SimInput[0] is unused: channel 0 is the ADC. */
typedef struct {
    sint16 Low;
    sint16 High;
    sint16 SimInput[THERMAL_CHANNELS];
    uint8 StressPercent;
} Thermal_ConfigType;

typedef enum {
    THERMAL_MODE_NORMAL       = 'N',
    THERMAL_MODE_COOLING      = 'C',
    THERMAL_MODE_SENSOR_FAULT = 'F',
    THERMAL_MODE_ALARM        = 'A'
} Thermal_ModeType;

/* Priority: alarm latched > sensor fault (fail-safe) > cooling > normal. */
static inline Thermal_ModeType Thermal_GetMode(boolean AlarmLatched, boolean SensorFault,
                                               boolean RelayRequest)
{
    if (AlarmLatched == TRUE) {
        return THERMAL_MODE_ALARM;
    }
    if (SensorFault == TRUE) {
        return THERMAL_MODE_SENSOR_FAULT;
    }
    if (RelayRequest == TRUE) {
        return THERMAL_MODE_COOLING;
    }
    return THERMAL_MODE_NORMAL;
}

#endif
