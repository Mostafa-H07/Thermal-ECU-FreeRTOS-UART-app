#ifndef ACTUATORS_H
#define ACTUATORS_H

#include "Std_Types.h"

/* Single owner of every actuator output: Relay 1, PWM LED, buzzer, fault LED
 * and the probe pins. Relay 1 = control request OR alarm latched, decided in
 * one place under a critical section. Task context only.
 *   control fields: written by the Control task (Actuators_SetControl)
 *   alarm latch:    written by the Alarm task (AlarmAssert / AlarmRelease) */

typedef struct {
    uint8 Demand;
    boolean RelayRequest;
    boolean SensorFault;
    boolean AlarmLatched;
} Actuators_StatusType;

/* Control task: PWM duty = Demand * 10 permille, relay request, fault flag. */
void Actuators_SetControl(uint8 Demand, boolean RelayRequest, boolean SensorFault);

/* Alarm task: latch the alarm, relay ON, buzzer ON, fault LED ON. */
void Actuators_AlarmAssert(void);
/* Alarm task: release the latch, buzzer OFF, fault LED OFF, relay re-arbitrated. */
void Actuators_AlarmRelease(void);
void Actuators_SetBuzzer(boolean On);

void Actuators_ToggleControlProbe(void);   /* PB6 */
void Actuators_SetAlarmProbe(boolean On);  /* PB7 */

/* Coherent copy for Telemetry and Display. */
void Actuators_GetStatus(Actuators_StatusType *Status);

/* Fatal hooks (interrupts already disabled): relay ON, buzzer OFF, LED ON. */
void Actuators_FailSafe(void);

#endif
