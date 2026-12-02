#include "Actuators.h"

#include "FreeRTOS.h"
#include "task.h"

#include "board.h"
#include "Gpio.h"
#include "Pwm.h"

static Actuators_StatusType Actuators_Status;

/* Caller holds the critical section. */
static void Actuators_ApplyRelayLocked(void)
{
    Gpio_WritePin(PANDA_RELAY1_PORT, PANDA_RELAY1_PIN,
                  (Actuators_Status.RelayRequest == TRUE || Actuators_Status.AlarmLatched == TRUE)
                      ? HIGH : LOW);
}

void Actuators_SetControl(uint8 Demand, boolean RelayRequest, boolean SensorFault)
{
    Pwm_SetDutyPermille((uint16)(Demand * 10U));

    taskENTER_CRITICAL();
    Actuators_Status.Demand = Demand;
    Actuators_Status.RelayRequest = RelayRequest;
    Actuators_Status.SensorFault = SensorFault;
    Actuators_ApplyRelayLocked();
    taskEXIT_CRITICAL();
}

void Actuators_AlarmAssert(void)
{
    /* FR4 order: relay, buzzer, fault LED. */
    taskENTER_CRITICAL();
    Actuators_Status.AlarmLatched = TRUE;
    Actuators_ApplyRelayLocked();
    taskEXIT_CRITICAL();
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, HIGH);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, HIGH);
}

void Actuators_AlarmRelease(void)
{
    taskENTER_CRITICAL();
    Actuators_Status.AlarmLatched = FALSE;
    Actuators_ApplyRelayLocked();
    taskEXIT_CRITICAL();
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, LOW);
}

void Actuators_SetBuzzer(boolean On)
{
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, (On == TRUE) ? HIGH : LOW);
}

void Actuators_ToggleControlProbe(void)
{
    Gpio_TogglePin(PANDA_PROBE_CTRL_PORT, PANDA_PROBE_CTRL_PIN);
}

void Actuators_SetAlarmProbe(boolean On)
{
    Gpio_WritePin(PANDA_PROBE_ALARM_PORT, PANDA_PROBE_ALARM_PIN, (On == TRUE) ? HIGH : LOW);
}

void Actuators_GetStatus(Actuators_StatusType *Status)
{
    taskENTER_CRITICAL();
    *Status = Actuators_Status;
    taskEXIT_CRITICAL();
}

void Actuators_FailSafe(void)
{
    Gpio_WritePin(PANDA_RELAY1_PORT, PANDA_RELAY1_PIN, HIGH);
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, HIGH);
}
