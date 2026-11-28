/* Task 3 Thermal ECU - BASE version. Application code is in thermal_app.c;
 * timing instrumentation is in thermal_stats.c. */
#include "Rcc.h"
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Adc.h"
#include "Dwt.h"
#include "Lcd.h"
#include "Pwm.h"
#include "Usart.h"
#include "thermal_app.h"

int main(void)
{
    uint8 AdcStatus;

    /* 72 MHz from HSE x 9; FreeRTOS derives SysTick from SystemCoreClock. */
    Rcc_Init();
    SystemCoreClock = Rcc_GetSysClockHz();
    NVIC_SetPriorityGrouping(0U); /* all priority bits pre-emptive (FreeRTOS) */
    Dwt_Init();

    /* Board: release PB4 with the buzzer low, then every output safe-low. */
    Panda_DisableBuzzer();
    Panda_InitThermalIo();
    Lcd_InitPins();

    /* Drivers. The LCD controller itself is initialised by the display task,
     * which can block with vTaskDelay during the long power-up waits. */
    Usart1_Init();
    Pwm_Init();
    AdcStatus = Adc_Init();

    /* Queue, tasks, EXTI0 and USART1 interrupts. */
    ThermalApp_Init();
    ThermalApp_SendBanner(AdcStatus);

    vTaskStartScheduler();

    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    ThermalApp_FailSafeOutputs();
    for (;;) {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *taskName)
{
    (void)task;
    (void)taskName;
    taskDISABLE_INTERRUPTS();
    ThermalApp_FailSafeOutputs();
    for (;;) {
    }
}
