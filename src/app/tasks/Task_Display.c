/* Display (priority 1, 250 ms): FR5 LCD. One byte per step via LcdWriter. */
#include "Tasks.h"

#include "Actuators.h"
#include "Lcd.h"
#include "TextFmt.h"

/* >= 1 full tick between two LCD bytes: vTaskDelay(2) blocks at least one
 * whole 1 ms tick period (vTaskDelay(1) can return microseconds later if it
 * is called just before a tick), and the HD44780 needs >= 37 us per byte. */
#define DISPLAY_STEP_TICKS 2U

static void TaskDisplay_DelayMs(uint32 Milliseconds)
{
    /* +1 tick: vTaskDelay(n) can return up to one tick early. */
    vTaskDelay(pdMS_TO_TICKS(Milliseconds) + 1U);
}

/* LcdWriter callback: one byte, no waiting (Lcd.h). */
void TaskDisplay_WriteLcdByte(uint8 Byte, boolean IsData)
{
    if (IsData == TRUE) {
        Lcd_WriteData(Byte);
    } else {
        Lcd_WriteCommand(Byte);
    }
}

void TaskDisplay_Run(void *Parameter)
{
    const TaskDisplay_ParamType *Param = (const TaskDisplay_ParamType *)Parameter;
    TickType_t LastWake;
    char Line1[TEXT_FMT_LCD_COLUMNS + 1U];
    char Line2[TEXT_FMT_LCD_COLUMNS + 1U];

    Lcd_Init(TaskDisplay_DelayMs);
    LastWake = xTaskGetTickCount();

    for (;;) {
        Thermal_SnapshotType Snapshot;
        Actuators_StatusType Status;

        SnapshotStore_Read(Param->Store, &Snapshot);
        Actuators_GetStatus(&Status);
        TextFmt_LcdLines(Line1, Line2,
                         Thermal_GetMode(Status.AlarmLatched, Status.SensorFault,
                                         Status.RelayRequest),
                         Status.Demand, &Snapshot);

        /* 34 bounded steps, each one byte, with a tick in between. */
        (void)LcdWriter_Begin(Param->Writer, Line1, Line2);
        while (LcdWriter_Step(Param->Writer) == TRUE) {
            vTaskDelay(DISPLAY_STEP_TICKS);
        }

        (void)xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(LCD_PERIOD_MS));
    }
}
