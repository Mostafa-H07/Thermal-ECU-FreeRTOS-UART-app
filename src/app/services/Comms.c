#include "Comms.h"
#include "Command.h"
#include "Usart.h"
#include "task.h"

#define COMMS_REPLY_RETRY_MS  10U
#define COMMS_REPLY_RETRIES   50U

static QueueHandle_t Comms_Queue;
static LineAsm *Comms_Assembler;           /* used by the USART1 ISR only */
static Comms_UrgentFnType Comms_Urgent;

/* One writer each. */
static volatile uint32 Comms_IsrFaults;    /* USART1 ISR */
static volatile uint32 Comms_TelemetryDrops; /* Telemetry task */
static volatile uint32 Comms_ReplyDrops;   /* Command task */

/* USART1 RX byte (ISR context, priority 6). */
static void Comms_RxCallback(uint8 Byte, uint8 HasError)
{
    BaseType_t Woken = pdFALSE;
    LineAsm_LineType Line;
    uint8 Status = LineAsm_PushByte(Comms_Assembler, Byte, HasError, &Line);

    if (Status == LINE_ASM_NONE) {
        return;
    }

    /* FR4 urgent path: recognise INJECT_FAULT here, not in the command task. */
    if (Status == LINE_ASM_OK && Command_IsInjectFault(Line.Text) == TRUE
            && Comms_Urgent != NULL) {
        Comms_Urgent(&Woken);
    }
    if (Status != LINE_ASM_OK) {
        ++Comms_IsrFaults;
    }
    if (xQueueSendFromISR(Comms_Queue, &Line, &Woken) != pdPASS) {
        ++Comms_IsrFaults;
    }
    portYIELD_FROM_ISR(Woken);
}

void Comms_Init(QueueHandle_t LineQueue, LineAsm *Assembler, Comms_UrgentFnType UrgentFromIsr)
{
    Comms_Queue = LineQueue;
    Comms_Assembler = Assembler;
    Comms_Urgent = UrgentFromIsr;
    Usart1_EnableRxInterrupt(Comms_RxCallback);
}

void Comms_ReceiveLine(LineAsm_LineType *Line)
{
    while (xQueueReceive(Comms_Queue, Line, portMAX_DELAY) != pdTRUE) {
    }
}

void Comms_SendReply(const TextFmt_BufType *Text)
{
    uint8 Tries = 0U;

    while (Usart1_WriteBuffered((const uint8 *)Text->Buf, Text->Len, 0U) != OK) {
        if (++Tries > COMMS_REPLY_RETRIES) {
            ++Comms_ReplyDrops;
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(COMMS_REPLY_RETRY_MS));
    }
}

void Comms_SendTelemetry(const TextFmt_BufType *Text)
{
    if (Usart1_WriteBuffered((const uint8 *)Text->Buf, Text->Len, COMMS_REPLY_RESERVE) != OK) {
        ++Comms_TelemetryDrops;
    }
}

void Comms_SendRaw(const TextFmt_BufType *Text)
{
    (void)Usart1_WriteBuffered((const uint8 *)Text->Buf, Text->Len, 0U);
}

uint32 Comms_GetFaultCount(void)
{
    return Comms_IsrFaults + Comms_TelemetryDrops + Comms_ReplyDrops;
}

uint32 Comms_GetTelemetryDrops(void)
{
    return Comms_TelemetryDrops;
}
