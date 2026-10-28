#include "Rcc.h"
#include "board.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "Usart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum {
    /* Commands understood by the receive task and handled by the send task. */
    CMD_GET_STATUS,
    CMD_SET_PERIOD,
    CMD_INVALID
} CommandType_t;

typedef struct {
    CommandType_t type;
    uint32_t value;               /* Requested sampling period, when applicable. */
    const char *errorMessage;     /* Error response text for an invalid command. */
} CommandRequest_t;

/* The queue copies complete requests from the receiver to the sender. */
static QueueHandle_t commandQueue;

static void ReceiveTask(void *argument);
static void SendTask(void *argument);
static BaseType_t ParseCommand(char *line, CommandRequest_t *request);
static void HandleCommand(const CommandRequest_t *request, uint32_t *period);

int main(void)
{
    /* Select the board clock and prepare the FreeRTOS interrupt priorities. */
    Rcc_Init();
    SystemCoreClockUpdate();
    NVIC_SetPriorityGrouping(0U);
    Panda_DisableBuzzer();

    /* Configure the two status LEDs and the board's USART1 connection. */
    Rcc_Enable(RCC_GPIOA);
    Gpio_Init(PANDA_RED1_PORT, PANDA_RED1_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_RED2_PORT, PANDA_RED2_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Usart1_Init();

    Gpio_WritePin(PANDA_RED1_PORT, PANDA_RED1_PIN, LOW);
    Gpio_WritePin(PANDA_RED2_PORT, PANDA_RED2_PIN, LOW);

    /* Hold pending commands while the send task is transmitting or sampling. */
    commandQueue = xQueueCreate(5U, sizeof(CommandRequest_t));
    if (commandQueue == NULL) {
        taskDISABLE_INTERRUPTS();
        for (;;) {
        }
    }

    /* Receive has lower priority so the sender is not starved by polling RX. */
    if (xTaskCreate(ReceiveTask, "Receive", 256U, NULL,
                    tskIDLE_PRIORITY + 1U, NULL) != pdPASS
        || xTaskCreate(SendTask, "Send", 256U, NULL,
                       tskIDLE_PRIORITY + 2U, NULL) != pdPASS) {
        taskDISABLE_INTERRUPTS();
        for (;;) {
        }
    }

    vTaskStartScheduler();

    for (;;) {
    }
}

static void ReceiveTask(void *argument)
{
    /* Commands can arrive one byte at a time, so assemble complete lines first. */
    char rxBuffer[64];
    size_t rxLength = 0U;

    (void)argument;

    for (;;) {
        /* This driver waits for one byte; the task priority lets SendTask run. */
        const uint8_t receivedByte = Usart1_RecieveByte();

        if (receivedByte == '\r' || receivedByte == '\n') {
            if (rxLength > 0U) {
                CommandRequest_t request;

                /* Parse and queue the request by value; do not queue rxBuffer. */
                rxBuffer[rxLength] = '\0';
                if (ParseCommand(rxBuffer, &request) == pdPASS
                    && xQueueSend(commandQueue, &request, portMAX_DELAY) == pdPASS) {
                    if (request.type != CMD_INVALID) {
                        Gpio_TogglePin(PANDA_RED2_PORT, PANDA_RED2_PIN);
                    }
                }
                rxLength = 0U;
            }
        } else if (rxLength < sizeof(rxBuffer) - 1U) {
            rxBuffer[rxLength++] = (char)receivedByte;
        } else {
            /* Discard an overlong line and wait for the next command terminator. */
            rxLength = 0U;
        }
    }
}

static BaseType_t ParseCommand(char *line, CommandRequest_t *request)
{
    char *end;
    unsigned long period;

    /* GET_STATUS has no arguments. */
    if (strcmp(line, "GET_STATUS") == 0) {
        request->type = CMD_GET_STATUS;
        request->value = 0U;
        request->errorMessage = NULL;
        return pdPASS;
    }

    /* SET_PERIOD accepts an integer in the inclusive 100..5000 ms range. */
    if (strncmp(line, "SET_PERIOD ", 11U) == 0) {
        if (line[11] == '\0') {
            request->type = CMD_INVALID;
            request->errorMessage = "ERR INVALID_PERIOD";
            return pdPASS;
        }

        period = strtoul(&line[11], &end, 10);
        if (*end == '\0' && period >= 100UL && period <= 5000UL) {
            request->type = CMD_SET_PERIOD;
            request->value = (uint32_t)period;
            request->errorMessage = NULL;
            return pdPASS;
        }

        request->type = CMD_INVALID;
        request->errorMessage = "ERR INVALID_PERIOD";
        return pdPASS;
    }

    request->type = CMD_INVALID;
    request->errorMessage = "ERR UNKNOWN_CMD";
    return pdPASS;
}

static void SendTask(void *argument)
{
    /* The sender owns the period and sequence so updates are serialized. */
    uint32_t currentPeriod = 1000U;
    uint32_t sequence = 1U;
    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t lastSampleTime = lastWakeTime;
    char txBuffer[64];

    (void)argument;

    for (;;) {
        CommandRequest_t request;
        TickType_t now = xTaskGetTickCount();

        /* Replies are handled immediately, without waiting for the next sample. */
        while (xQueueReceive(commandQueue, &request, 0U) == pdTRUE) {
            HandleCommand(&request, &currentPeriod);
        }

        /* Generate one complete, non-interleaved sample line per interval. */
        if ((now - lastSampleTime) >= pdMS_TO_TICKS(currentPeriod)) {
            (void)snprintf(txBuffer, sizeof(txBuffer), "SAMPLE %lu %lu\r\n",
                           (unsigned long)sequence,
                           (unsigned long)(sequence % 100U));
            Usart1_TransmitString(txBuffer);
            Gpio_TogglePin(PANDA_RED1_PORT, PANDA_RED1_PIN);
            ++sequence;
            lastSampleTime = now;
        }

        /* Keep the sender periodic while allowing queued commands to be serviced. */
        xTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1U));
    }
}

static void HandleCommand(const CommandRequest_t *request, uint32_t *period)
{
    char txBuffer[64];

    /* Only this task writes to USART, so outgoing lines cannot interleave. */
    if (request->type == CMD_GET_STATUS) {
        Usart1_TransmitString("STATUS RUNNING\r\n");
    } else if (request->type == CMD_SET_PERIOD) {
        *period = request->value;
        Usart1_TransmitString("ACK SET_PERIOD\r\n");
    } else {
        (void)snprintf(txBuffer, sizeof(txBuffer), "%s\r\n",
                       request->errorMessage);
        Usart1_TransmitString(txBuffer);
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *taskName)
{
    (void)task;
    (void)taskName;
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}
