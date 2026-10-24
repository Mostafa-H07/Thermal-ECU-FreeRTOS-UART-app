#include "Rcc.h"
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Usart.h"

static void Red1BlinkTask(void *argument);

static void Red2BlinkTask(void *argument);


int main(void) {
    Rcc_Init();
    SystemCoreClockUpdate();
    /* All implemented priority bits are used for preemption. */
    NVIC_SetPriorityGrouping(0U);
    Panda_DisableBuzzer();

    Rcc_Enable(RCC_GPIOA);
    Gpio_Init(PANDA_RED1_PORT, PANDA_RED1_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_RED2_PORT, PANDA_RED2_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Usart1_Init();

    Gpio_WritePin(PANDA_RED1_PORT, PANDA_RED1_PIN, LOW);
    Gpio_WritePin(PANDA_RED2_PORT, PANDA_RED2_PIN, LOW);


    /* Stack depth is in words: 256 words = 1024 bytes on Cortex-M3. */
    BaseType_t status1 = xTaskCreate(Red1BlinkTask, "Red1Blink", 256U,
                                     NULL, tskIDLE_PRIORITY + 1U, NULL);
    BaseType_t status2 = xTaskCreate(Red2BlinkTask, "Red2Blink", 256U,
                                     NULL, tskIDLE_PRIORITY + 2U, NULL);
    vTaskStartScheduler();

    for (;;) {
    }
}

static void Red1BlinkTask(void *argument) {
    // TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        Gpio_TogglePin(PANDA_RED1_PORT, PANDA_RED1_PIN);
        // DelayMs(1000);
        // vTaskDelay(1000);

        // /* Toggle every 500 ms: 500 ms on, 500 ms off. */
        // xTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(500U));
        // 
        // taskENTER_CRITICAL();
        // Usart1_TransmitString("LOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOWLOW\r\n");
        // taskEXIT_CRITICAL();
        // vTaskDelay(10);
    }
}

static void Red2BlinkTask(void *argument) {
    // TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        Gpio_TogglePin(PANDA_RED2_PORT, PANDA_RED2_PIN);
        // DelayMs(1000);
        // vTaskDelay(1000);

        // /* Toggle every 500 ms: 500 ms on, 500 ms off. */
        // xTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(500U));
        // taskENTER_CRITICAL();
        // Usart1_TransmitString("HighHighHighHighHighHighHighHighHighHighHighHighHighHighHighHighHighHighHighHighHighHigh\r\n");
        // taskEXIT_CRITICAL();
        // vTaskDelay(15);
    }
}

void vApplicationMallocFailedHook(void) {
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *taskName) {
}
