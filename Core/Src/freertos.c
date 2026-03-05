#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include "flight_controller.h"
#include "remote_control.h"

QueueHandle_t rcQueueHandle;

static TaskHandle_t statusTaskHandle;

static void StartStatusTask(void *argument);

void MX_FREERTOS_Init(void)
{
    rcQueueHandle = xQueueCreate(1, sizeof(RCData_t));

    if (rcQueueHandle == NULL)
        Error_Handler();

    BaseType_t result = xTaskCreate(StartStatusTask, "statusTask",
                                    512, NULL, tskIDLE_PRIORITY + 1,
                                    &statusTaskHandle);

    if (result != pdPASS)
        Error_Handler();
}

static void StartStatusTask(void *argument)
{
    (void)argument;

    Flight_Init();

    TickType_t       xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency    = pdMS_TO_TICKS(LOOP_TIME_MS);

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        Flight_Update();
    }
}
