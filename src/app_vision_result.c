#include <stddef.h>

#include "app_vision_result.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#define VISION_RESULT_QUEUE_LENGTH 1U

/*
 * Una cola para cada consumidor:
 *
 * - telemetry_queue: se conserva por compatibilidad.
 * - reference_queue: usada por TaskReference.
 */
static QueueHandle_t telemetry_queue = NULL;
static QueueHandle_t reference_queue = NULL;

esp_err_t app_vision_result_init(void)
{
    if ((telemetry_queue != NULL) &&
        (reference_queue != NULL))
    {
        return ESP_OK;
    }

    telemetry_queue = xQueueCreate(
        VISION_RESULT_QUEUE_LENGTH,
        sizeof(app_vision_result_t)
    );

    if (telemetry_queue == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    reference_queue = xQueueCreate(
        VISION_RESULT_QUEUE_LENGTH,
        sizeof(app_vision_result_t)
    );

    if (reference_queue == NULL)
    {
        vQueueDelete(telemetry_queue);
        telemetry_queue = NULL;

        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

esp_err_t app_vision_result_publish(
    const app_vision_result_t *result)
{
    if (result == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if ((telemetry_queue == NULL) ||
        (reference_queue == NULL))
    {
        return ESP_ERR_INVALID_STATE;
    }

    const BaseType_t telemetry_status =
        xQueueOverwrite(
            telemetry_queue,
            result
        );

    const BaseType_t reference_status =
        xQueueOverwrite(
            reference_queue,
            result
        );

    if ((telemetry_status != pdPASS) ||
        (reference_status != pdPASS))
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t app_vision_result_receive(
    app_vision_result_t *result,
    uint32_t timeout_ms)
{
    if (result == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (telemetry_queue == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    const BaseType_t status =
        xQueueReceive(
            telemetry_queue,
            result,
            pdMS_TO_TICKS(timeout_ms)
        );

    if (status != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

esp_err_t app_vision_result_receive_reference(
    app_vision_result_t *result,
    uint32_t timeout_ms)
{
    if (result == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (reference_queue == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    const BaseType_t status =
        xQueueReceive(
            reference_queue,
            result,
            pdMS_TO_TICKS(timeout_ms)
        );

    if (status != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

/*
 * La tarea se conserva para no modificar todavía main.c
 * ni app_vision_result.h.
 *
 * Consume los mensajes de telemetría sin imprimirlos.
 */
void app_telemetry_task(void *pvParameters)
{
    (void)pvParameters;

    while (true)
    {
        app_vision_result_t result;

        const esp_err_t status =
            app_vision_result_receive(
                &result,
                portMAX_DELAY
            );

        if (status != ESP_OK)
        {
            vTaskDelay(
                pdMS_TO_TICKS(100U)
            );
        }
    }
}