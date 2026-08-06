#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

#include "app_reference.h"
#include "app_vision_result.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#define REFERENCE_STABLE_SAMPLES       5U
#define REFERENCE_TOLERANCE_DEG        2
#define REFERENCE_MIN_CHANGE_DEG       1
#define VISION_WATCHDOG_TIMEOUT_MS     4000U
#define SAFETY_REFERENCE_DEG           0
#define REFERENCE_RECEIVE_TIMEOUT_MS   100U
#define REFERENCE_STATUS_MUTEX_MS      5U

typedef struct
{
    int32_t candidate_sum;
    int16_t candidate_angle;
    uint8_t stable_count;
    int16_t last_reference;
    bool has_reference;
    TickType_t last_valid_detection_tick;
    bool vision_fault;
} reference_filter_t;

static QueueHandle_t control_reference_queue = NULL;
static SemaphoreHandle_t reference_status_mutex = NULL;

static app_reference_status_t reference_status =
{
    .camera_angle_deg = 0.0f,
    .reference_deg = SAFETY_REFERENCE_DEG,
    .vision_valid = false,
    .vision_fault = false,
    .initialized = false,
    .source_frame = 0U
};

static esp_err_t reference_status_lock(void)
{
    if (reference_status_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(
            reference_status_mutex,
            pdMS_TO_TICKS(REFERENCE_STATUS_MUTEX_MS)) != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

static void reference_status_unlock(void)
{
    if (reference_status_mutex != NULL)
    {
        xSemaphoreGive(reference_status_mutex);
    }
}

static void reference_status_set_vision_result(
    const app_vision_result_t *result,
    bool valid_detection)
{
    if (result == NULL)
    {
        return;
    }

    if (reference_status_lock() != ESP_OK)
    {
        return;
    }

    reference_status.initialized = true;
    reference_status.source_frame = result->frame_number;
    reference_status.vision_valid = valid_detection;

    if (valid_detection)
    {
        reference_status.camera_angle_deg = result->angle_deg;
    }

    reference_status_unlock();
}

static void reference_status_set_reference(
    int16_t reference_deg,
    bool vision_fault,
    uint32_t source_frame)
{
    if (reference_status_lock() != ESP_OK)
    {
        return;
    }

    reference_status.reference_deg = reference_deg;
    reference_status.vision_fault = vision_fault;
    reference_status.source_frame = source_frame;

    reference_status_unlock();
}

static void reference_filter_reset_window(reference_filter_t *filter)
{
    if (filter == NULL)
    {
        return;
    }

    filter->candidate_sum = 0;
    filter->candidate_angle = 0;
    filter->stable_count = 0U;
}

static esp_err_t publish_control_reference(
    int16_t reference_deg,
    bool vision_fault,
    uint32_t source_frame)
{
    if (control_reference_queue == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    const app_control_reference_t reference =
    {
        .reference_deg = reference_deg,
        .command_valid = true,
        .vision_fault = vision_fault,
        .source_frame = source_frame
    };

    const BaseType_t status = xQueueOverwrite(
        control_reference_queue,
        &reference
    );

    if (status != pdPASS)
    {
        return ESP_FAIL;
    }

    reference_status_set_reference(
        reference_deg,
        vision_fault,
        source_frame
    );

    return ESP_OK;
}

static bool reference_process_angle(
    reference_filter_t *filter,
    float measured_angle,
    int16_t *validated_angle)
{
    if ((filter == NULL) ||
        (validated_angle == NULL))
    {
        return false;
    }

    const int16_t rounded_angle =
        (int16_t)lroundf(measured_angle);

    if (filter->stable_count == 0U)
    {
        filter->candidate_angle = rounded_angle;
        filter->candidate_sum = rounded_angle;
        filter->stable_count = 1U;

        return false;
    }

    const int difference = abs(
        (int)rounded_angle -
        (int)filter->candidate_angle
    );

    if (difference <= REFERENCE_TOLERANCE_DEG)
    {
        filter->candidate_sum += rounded_angle;
        filter->stable_count++;

        filter->candidate_angle =
            (int16_t)lroundf(
                (float)filter->candidate_sum /
                (float)filter->stable_count
            );
    }
    else
    {
        filter->candidate_angle = rounded_angle;
        filter->candidate_sum = rounded_angle;
        filter->stable_count = 1U;

        return false;
    }

    if (filter->stable_count < REFERENCE_STABLE_SAMPLES)
    {
        return false;
    }

    const int16_t new_reference =
        (int16_t)lroundf(
            (float)filter->candidate_sum /
            (float)filter->stable_count
        );

    reference_filter_reset_window(filter);

    if (!filter->has_reference)
    {
        filter->has_reference = true;
        filter->last_reference = new_reference;
        *validated_angle = new_reference;

        return true;
    }

    if (abs(
            (int)new_reference -
            (int)filter->last_reference) <
        REFERENCE_MIN_CHANGE_DEG)
    {
        return false;
    }

    filter->last_reference = new_reference;
    *validated_angle = new_reference;

    return true;
}

esp_err_t app_reference_init(void)
{
    if ((control_reference_queue != NULL) &&
        (reference_status_mutex != NULL))
    {
        return ESP_OK;
    }

    reference_status_mutex = xSemaphoreCreateMutex();

    if (reference_status_mutex == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    control_reference_queue = xQueueCreate(
        1U,
        sizeof(app_control_reference_t)
    );

    if (control_reference_queue == NULL)
    {
        vSemaphoreDelete(reference_status_mutex);
        reference_status_mutex = NULL;

        return ESP_ERR_NO_MEM;
    }

    reference_status.camera_angle_deg = 0.0f;
    reference_status.reference_deg = SAFETY_REFERENCE_DEG;
    reference_status.vision_valid = false;
    reference_status.vision_fault = false;
    reference_status.initialized = false;
    reference_status.source_frame = 0U;

    return ESP_OK;
}

esp_err_t app_reference_receive(
    app_control_reference_t *reference,
    uint32_t timeout_ms)
{
    if (reference == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (control_reference_queue == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    const BaseType_t status = xQueueReceive(
        control_reference_queue,
        reference,
        pdMS_TO_TICKS(timeout_ms)
    );

    if (status != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

esp_err_t app_reference_get_status(
    app_reference_status_t *status)
{
    if (status == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const esp_err_t lock_status = reference_status_lock();

    if (lock_status != ESP_OK)
    {
        return lock_status;
    }

    *status = reference_status;

    reference_status_unlock();

    return ESP_OK;
}

void app_reference_task(void *pvParameters)
{
    (void)pvParameters;

    reference_filter_t filter =
    {
        .candidate_sum = 0,
        .candidate_angle = 0,
        .stable_count = 0U,
        .last_reference = SAFETY_REFERENCE_DEG,
        .has_reference = false,
        .last_valid_detection_tick = xTaskGetTickCount(),
        .vision_fault = false
    };

    uint32_t last_frame = 0U;

    while (true)
    {
        app_vision_result_t result;

        const esp_err_t receive_status =
            app_vision_result_receive_reference(
                &result,
                REFERENCE_RECEIVE_TIMEOUT_MS
            );

        const TickType_t now = xTaskGetTickCount();

        if (receive_status == ESP_OK)
        {
            last_frame = result.frame_number;

            const bool valid_detection =
                (result.detected_objects == 2U) &&
                result.angle_valid;

            reference_status_set_vision_result(
                &result,
                valid_detection
            );

            if (valid_detection)
            {
                filter.last_valid_detection_tick = now;

                int16_t validated_angle = 0;

                const bool new_reference_ready =
                    reference_process_angle(
                        &filter,
                        result.angle_deg,
                        &validated_angle
                    );

                if (new_reference_ready)
                {
                    filter.vision_fault = false;

                    (void)publish_control_reference(
                        validated_angle,
                        false,
                        result.frame_number
                    );
                }
            }
            else
            {
                reference_filter_reset_window(&filter);
            }
        }

        const TickType_t elapsed_ticks =
            now - filter.last_valid_detection_tick;

        if (elapsed_ticks >=
            pdMS_TO_TICKS(VISION_WATCHDOG_TIMEOUT_MS))
        {
            if (!filter.vision_fault)
            {
                filter.vision_fault = true;

                reference_filter_reset_window(&filter);

                filter.has_reference = false;
                filter.last_reference = SAFETY_REFERENCE_DEG;

                (void)publish_control_reference(
                    SAFETY_REFERENCE_DEG,
                    true,
                    last_frame
                );
            }
        }
    }
}