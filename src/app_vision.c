#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>

#include "app_vision.h"
#include "app_frame.h"
#include "vision_color.h"
#include "app_vision_result.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_heap_caps.h"

#include "img_converters.h"

/* =========================================================
 * CONFIGURACIÓN
 * ========================================================= */

#define RGB888_BYTES_PER_PIXEL    3U
#define RAD_TO_DEG                57.29577951308232f

#define MASK_BACKGROUND           0U
#define MASK_VISITED              1U
#define MASK_WHITE                255U

#define MIN_COMPONENT_AREA        200U

/*
 * Tiempo máximo de espera por una notificación de cámara.
 * El timeout no genera impresión para evitar ruido serial.
 */
#define VISION_NOTIFICATION_TIMEOUT_MS 1500U

/* =========================================================
 * ESTRUCTURAS
 * ========================================================= */

typedef struct
{
    uint32_t area;

    uint64_t sum_x;
    uint64_t sum_y;

    uint16_t centroid_x;
    uint16_t centroid_y;

    bool valid;

} vision_blob_t;

typedef struct
{
    uint8_t *rgb;
    uint8_t *mask;
    uint32_t *queue;

    size_t rgb_size;
    size_t mask_size;
    size_t queue_size;

    uint16_t width;
    uint16_t height;

} vision_buffers_t;

/* =========================================================
 * ADMINISTRACIÓN DE MEMORIA
 * ========================================================= */

static void vision_buffers_free(
    vision_buffers_t *buffers)
{
    if (buffers == NULL)
    {
        return;
    }

    if (buffers->rgb != NULL)
    {
        heap_caps_free(buffers->rgb);
        buffers->rgb = NULL;
    }

    if (buffers->mask != NULL)
    {
        heap_caps_free(buffers->mask);
        buffers->mask = NULL;
    }

    if (buffers->queue != NULL)
    {
        heap_caps_free(buffers->queue);
        buffers->queue = NULL;
    }

    buffers->rgb_size = 0U;
    buffers->mask_size = 0U;
    buffers->queue_size = 0U;

    buffers->width = 0U;
    buffers->height = 0U;
}

static esp_err_t vision_buffers_create(
    vision_buffers_t *buffers,
    uint16_t width,
    uint16_t height)
{
    if (buffers == NULL ||
        width == 0U ||
        height == 0U)
    {
        return ESP_ERR_INVALID_ARG;
    }

    vision_buffers_free(buffers);

    const size_t pixel_count =
        (size_t)width *
        (size_t)height;

    const size_t rgb_size =
        pixel_count *
        RGB888_BYTES_PER_PIXEL;

    const size_t mask_size =
        pixel_count *
        sizeof(uint8_t);

    const size_t queue_size =
        pixel_count *
        sizeof(uint32_t);

    buffers->rgb = heap_caps_malloc(
        rgb_size,
        MALLOC_CAP_SPIRAM |
        MALLOC_CAP_8BIT
    );

    if (buffers->rgb == NULL)
    {
        printf("[ERROR][VISION] Sin memoria para RGB888\n");

        vision_buffers_free(buffers);

        return ESP_ERR_NO_MEM;
    }

    buffers->mask = heap_caps_malloc(
        mask_size,
        MALLOC_CAP_SPIRAM |
        MALLOC_CAP_8BIT
    );

    if (buffers->mask == NULL)
    {
        printf("[ERROR][VISION] Sin memoria para mascara\n");

        vision_buffers_free(buffers);

        return ESP_ERR_NO_MEM;
    }

    buffers->queue = heap_caps_malloc(
        queue_size,
        MALLOC_CAP_SPIRAM |
        MALLOC_CAP_8BIT
    );

    if (buffers->queue == NULL)
    {
        printf("[ERROR][VISION] Sin memoria para flood fill\n");

        vision_buffers_free(buffers);

        return ESP_ERR_NO_MEM;
    }

    buffers->rgb_size = rgb_size;
    buffers->mask_size = mask_size;
    buffers->queue_size = queue_size;

    buffers->width = width;
    buffers->height = height;

    return ESP_OK;
}

/* =========================================================
 * GENERACIÓN DE MÁSCARA
 * ========================================================= */

static void vision_create_white_mask(
    const uint8_t *rgb_buffer,
    uint8_t *mask_buffer,
    uint16_t width,
    uint16_t height,
    uint32_t *white_pixels)
{
    if (rgb_buffer == NULL ||
        mask_buffer == NULL ||
        white_pixels == NULL)
    {
        return;
    }

    *white_pixels = 0U;

    for (uint16_t y = 0U;
         y < height;
         y++)
    {
        for (uint16_t x = 0U;
             x < width;
             x++)
        {
            const size_t mask_index =
                ((size_t)y *
                 (size_t)width) +
                (size_t)x;

            const size_t rgb_index =
                mask_index *
                RGB888_BYTES_PER_PIXEL;

            const uint8_t red =
                rgb_buffer[rgb_index];

            const uint8_t green =
                rgb_buffer[rgb_index + 1U];

            const uint8_t blue =
                rgb_buffer[rgb_index + 2U];

            hsv_pixel_t hsv;

            rgb_to_hsv(
                red,
                green,
                blue,
                &hsv
            );

            if (hsv_is_white(&hsv))
            {
                mask_buffer[mask_index] =
                    MASK_WHITE;

                (*white_pixels)++;
            }
            else
            {
                mask_buffer[mask_index] =
                    MASK_BACKGROUND;
            }
        }
    }
}

/* =========================================================
 * COMPONENTES CONECTADOS
 * ========================================================= */

static void vision_blob_reset(
    vision_blob_t *blob)
{
    if (blob == NULL)
    {
        return;
    }

    blob->area = 0U;

    blob->sum_x = 0U;
    blob->sum_y = 0U;

    blob->centroid_x = 0U;
    blob->centroid_y = 0U;

    blob->valid = false;
}

static void vision_keep_two_largest(
    const vision_blob_t *candidate,
    vision_blob_t *largest,
    vision_blob_t *second_largest)
{
    if (candidate == NULL ||
        largest == NULL ||
        second_largest == NULL ||
        !candidate->valid)
    {
        return;
    }

    if (!largest->valid ||
        candidate->area > largest->area)
    {
        *second_largest = *largest;
        *largest = *candidate;

        return;
    }

    if (!second_largest->valid ||
        candidate->area > second_largest->area)
    {
        *second_largest = *candidate;
    }
}

static void vision_find_two_largest_components(
    uint8_t *mask,
    uint16_t width,
    uint16_t height,
    uint32_t *queue,
    size_t queue_capacity,
    vision_blob_t *largest,
    vision_blob_t *second_largest)
{
    if (mask == NULL ||
        queue == NULL ||
        largest == NULL ||
        second_largest == NULL ||
        width == 0U ||
        height == 0U)
    {
        return;
    }

    const size_t pixel_count =
        (size_t)width *
        (size_t)height;

    if (queue_capacity < pixel_count)
    {
        printf("[ERROR][VISION] Cola flood fill insuficiente\n");

        vision_blob_reset(largest);
        vision_blob_reset(second_largest);

        return;
    }

    vision_blob_reset(largest);
    vision_blob_reset(second_largest);

    for (uint16_t start_y = 0U;
         start_y < height;
         start_y++)
    {
        for (uint16_t start_x = 0U;
             start_x < width;
             start_x++)
        {
            const size_t start_index =
                ((size_t)start_y *
                 (size_t)width) +
                (size_t)start_x;

            if (mask[start_index] !=
                MASK_WHITE)
            {
                continue;
            }

            size_t queue_head = 0U;
            size_t queue_tail = 0U;

            vision_blob_t component;

            vision_blob_reset(&component);

            queue[queue_tail] =
                (uint32_t)start_index;

            queue_tail++;

            mask[start_index] =
                MASK_VISITED;

            while (queue_head <
                   queue_tail)
            {
                const size_t current_index =
                    (size_t)queue[queue_head];

                queue_head++;

                const uint16_t current_x =
                    (uint16_t)(
                        current_index %
                        (size_t)width
                    );

                const uint16_t current_y =
                    (uint16_t)(
                        current_index /
                        (size_t)width
                    );

                component.area++;

                component.sum_x +=
                    (uint64_t)current_x;

                component.sum_y +=
                    (uint64_t)current_y;

                if (current_x > 0U)
                {
                    const size_t neighbor_index =
                        current_index - 1U;

                    if (mask[neighbor_index] ==
                        MASK_WHITE)
                    {
                        mask[neighbor_index] =
                            MASK_VISITED;

                        queue[queue_tail] =
                            (uint32_t)neighbor_index;

                        queue_tail++;
                    }
                }

                if ((current_x + 1U) <
                    width)
                {
                    const size_t neighbor_index =
                        current_index + 1U;

                    if (mask[neighbor_index] ==
                        MASK_WHITE)
                    {
                        mask[neighbor_index] =
                            MASK_VISITED;

                        queue[queue_tail] =
                            (uint32_t)neighbor_index;

                        queue_tail++;
                    }
                }

                if (current_y > 0U)
                {
                    const size_t neighbor_index =
                        current_index -
                        (size_t)width;

                    if (mask[neighbor_index] ==
                        MASK_WHITE)
                    {
                        mask[neighbor_index] =
                            MASK_VISITED;

                        queue[queue_tail] =
                            (uint32_t)neighbor_index;

                        queue_tail++;
                    }
                }

                if ((current_y + 1U) <
                    height)
                {
                    const size_t neighbor_index =
                        current_index +
                        (size_t)width;

                    if (mask[neighbor_index] ==
                        MASK_WHITE)
                    {
                        mask[neighbor_index] =
                            MASK_VISITED;

                        queue[queue_tail] =
                            (uint32_t)neighbor_index;

                        queue_tail++;
                    }
                }
            }

            if (component.area >=
                MIN_COMPONENT_AREA)
            {
                component.centroid_x =
                    (uint16_t)(
                        component.sum_x /
                        (uint64_t)component.area
                    );

                component.centroid_y =
                    (uint16_t)(
                        component.sum_y /
                        (uint64_t)component.area
                    );

                component.valid = true;

                vision_keep_two_largest(
                    &component,
                    largest,
                    second_largest
                );
            }
        }
    }

    for (size_t index = 0U;
         index < pixel_count;
         index++)
    {
        if (mask[index] ==
            MASK_VISITED)
        {
            mask[index] =
                MASK_WHITE;
        }
    }
}

/* =========================================================
 * TAREA DE VISIÓN
 * ========================================================= */

void app_vision_task(void *pvParameters)
{
    (void)pvParameters;

    vision_buffers_t buffers =
    {
        .rgb = NULL,
        .mask = NULL,
        .queue = NULL,

        .rgb_size = 0U,
        .mask_size = 0U,
        .queue_size = 0U,

        .width = 0U,
        .height = 0U
    };

    uint32_t processed_frames = 0U;

    while (true)
    {
        const uint32_t notification_count =
            ulTaskNotifyTake(
                pdTRUE,
                pdMS_TO_TICKS(
                    VISION_NOTIFICATION_TIMEOUT_MS
                )
            );

        if (notification_count == 0U)
        {
            continue;
        }

        app_frame_view_t frame;

        esp_err_t status =
            app_frame_acquire_latest(
                &frame
            );

        if (status == ESP_ERR_NOT_FOUND ||
            status == ESP_ERR_TIMEOUT)
        {
            continue;
        }

        if (status != ESP_OK)
        {
            printf(
                "[ERROR][VISION] Error obteniendo frame: 0x%x\n",
                (unsigned int)status
            );

            continue;
        }

        if (frame.format !=
            PIXFORMAT_JPEG)
        {
            printf(
                "[ERROR][VISION] Formato de frame no valido\n"
            );

            app_frame_release(&frame);

            continue;
        }

        if (buffers.rgb == NULL ||
            buffers.mask == NULL ||
            buffers.queue == NULL ||
            frame.width != buffers.width ||
            frame.height != buffers.height)
        {
            status =
                vision_buffers_create(
                    &buffers,
                    frame.width,
                    frame.height
                );

            if (status != ESP_OK)
            {
                app_frame_release(&frame);

                vision_buffers_free(
                    &buffers
                );

                vTaskDelete(NULL);
                return;
            }
        }

        const bool conversion_ok =
            fmt2rgb888(
                frame.data,
                frame.length,
                frame.format,
                buffers.rgb
            );

        app_frame_release(&frame);

        if (!conversion_ok)
        {
            printf(
                "[ERROR][VISION] Fallo convirtiendo JPEG\n"
            );

            continue;
        }

        uint32_t white_pixels = 0U;

        vision_create_white_mask(
            buffers.rgb,
            buffers.mask,
            buffers.width,
            buffers.height,
            &white_pixels
        );

        vision_blob_t blob_1;
        vision_blob_t blob_2;

        vision_find_two_largest_components(
            buffers.mask,
            buffers.width,
            buffers.height,
            buffers.queue,
            buffers.queue_size /
                sizeof(uint32_t),
            &blob_1,
            &blob_2
        );

        processed_frames++;

        app_vision_result_t vision_result =
        {
            .frame_number =
                processed_frames,

            .detected_objects = 0U,
            .angle_valid = false,

            .white_pixels =
                white_pixels,

            .left_area = 0U,
            .left_centroid_x = 0U,
            .left_centroid_y = 0U,

            .right_area = 0U,
            .right_centroid_x = 0U,
            .right_centroid_y = 0U,

            .angle_deg = 0.0f,
            .centroid_distance = 0.0f
        };

        if (blob_1.valid &&
            blob_2.valid)
        {
            vision_blob_t left_blob;
            vision_blob_t right_blob;

            if (blob_1.centroid_x <=
                blob_2.centroid_x)
            {
                left_blob = blob_1;
                right_blob = blob_2;
            }
            else
            {
                left_blob = blob_2;
                right_blob = blob_1;
            }

            const int32_t delta_x =
                (int32_t)
                    right_blob.centroid_x -
                (int32_t)
                    left_blob.centroid_x;

            const int32_t delta_y_image =
                (int32_t)
                    right_blob.centroid_y -
                (int32_t)
                    left_blob.centroid_y;

            const int32_t delta_y_cartesian =
                -delta_y_image;

            const float angle_rad =
                atan2f(
                    (float)
                        delta_y_cartesian,
                    (float)
                        delta_x
                );

            const float angle_deg =
            -(angle_rad * RAD_TO_DEG);

            const float centroid_distance =
                sqrtf(
                    ((float)delta_x *
                     (float)delta_x) +

                    ((float)delta_y_cartesian *
                     (float)delta_y_cartesian)
                );

            vision_result.detected_objects =
                2U;

            vision_result.angle_valid =
                true;

            vision_result.left_area =
                left_blob.area;

            vision_result.left_centroid_x =
                left_blob.centroid_x;

            vision_result.left_centroid_y =
                left_blob.centroid_y;

            vision_result.right_area =
                right_blob.area;

            vision_result.right_centroid_x =
                right_blob.centroid_x;

            vision_result.right_centroid_y =
                right_blob.centroid_y;

            vision_result.angle_deg =
                angle_deg;

            vision_result.centroid_distance =
                centroid_distance;
        }
        else if (blob_1.valid)
        {
            vision_result.detected_objects =
                1U;

            vision_result.angle_valid =
                false;

            vision_result.left_area =
                blob_1.area;

            vision_result.left_centroid_x =
                blob_1.centroid_x;

            vision_result.left_centroid_y =
                blob_1.centroid_y;
        }

        const esp_err_t publish_status =
            app_vision_result_publish(
                &vision_result
            );

        if (publish_status != ESP_OK)
        {
            printf(
                "[ERROR][VISION] No se pudo publicar resultado: 0x%x\n",
                (unsigned int)publish_status
            );
        }
        vTaskDelay(1);
    }

    vision_buffers_free(&buffers);

    vTaskDelete(NULL);
}