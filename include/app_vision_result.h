#ifndef APP_VISION_RESULT_H
#define APP_VISION_RESULT_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/*
 * Resultado producido por TaskVision.
 */
typedef struct
{
    uint32_t frame_number;

    uint8_t detected_objects;
    bool angle_valid;

    uint32_t white_pixels;

    uint32_t left_area;
    uint16_t left_centroid_x;
    uint16_t left_centroid_y;

    uint32_t right_area;
    uint16_t right_centroid_x;
    uint16_t right_centroid_y;

    float angle_deg;
    float centroid_distance;

} app_vision_result_t;

/*
 * Inicializa las colas de resultados.
 */
esp_err_t app_vision_result_init(void);

/*
 * Publica el resultado tanto para telemetría
 * como para la tarea de referencia.
 */
esp_err_t app_vision_result_publish(
    const app_vision_result_t *result
);

/*
 * Recibe un resultado desde TaskTelemetry.
 */
esp_err_t app_vision_result_receive(
    app_vision_result_t *result,
    uint32_t timeout_ms
);

/*
 * Recibe un resultado desde TaskReference.
 */
esp_err_t app_vision_result_receive_reference(
    app_vision_result_t *result,
    uint32_t timeout_ms
);

/*
 * Tarea de telemetría.
 */
void app_telemetry_task(void *pvParameters);

#endif