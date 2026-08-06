#ifndef APP_CAMERA_H
#define APP_CAMERA_H

#include "esp_err.h"

/**
 * @brief Inicializa el hardware de la cámara.
 *
 * @return ESP_OK si la cámara se inicializa correctamente.
 */
esp_err_t app_camera_init(void);

/**
 * @brief Tarea de FreeRTOS que captura frames continuamente
 *        y los publica en app_frame.
 *
 * @param pvParameters Parámetro de tarea. Actualmente no se utiliza.
 */
void app_camera_task(void *pvParameters);

#endif