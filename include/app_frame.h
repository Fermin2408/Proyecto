#ifndef APP_FRAME_H
#define APP_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_camera.h"

/*
 * Información de un frame compartido.
 *
 * El puntero data solamente es válido mientras el consumidor
 * conserve el frame mediante app_frame_acquire_latest().
 *
 * Después de app_frame_release(), ya no debe utilizarse.
 */
typedef struct
{
    const uint8_t *data;

    size_t length;
    size_t width;
    size_t height;

    pixformat_t format;

    /*
     * Identifica internamente cuál de los dos buffers
     * fue entregado al consumidor.
     */
    int buffer_id;

} app_frame_view_t;

/**
 * @brief Inicializa el administrador de doble buffer.
 *
 * @return ESP_OK si se inicializó correctamente.
 */
esp_err_t app_frame_init(void);

/**
 * @brief Copia un frame de la cámara al buffer libre y lo publica.
 *
 * Esta es la única copia necesaria desde el framebuffer
 * administrado por el driver de la cámara.
 *
 * @param camera_frame Frame obtenido con esp_camera_fb_get().
 *
 * @return
 *      - ESP_OK si el frame fue publicado.
 *      - ESP_ERR_INVALID_ARG si el frame es inválido.
 *      - ESP_ERR_INVALID_STATE si el módulo no está inicializado.
 *      - ESP_ERR_TIMEOUT si los dos buffers están ocupados.
 *      - ESP_ERR_NO_MEM si no fue posible reservar memoria.
 */
esp_err_t app_frame_update(const camera_fb_t *camera_frame);

/**
 * @brief Obtiene acceso de solo lectura al último frame disponible.
 *
 * No realiza una copia de los datos. Incrementa internamente
 * el número de lectores del buffer correspondiente.
 *
 * Cada adquisición exitosa debe terminar obligatoriamente con:
 *
 * app_frame_release(&view);
 *
 * @param view Estructura donde se entregará la vista del frame.
 *
 * @return
 *      - ESP_OK si existe un frame disponible.
 *      - ESP_ERR_NOT_FOUND si todavía no hay un frame publicado.
 */
esp_err_t app_frame_acquire_latest(app_frame_view_t *view);

/**
 * @brief Libera un frame previamente adquirido.
 *
 * @param view Vista obtenida con app_frame_acquire_latest().
 */
void app_frame_release(app_frame_view_t *view);

/**
 * @brief Indica si ya existe por lo menos un frame publicado.
 */
bool app_frame_is_available(void);

#endif