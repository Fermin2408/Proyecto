#ifndef APP_REFERENCE_H
#define APP_REFERENCE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/*
 * Comando enviado al controlador del balancín.
 */
typedef struct
{
    int16_t reference_deg;

    /*
     * Indica que la referencia puede aplicarse.
     * La referencia de seguridad de 0 grados
     * también es válida.
     */
    bool command_valid;

    /*
     * Indica pérdida de visión.
     */
    bool vision_fault;

    /*
     * Frame que originó la referencia.
     */
    uint32_t source_frame;

} app_control_reference_t;

/*
 * Estado resumido del sistema de visión y referencia.
 *
 * Esta estructura será consultada por TaskSystem
 * una vez por segundo para mostrar:
 *
 * - ángulo detectado por la cámara;
 * - referencia enviada;
 * - estado de visión;
 * - estado del watchdog.
 */
typedef struct
{
    /*
     * Último ángulo calculado por la cámara.
     */
    float camera_angle_deg;

    /*
     * Última referencia estable enviada
     * al controlador.
     */
    int16_t reference_deg;

    /*
     * true cuando el último resultado contenía
     * dos círculos y un ángulo válido.
     */
    bool vision_valid;

    /*
     * true cuando han pasado cuatro segundos
     * sin una detección válida.
     */
    bool vision_fault;

    /*
     * true después de recibir por lo menos
     * un resultado de visión.
     */
    bool initialized;

    /*
     * Frame más reciente procesado.
     */
    uint32_t source_frame;

} app_reference_status_t;

/*
 * Inicializa la cola de referencias y el mecanismo
 * de acceso al estado.
 */
esp_err_t app_reference_init(void);

/*
 * Recibe una nueva referencia para el controlador.
 */
esp_err_t app_reference_receive(
    app_control_reference_t *reference,
    uint32_t timeout_ms
);

/*
 * Obtiene una copia del estado más reciente.
 *
 * No consume la referencia de la cola.
 */
esp_err_t app_reference_get_status(
    app_reference_status_t *status
);

/*
 * Tarea encargada de:
 *
 * - recibir los resultados de visión;
 * - validar varias lecturas estables;
 * - redondear el ángulo;
 * - publicar la referencia;
 * - activar el watchdog de visión.
 */
void app_reference_task(void *pvParameters);

#endif