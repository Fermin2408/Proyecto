#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_frame.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/*
 * Cantidad de buffers utilizados.
 */
#define APP_FRAME_BUFFER_COUNT 2

/*
 * Tiempo máximo para intentar tomar el mutex.
 */
#define APP_FRAME_MUTEX_TIMEOUT_MS 100

typedef struct
{
    uint8_t *data;

    size_t length;
    size_t capacity;

    size_t width;
    size_t height;

    pixformat_t format;

    /*
     * Cantidad de tareas que actualmente están leyendo
     * este buffer.
     */
    uint32_t reader_count;

    /*
     * Indica que TaskCamera está escribiendo en el buffer.
     */
    bool writing;

    /*
     * Indica que el buffer contiene un frame válido.
     */
    bool valid;

} app_frame_buffer_t;

typedef struct
{
    app_frame_buffer_t buffers[APP_FRAME_BUFFER_COUNT];

    /*
     * Índice del frame más reciente.
     *
     * -1 significa que todavía no se ha publicado ningún frame.
     */
    int published_index;

    SemaphoreHandle_t mutex;

    bool initialized;

} app_frame_manager_t;

static app_frame_manager_t frame_manager = {
    .published_index = -1,
    .mutex = NULL,
    .initialized = false
};

/*
 * Libera toda la memoria asociada a un buffer.
 */
static void app_frame_buffer_reset(app_frame_buffer_t *buffer)
{
    if (buffer == NULL)
    {
        return;
    }

    if (buffer->data != NULL)
    {
        free(buffer->data);
        buffer->data = NULL;
    }

    buffer->length = 0;
    buffer->capacity = 0;

    buffer->width = 0;
    buffer->height = 0;

    buffer->format = PIXFORMAT_JPEG;

    buffer->reader_count = 0;
    buffer->writing = false;
    buffer->valid = false;
}

/*
 * Busca un buffer que pueda utilizarse para escribir.
 *
 * No se puede escribir en:
 *
 * - el buffer actualmente publicado;
 * - un buffer que tenga lectores;
 * - un buffer en el que ya se esté escribiendo.
 */
static int app_frame_find_write_buffer(void)
{
    for (int index = 0;
         index < APP_FRAME_BUFFER_COUNT;
         index++)
    {
        app_frame_buffer_t *buffer =
            &frame_manager.buffers[index];

        if (index == frame_manager.published_index)
        {
            continue;
        }

        if (buffer->reader_count != 0)
        {
            continue;
        }

        if (buffer->writing)
        {
            continue;
        }

        return index;
    }

    return -1;
}

esp_err_t app_frame_init(void)
{
    if (frame_manager.initialized)
    {
        return ESP_OK;
    }

    frame_manager.mutex = xSemaphoreCreateMutex();

    if (frame_manager.mutex == NULL)
    {
        printf("[FRAME] Error creando mutex\n");
        return ESP_ERR_NO_MEM;
    }

    for (int index = 0;
         index < APP_FRAME_BUFFER_COUNT;
         index++)
    {
        app_frame_buffer_reset(
            &frame_manager.buffers[index]
        );
    }

    frame_manager.published_index = -1;
    frame_manager.initialized = true;

    printf("[FRAME] Doble buffer inicializado\n");

    return ESP_OK;
}

esp_err_t app_frame_update(const camera_fb_t *camera_frame)
{
    if (camera_frame == NULL ||
        camera_frame->buf == NULL ||
        camera_frame->len == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (!frame_manager.initialized ||
        frame_manager.mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    /*
     * Primero seleccionamos y reservamos lógicamente
     * un buffer para escritura.
     */
    if (xSemaphoreTake(
            frame_manager.mutex,
            pdMS_TO_TICKS(APP_FRAME_MUTEX_TIMEOUT_MS))
        != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    int write_index = app_frame_find_write_buffer();

    if (write_index < 0)
    {
        xSemaphoreGive(frame_manager.mutex);

        /*
         * Los dos buffers están siendo utilizados.
         * En tiempo real es preferible descartar este frame
         * a bloquear toda la captura.
         */
        return ESP_ERR_TIMEOUT;
    }

    app_frame_buffer_t *write_buffer =
        &frame_manager.buffers[write_index];

    write_buffer->writing = true;

    xSemaphoreGive(frame_manager.mutex);

    /*
     * La reserva de memoria y la copia se hacen sin mantener
     * bloqueado el mutex global.
     */
    if (camera_frame->len > write_buffer->capacity)
    {
        uint8_t *new_data = realloc(
            write_buffer->data,
            camera_frame->len
        );

        if (new_data == NULL)
        {
            if (xSemaphoreTake(
                    frame_manager.mutex,
                    pdMS_TO_TICKS(APP_FRAME_MUTEX_TIMEOUT_MS))
                == pdTRUE)
            {
                write_buffer->writing = false;
                xSemaphoreGive(frame_manager.mutex);
            }

            printf(
                "[FRAME] Sin memoria para %u bytes\n",
                (unsigned int)camera_frame->len
            );

            return ESP_ERR_NO_MEM;
        }

        write_buffer->data = new_data;
        write_buffer->capacity = camera_frame->len;
    }

    memcpy(
        write_buffer->data,
        camera_frame->buf,
        camera_frame->len
    );

    /*
     * Después de completar la copia se actualizan
     * los metadatos y se publica el nuevo buffer.
     */
    if (xSemaphoreTake(
            frame_manager.mutex,
            pdMS_TO_TICKS(APP_FRAME_MUTEX_TIMEOUT_MS))
        != pdTRUE)
    {
        write_buffer->writing = false;
        return ESP_ERR_TIMEOUT;
    }

    write_buffer->length = camera_frame->len;
    write_buffer->width = camera_frame->width;
    write_buffer->height = camera_frame->height;
    write_buffer->format = camera_frame->format;

    write_buffer->valid = true;
    write_buffer->writing = false;

    /*
     * El intercambio real del doble buffer se reduce
     * a cambiar este índice.
     */
    frame_manager.published_index = write_index;

    xSemaphoreGive(frame_manager.mutex);

    return ESP_OK;
}

esp_err_t app_frame_acquire_latest(app_frame_view_t *view)
{
    if (view == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    view->data = NULL;
    view->length = 0;
    view->width = 0;
    view->height = 0;
    view->format = PIXFORMAT_JPEG;
    view->buffer_id = -1;

    if (!frame_manager.initialized ||
        frame_manager.mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(
            frame_manager.mutex,
            pdMS_TO_TICKS(APP_FRAME_MUTEX_TIMEOUT_MS))
        != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    int read_index = frame_manager.published_index;

    if (read_index < 0 ||
        read_index >= APP_FRAME_BUFFER_COUNT)
    {
        xSemaphoreGive(frame_manager.mutex);
        return ESP_ERR_NOT_FOUND;
    }

    app_frame_buffer_t *read_buffer =
        &frame_manager.buffers[read_index];

    if (!read_buffer->valid ||
        read_buffer->writing ||
        read_buffer->data == NULL ||
        read_buffer->length == 0)
    {
        xSemaphoreGive(frame_manager.mutex);
        return ESP_ERR_NOT_FOUND;
    }

    /*
     * El buffer queda protegido contra escritura mientras
     * reader_count sea mayor que cero.
     */
    read_buffer->reader_count++;

    view->data = read_buffer->data;
    view->length = read_buffer->length;
    view->width = read_buffer->width;
    view->height = read_buffer->height;
    view->format = read_buffer->format;
    view->buffer_id = read_index;

    xSemaphoreGive(frame_manager.mutex);

    return ESP_OK;
}

void app_frame_release(app_frame_view_t *view)
{
    if (view == NULL)
    {
        return;
    }

    if (!frame_manager.initialized ||
        frame_manager.mutex == NULL)
    {
        return;
    }

    if (view->buffer_id < 0 ||
        view->buffer_id >= APP_FRAME_BUFFER_COUNT)
    {
        return;
    }

    if (xSemaphoreTake(
            frame_manager.mutex,
            pdMS_TO_TICKS(APP_FRAME_MUTEX_TIMEOUT_MS))
        != pdTRUE)
    {
        return;
    }

    app_frame_buffer_t *buffer =
        &frame_manager.buffers[view->buffer_id];

    if (buffer->reader_count > 0)
    {
        buffer->reader_count--;
    }

    xSemaphoreGive(frame_manager.mutex);

    /*
     * Invalida la vista local para impedir su reutilización
     * accidental después de liberarla.
     */
    view->data = NULL;
    view->length = 0;
    view->width = 0;
    view->height = 0;
    view->buffer_id = -1;
}

bool app_frame_is_available(void)
{
    if (!frame_manager.initialized ||
        frame_manager.mutex == NULL)
    {
        return false;
    }

    bool available = false;

    if (xSemaphoreTake(
            frame_manager.mutex,
            pdMS_TO_TICKS(20))
        == pdTRUE)
    {
        int index = frame_manager.published_index;

        if (index >= 0 &&
            index < APP_FRAME_BUFFER_COUNT)
        {
            app_frame_buffer_t *buffer =
                &frame_manager.buffers[index];

            available =
                buffer->valid &&
                !buffer->writing &&
                buffer->data != NULL &&
                buffer->length > 0;
        }

        xSemaphoreGive(frame_manager.mutex);
    }

    return available;
}