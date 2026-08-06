#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "app_webserver.h"
#include "app_frame.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_http_server.h"

// ================= PAGINA PRINCIPAL =================

static esp_err_t index_handler(httpd_req_t *req)
{
    const char *html =
        "<!DOCTYPE html>"
        "<html>"
        "<head>"
        "<meta charset='UTF-8'>"
        "<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
        "<title>ESP32-S3 CAM</title>"
        "</head>"
        "<body style='font-family:Arial;text-align:center;background:#111;color:white;'>"
        "<h1>ESP32-S3 CAM</h1>"
        "<p>Streaming de video desde ESP32-S3 con FreeRTOS</p>"
        "<img src='/stream' "
        "style='width:90%;max-width:800px;border:3px solid white;'>"
        "<br><br>"
        "<a href='/capture' "
        "style='color:#00ccff;font-size:20px;'>Tomar foto</a>"
        "</body>"
        "</html>";

    httpd_resp_set_type(req, "text/html");

    return httpd_resp_send(
        req,
        html,
        HTTPD_RESP_USE_STRLEN
    );
}

// ================= CAPTURA =================

static esp_err_t capture_handler(httpd_req_t *req)
{
    app_frame_view_t frame;

    esp_err_t status =
        app_frame_acquire_latest(&frame);

    if (status != ESP_OK)
    {
        printf(
            "[WEB] No hay frame disponible para captura: 0x%x\n",
            (unsigned int)status
        );

        httpd_resp_send_500(req);
        return status;
    }

    if (frame.format != PIXFORMAT_JPEG)
    {
        printf("[WEB] El frame disponible no está en JPEG\n");

        app_frame_release(&frame);
        httpd_resp_send_500(req);

        return ESP_ERR_INVALID_STATE;
    }

    httpd_resp_set_type(req, "image/jpeg");

    /*
     * Se envía la imagen antes de liberar la vista.
     * Mientras la respuesta está usando frame.data,
     * el buffer debe permanecer protegido.
     */
    esp_err_t response_status = httpd_resp_send(
        req,
        (const char *)frame.data,
        frame.length
    );

    app_frame_release(&frame);

    if (response_status != ESP_OK)
    {
        printf("[WEB] Error enviando captura\n");
    }

    return response_status;
}

// ================= STREAM =================

static esp_err_t stream_handler(httpd_req_t *req)
{
    esp_err_t response_status = ESP_OK;
    char header[128];

    httpd_resp_set_type(
        req,
        "multipart/x-mixed-replace; boundary=frame"
    );

    printf("[WEB] Cliente conectado al stream\n");

    while (true)
    {
        app_frame_view_t frame;

        esp_err_t frame_status =
            app_frame_acquire_latest(&frame);

        if (frame_status == ESP_ERR_NOT_FOUND)
        {
            /*
             * TaskCamera todavía no ha publicado el primer frame.
             */
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (frame_status == ESP_ERR_TIMEOUT)
        {
            /*
             * El mutex estuvo ocupado temporalmente.
             * No es una falla grave.
             */
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        if (frame_status != ESP_OK)
        {
            printf(
                "[WEB] Error obteniendo frame: 0x%x\n",
                (unsigned int)frame_status
            );

            response_status = frame_status;
            break;
        }

        if (frame.format != PIXFORMAT_JPEG)
        {
            printf("[WEB] El frame del stream no está en JPEG\n");

            app_frame_release(&frame);

            response_status = ESP_ERR_INVALID_STATE;
            break;
        }

        int header_length = snprintf(
            header,
            sizeof(header),
            "--frame\r\n"
            "Content-Type: image/jpeg\r\n"
            "Content-Length: %u\r\n\r\n",
            (unsigned int)frame.length
        );

        if (header_length < 0 ||
            header_length >= (int)sizeof(header))
        {
            printf("[WEB] Error creando encabezado MJPEG\n");

            app_frame_release(&frame);

            response_status = ESP_FAIL;
            break;
        }

        response_status = httpd_resp_send_chunk(
            req,
            header,
            (size_t)header_length
        );

        if (response_status == ESP_OK)
        {
            response_status = httpd_resp_send_chunk(
                req,
                (const char *)frame.data,
                frame.length
            );
        }

        if (response_status == ESP_OK)
        {
            response_status = httpd_resp_send_chunk(
                req,
                "\r\n",
                2
            );
        }

        /*
         * El frame se libera únicamente después de que
         * todos sus bytes han sido enviados.
         */
        app_frame_release(&frame);

        if (response_status != ESP_OK)
        {
            printf("[WEB] Cliente desconectado del stream\n");
            break;
        }

        /*
         * Pequeña pausa para no monopolizar la CPU.
         */
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    return response_status;
}

// ================= SERVIDOR =================

esp_err_t app_webserver_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    config.server_port = 80;
    config.stack_size = 8192;
    config.max_uri_handlers = 8;

    httpd_handle_t server = NULL;

    esp_err_t err = httpd_start(
        &server,
        &config
    );

    if (err != ESP_OK)
    {
        printf(
            "[WEB] Error iniciando servidor web: 0x%x\n",
            (unsigned int)err
        );

        return err;
    }

    httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_handler,
        .user_ctx = NULL
    };

    httpd_uri_t capture_uri = {
        .uri = "/capture",
        .method = HTTP_GET,
        .handler = capture_handler,
        .user_ctx = NULL
    };

    httpd_uri_t stream_uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler,
        .user_ctx = NULL
    };

    err = httpd_register_uri_handler(
        server,
        &index_uri
    );

    if (err != ESP_OK)
    {
        printf("[WEB] Error registrando ruta /\n");
        httpd_stop(server);
        return err;
    }

    err = httpd_register_uri_handler(
        server,
        &capture_uri
    );

    if (err != ESP_OK)
    {
        printf("[WEB] Error registrando ruta /capture\n");
        httpd_stop(server);
        return err;
    }

    err = httpd_register_uri_handler(
        server,
        &stream_uri
    );

    if (err != ESP_OK)
    {
        printf("[WEB] Error registrando ruta /stream\n");
        httpd_stop(server);
        return err;
    }

    printf("[WEB] Servidor web iniciado correctamente\n");

    return ESP_OK;
}