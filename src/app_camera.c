#include <stdio.h>
#include <stdbool.h>

#include "app_camera.h"
#include "app_config.h"
#include "app_frame.h"

#include "esp_camera.h"
#include "driver/ledc.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

esp_err_t app_camera_init(void)
{
    /*
     * Configuración de la cámara OV3660.
     *
     * Se usa:
     * - JPEG para poder transmitir directamente por web.
     * - QVGA: 320 x 240.
     * - Un framebuffer en DRAM.
     */
    camera_config_t config = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,

        .pin_d7 = CAM_PIN_D7,
        .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3,
        .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,
        .pin_d0 = CAM_PIN_D0,

        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,

        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_QVGA,
        .jpeg_quality = 18,

        .fb_count = 1,
        .fb_location = CAMERA_FB_IN_DRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY
    };

    printf("[CAMERA] Inicializando camara...\n");

    esp_err_t err = esp_camera_init(&config);

    if (err != ESP_OK)
    {
        printf(
            "[CAMERA] Error iniciando camara: 0x%x\n",
            (unsigned int)err
        );

        return err;
    }

    printf("[CAMERA] Camara iniciada correctamente\n");

    /*
     * Obtiene acceso al sensor para ajustar orientación,
     * brillo y contraste.
     */
    sensor_t *sensor = esp_camera_sensor_get();

    if (sensor == NULL)
    {
        printf("[CAMERA] No se pudo obtener el sensor\n");

        esp_camera_deinit();

        return ESP_FAIL;
    }

    /*
     * Ajustes del sensor OV3660.
     *
     * Si la imagen aparece invertida verticalmente,
     * cambia set_vflip de 1 a 0.
     */
    sensor->set_vflip(sensor, 1);
    sensor->set_brightness(sensor, 0);
    sensor->set_contrast(sensor, 0);

    printf("[CAMERA] Camara lista\n");

    return ESP_OK;
}

void app_camera_task(void *pvParameters)
{
    /*
     * TaskSystem entrega el handle de TaskVision.
     */
    TaskHandle_t vision_task_handle =
        (TaskHandle_t)pvParameters;

    printf("[CAMERA] TaskCamera iniciada\n");

    if (vision_task_handle == NULL)
    {
        printf("[CAMERA] ERROR: handle de TaskVision invalido\n");
        vTaskDelete(NULL);
        return;
    }

    TickType_t last_wake_time = xTaskGetTickCount();

    while (true)
    {
        camera_fb_t *fb = esp_camera_fb_get();

        if (fb == NULL)
        {
            printf("[CAMERA] Error capturando frame\n");

            vTaskDelayUntil(
                &last_wake_time,
                pdMS_TO_TICKS(100)
            );

            continue;
        }

        esp_err_t status = app_frame_update(fb);

        esp_camera_fb_return(fb);

        if (status == ESP_OK)
        {
            /*
             * Despierta TaskVision cuando existe
             * un nuevo frame publicado.
             */
            xTaskNotifyGive(vision_task_handle);
        }
        else if (status != ESP_ERR_TIMEOUT)
        {
            printf(
                "[CAMERA] Error publicando frame: 0x%x\n",
                (unsigned int)status
            );
        }

        /*
         * Periodo de captura aproximadamente constante.
         */
        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(33)
        );
    }
}