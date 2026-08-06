#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_camera.h"
#include "app_frame.h"
#include "app_wifi.h"
#include "app_webserver.h"
#include "app_vision.h"
#include "app_vision_result.h"
#include "app_reference.h"
#include "app_monitor.h"
#include "app_adc.h"
#include "app_control.h"

/* =========================================================
 * CONFIGURACIÓN DE TAREAS
 * ========================================================= */

#define TASK_SYSTEM_STACK_SIZE      8192
#define TASK_SYSTEM_PRIORITY        5
#define TASK_SYSTEM_CORE            0

#define TASK_CAMERA_STACK_SIZE      8192
#define TASK_CAMERA_PRIORITY        6
#define TASK_CAMERA_CORE            1

#define TASK_VISION_STACK_SIZE      8192
#define TASK_VISION_PRIORITY        5
#define TASK_VISION_CORE            1

#define TASK_ADC_STACK_SIZE         3072
#define TASK_ADC_PRIORITY           6
#define TASK_ADC_CORE               0

#define TASK_REFERENCE_STACK_SIZE   4096
#define TASK_REFERENCE_PRIORITY     5
#define TASK_REFERENCE_CORE         0

#define TASK_CONTROL_STACK_SIZE     6144
#define TASK_CONTROL_PRIORITY       7
#define TASK_CONTROL_CORE           0

#define STATUS_PRINT_PERIOD_MS      1000U

/* =========================================================
 * HANDLES DE TAREAS
 * ========================================================= */

static app_task_handles_t task_handles =
{
    .system = NULL,
    .camera = NULL,
    .vision = NULL,
    .reference = NULL,
    .adc = NULL,
    .telemetry = NULL,
    .monitor = NULL,
    .control = NULL
};

/* =========================================================
 * IMPRESIÓN ÚNICA DEL ESTADO
 * ========================================================= */

static void print_system_status(void)
{
    app_adc_measurement_t adc_status;
    app_reference_status_t reference_status;

    const esp_err_t adc_result =
        app_adc_get_latest(&adc_status);

    const esp_err_t reference_result =
        app_reference_get_status(&reference_status);

    /*
     * Ángulo actual del balancín.
     */
    if ((adc_result == ESP_OK) &&
        adc_status.valid)
    {
        printf(
            "Balancin : %.1f\xC2\xB0\n",
            adc_status.filtered_angle_deg
        );
    }
    else
    {
        printf(
            "Balancin : ---\n"
        );
    }

    /*
     * Ángulo detectado directamente por la cámara.
     */
    if ((reference_result == ESP_OK) &&
        reference_status.initialized &&
        reference_status.vision_valid)
    {
        printf(
            "Camara   : %.1f\xC2\xB0\n",
            reference_status.camera_angle_deg
        );
    }
    else
    {
        printf(
            "Camara   : ---\n"
        );
    }

    /*
     * Última referencia estable enviada al controlador.
     */
    if (reference_result == ESP_OK)
    {
        printf(
            "Referencia enviada : %d\xC2\xB0\n",
            (int)reference_status.reference_deg
        );

        printf(
            "Vision : %s\n",
            reference_status.vision_valid
                ? "OK"
                : "SIN DETECCION"
        );

        printf(
            "Watchdog : %s\n",
            reference_status.vision_fault
                ? "ON"
                : "OFF"
        );
    }
    else
    {
        printf(
            "Referencia enviada : ---\n"
        );

        printf(
            "Vision : SIN DATOS\n"
        );

        printf(
            "Watchdog : OFF\n"
        );
    }

    printf("\n");
}

/* =========================================================
 * TAREA PRINCIPAL DEL SISTEMA
 * ========================================================= */

static void TaskSystem(void *pvParameters)
{
    (void)pvParameters;

    /* Inicializar cámara. */
    if (app_camera_init() != ESP_OK)
    {
        vTaskDelete(NULL);
        return;
    }

    /* Inicializar doble buffer de frames. */
    if (app_frame_init() != ESP_OK)
    {
        vTaskDelete(NULL);
        return;
    }

    /* Inicializar colas de resultados de visión. */
    if (app_vision_result_init() != ESP_OK)
    {
        vTaskDelete(NULL);
        return;
    }

    /* Inicializar referencias y estado compartido. */
    if (app_reference_init() != ESP_OK)
    {
        vTaskDelete(NULL);
        return;
    }

    /* Inicializar ADC. */
    if (app_adc_init() != ESP_OK)
    {
        vTaskDelete(NULL);
        return;
    }

    /* Crear TaskVision. */
    const BaseType_t vision_status =
        xTaskCreatePinnedToCore(
            app_vision_task,
            "TaskVision",
            TASK_VISION_STACK_SIZE,
            NULL,
            TASK_VISION_PRIORITY,
            &task_handles.vision,
            TASK_VISION_CORE
        );

    if (vision_status != pdPASS)
    {
        vTaskDelete(NULL);
        return;
    }

    /*
     * Crear TaskCamera.
     * Recibe el handle de TaskVision.
     */
    const BaseType_t camera_status =
        xTaskCreatePinnedToCore(
            app_camera_task,
            "TaskCamera",
            TASK_CAMERA_STACK_SIZE,
            task_handles.vision,
            TASK_CAMERA_PRIORITY,
            &task_handles.camera,
            TASK_CAMERA_CORE
        );

    if (camera_status != pdPASS)
    {
        vTaskDelete(task_handles.vision);
        task_handles.vision = NULL;

        vTaskDelete(NULL);
        return;
    }

    /* Crear TaskADC. */
    const BaseType_t adc_status =
        xTaskCreatePinnedToCore(
            app_adc_task,
            "TaskADC",
            TASK_ADC_STACK_SIZE,
            NULL,
            TASK_ADC_PRIORITY,
            &task_handles.adc,
            TASK_ADC_CORE
        );

    if (adc_status != pdPASS)
    {
        vTaskDelete(NULL);
        return;
    }

    /* Crear TaskReference. */
    const BaseType_t reference_status =
        xTaskCreatePinnedToCore(
            app_reference_task,
            "TaskReference",
            TASK_REFERENCE_STACK_SIZE,
            NULL,
            TASK_REFERENCE_PRIORITY,
            &task_handles.reference,
            TASK_REFERENCE_CORE
        );

    if (reference_status != pdPASS)
    {
        vTaskDelete(NULL);
        return;
    }

    /* Crear TaskControl. */
    const BaseType_t control_status =
        xTaskCreatePinnedToCore(
            app_control_task,
            "TaskControl",
            TASK_CONTROL_STACK_SIZE,
            NULL,
            TASK_CONTROL_PRIORITY,
            &task_handles.control,
            TASK_CONTROL_CORE
        );

    if (control_status != pdPASS)
    {
        vTaskDelete(NULL);
        return;
    }

    /*
     * TaskTelemetry y TaskMonitor ya no se crean.
     * Sus handles permanecen en NULL.
     */

    /*
     * WiFi y servidor web siguen siendo opcionales.
     * No generan impresiones desde este archivo.
     */
    const esp_err_t wifi_status =
        app_wifi_init();

    if (wifi_status == ESP_OK)
    {
        (void)app_webserver_start();
    }

    TickType_t last_wake_time =
        xTaskGetTickCount();

    while (true)
    {
        print_system_status();

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(
                STATUS_PRINT_PERIOD_MS
            )
        );
    }
}

/* =========================================================
 * APP_MAIN
 * ========================================================= */

void app_main(void)
{
    const BaseType_t system_status =
        xTaskCreatePinnedToCore(
            TaskSystem,
            "TaskSystem",
            TASK_SYSTEM_STACK_SIZE,
            NULL,
            TASK_SYSTEM_PRIORITY,
            &task_handles.system,
            TASK_SYSTEM_CORE
        );

    if (system_status != pdPASS)
    {
        /*
         * No imprimir para conservar la consola limpia.
         */
        return;
    }
}