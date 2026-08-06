#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_adc.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

/* =========================================================
 * CONFIGURACIÓN ADC
 *
 * GPIO1 = ADC1_CH0 en la ESP32-S3 utilizada.
 * ========================================================= */

#define APP_ADC_UNIT                   ADC_UNIT_1
#define APP_ADC_CHANNEL                ADC_CHANNEL_0

#define APP_ADC_ATTENUATION            ADC_ATTEN_DB_12
#define APP_ADC_BITWIDTH               ADC_BITWIDTH_12

/*
 * Cantidad de conversiones utilizadas para obtener
 * cada promedio.
 */
#define APP_ADC_SAMPLES                16U

/*
 * Periodo de actualización de TaskADC.
 */
#define APP_ADC_PERIOD_MS              10U

/*
 * Filtro exponencial:
 *
 * mayor alpha = respuesta más rápida;
 * menor alpha = lectura más suave.
 */
#define APP_ADC_FILTER_ALPHA           0.40f

/*
 * Tiempo máximo para tomar el mutex.
 *
 * Es breve porque únicamente se copia una estructura pequeña.
 */
#define APP_ADC_MUTEX_TIMEOUT_MS       2U

/* =========================================================
 * CALIBRACIÓN
 * ========================================================= */

typedef struct
{
    float angle_deg;
    float adc_value;

} calibration_point_t;

static const calibration_point_t angle_calibration[] =
{
    {-40.0f, 2348.18f},
    {-30.0f, 2184.13f},
    {-20.0f, 2001.84f},
    {-10.0f, 1832.80f},
    {  0.0f, 1670.58f},
    { 10.0f, 1497.70f},
    { 20.0f, 1338.22f},
    { 30.0f, 1159.98f},
    { 40.0f, 1010.04f}
};

/* =========================================================
 * VARIABLES INTERNAS
 * ========================================================= */

static adc_oneshot_unit_handle_t adc_handle = NULL;

static SemaphoreHandle_t measurement_mutex = NULL;

static app_adc_measurement_t latest_measurement =
{
    .raw_adc = 0,
    .raw_angle_deg = 0.0f,
    .filtered_angle_deg = 0.0f,
    .timestamp_us = 0,
    .valid = false
};

/* =========================================================
 * FUNCIONES INTERNAS
 * ========================================================= */

static float linear_interpolation(
    float x,
    float x1,
    float y1,
    float x2,
    float y2)
{
    const float denominator = x2 - x1;

    if ((denominator > -0.000001f) &&
        (denominator < 0.000001f))
    {
        return y1;
    }

    return y1 +
           ((x - x1) * (y2 - y1)) /
           denominator;
}

static esp_err_t adc_read_average(
    int *average)
{
    if (average == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    int32_t sum = 0;
    uint32_t valid_samples = 0U;

    for (uint32_t sample = 0U;
         sample < APP_ADC_SAMPLES;
         sample++)
    {
        int raw = 0;

        const esp_err_t result =
            adc_oneshot_read(
                adc_handle,
                APP_ADC_CHANNEL,
                &raw
            );

        if (result == ESP_OK)
        {
            sum += raw;
            valid_samples++;
        }
    }

    if (valid_samples == 0U)
    {
        return ESP_FAIL;
    }

    *average =
        (int)(sum / (int32_t)valid_samples);

    return ESP_OK;
}

static float adc_to_angle(
    int adc_raw)
{
    const size_t point_count =
        sizeof(angle_calibration) /
        sizeof(angle_calibration[0]);

    const float adc =
        (float)adc_raw;

    /*
     * Extrapolación por debajo de -40 grados.
     */
    if (adc >= angle_calibration[0].adc_value)
    {
        return linear_interpolation(
            adc,

            angle_calibration[0].adc_value,
            angle_calibration[0].angle_deg,

            angle_calibration[1].adc_value,
            angle_calibration[1].angle_deg
        );
    }

    /*
     * Extrapolación por arriba de +40 grados.
     */
    if (adc <=
        angle_calibration[point_count - 1U].adc_value)
    {
        return linear_interpolation(
            adc,

            angle_calibration[point_count - 2U].adc_value,
            angle_calibration[point_count - 2U].angle_deg,

            angle_calibration[point_count - 1U].adc_value,
            angle_calibration[point_count - 1U].angle_deg
        );
    }

    /*
     * Interpolación entre puntos conocidos.
     */
    for (size_t index = 0U;
         index < point_count - 1U;
         index++)
    {
        const float adc_first =
            angle_calibration[index].adc_value;

        const float adc_second =
            angle_calibration[index + 1U].adc_value;

        if ((adc <= adc_first) &&
            (adc >= adc_second))
        {
            return linear_interpolation(
                adc,

                adc_first,
                angle_calibration[index].angle_deg,

                adc_second,
                angle_calibration[index + 1U].angle_deg
            );
        }
    }

    return 0.0f;
}

static esp_err_t store_measurement(
    const app_adc_measurement_t *measurement)
{
    if (measurement == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (measurement_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(
            measurement_mutex,
            pdMS_TO_TICKS(
                APP_ADC_MUTEX_TIMEOUT_MS)) != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    latest_measurement = *measurement;

    xSemaphoreGive(measurement_mutex);

    return ESP_OK;
}

/* =========================================================
 * API PÚBLICA
 * ========================================================= */

esp_err_t app_adc_init(void)
{
    if ((adc_handle != NULL) &&
        (measurement_mutex != NULL))
    {
        return ESP_OK;
    }

    measurement_mutex =
        xSemaphoreCreateMutex();

    if (measurement_mutex == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    const adc_oneshot_unit_init_cfg_t unit_config =
    {
        .unit_id = APP_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    esp_err_t status =
        adc_oneshot_new_unit(
            &unit_config,
            &adc_handle
        );

    if (status != ESP_OK)
    {
        vSemaphoreDelete(measurement_mutex);
        measurement_mutex = NULL;

        return status;
    }

    const adc_oneshot_chan_cfg_t channel_config =
    {
        .atten = APP_ADC_ATTENUATION,
        .bitwidth = APP_ADC_BITWIDTH
    };

    status =
        adc_oneshot_config_channel(
            adc_handle,
            APP_ADC_CHANNEL,
            &channel_config
        );

    if (status != ESP_OK)
    {
        adc_oneshot_del_unit(adc_handle);
        adc_handle = NULL;

        vSemaphoreDelete(measurement_mutex);
        measurement_mutex = NULL;

        return status;
    }

    latest_measurement.raw_adc = 0;
    latest_measurement.raw_angle_deg = 0.0f;
    latest_measurement.filtered_angle_deg = 0.0f;
    latest_measurement.timestamp_us = 0;
    latest_measurement.valid = false;

    return ESP_OK;
}

esp_err_t app_adc_get_latest(
    app_adc_measurement_t *measurement)
{
    if (measurement == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (measurement_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(
            measurement_mutex,
            pdMS_TO_TICKS(
                APP_ADC_MUTEX_TIMEOUT_MS)) != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    *measurement = latest_measurement;

    xSemaphoreGive(measurement_mutex);

    if (!measurement->valid)
    {
        return ESP_ERR_INVALID_STATE;
    }

    return ESP_OK;
}

void app_adc_task(void *pvParameters)
{
    (void)pvParameters;

    bool filter_initialized = false;
    float filtered_angle = 0.0f;

    TickType_t last_wake_time =
        xTaskGetTickCount();

    while (true)
    {
        int adc_raw = 0;

        const esp_err_t read_status =
            adc_read_average(&adc_raw);

        if (read_status == ESP_OK)
        {
            const float raw_angle =
                adc_to_angle(adc_raw);

            if (!filter_initialized)
            {
                filtered_angle = raw_angle;
                filter_initialized = true;
            }
            else
            {
                filtered_angle =
                    (APP_ADC_FILTER_ALPHA *
                     raw_angle) +
                    ((1.0f -
                      APP_ADC_FILTER_ALPHA) *
                     filtered_angle);
            }

            const app_adc_measurement_t measurement =
            {
                .raw_adc = adc_raw,
                .raw_angle_deg = raw_angle,
                .filtered_angle_deg = filtered_angle,
                .timestamp_us = esp_timer_get_time(),
                .valid = true
            };

            /*
             * No se imprime nada.
             * Únicamente se publica la medición más reciente.
             */
            (void)store_measurement(&measurement);
        }

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(APP_ADC_PERIOD_MS)
        );
    }
}