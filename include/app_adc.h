#ifndef APP_ADC_H
#define APP_ADC_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 * Medición más reciente del balancín.
 */
typedef struct
{
    int raw_adc;

    float raw_angle_deg;
    float filtered_angle_deg;

    int64_t timestamp_us;

    bool valid;

} app_adc_measurement_t;

/*
 * Inicializa ADC, mutex y variables internas.
 *
 * Debe llamarse antes de crear TaskADC.
 */
esp_err_t app_adc_init(void);

/*
 * Tarea encargada de:
 *
 * - leer el ADC;
 * - promediar muestras;
 * - convertir ADC a grados;
 * - filtrar el ángulo;
 * - guardar la medición más reciente.
 */
void app_adc_task(void *pvParameters);

/*
 * Copia la medición más reciente.
 *
 * No realiza conversiones ADC y no espera el periodo
 * completo de muestreo.
 */
esp_err_t app_adc_get_latest(
    app_adc_measurement_t *measurement
);

#endif