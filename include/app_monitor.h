#ifndef APP_MONITOR_H
#define APP_MONITOR_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 * Handles de las tareas principales del sistema.
 *
 * Esta estructura se comparte entre main.c y app_monitor.c.
 */
typedef struct
{
    TaskHandle_t system;
    TaskHandle_t camera;
    TaskHandle_t vision;
    TaskHandle_t reference;
    TaskHandle_t adc;
    TaskHandle_t control;
    TaskHandle_t telemetry;
    TaskHandle_t monitor;

} app_task_handles_t;

/*
 * Tarea que supervisa el estado de FreeRTOS.
 */
void app_monitor_task(void *pvParameters);

#endif