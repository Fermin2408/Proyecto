#include "app_monitor.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 * TaskMonitor se mantiene creada para conservar
 * la arquitectura actual del proyecto.
 *
 * No realiza impresiones ni cálculos periódicos.
 */
void app_monitor_task(void *pvParameters)
{
    app_task_handles_t *handles =
        (app_task_handles_t *)pvParameters;

    /*
     * Si el parámetro no es válido, terminar la tarea
     * silenciosamente.
     */
    if (handles == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    while (true)
    {
        /*
         * La tarea permanece bloqueada y no consume
         * tiempo significativo del procesador.
         */
        vTaskDelay(
            pdMS_TO_TICKS(10000)
        );
    }
}