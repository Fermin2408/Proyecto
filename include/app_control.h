#ifndef APP_CONTROL_H
#define APP_CONTROL_H

/*
 * Tarea principal del controlador del balancín.
 *
 * Obtiene:
 * - referencia desde TaskReference;
 * - ángulo desde TaskADC.
 *
 * Produce:
 * - PWM izquierdo;
 * - PWM derecho.
 */
void app_control_task(void *pvParameters);

#endif