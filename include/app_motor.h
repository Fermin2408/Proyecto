#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "esp_err.h"

/*
 * Inicializa el periférico LEDC para los dos ESC.
 */
esp_err_t app_motor_init(void);

/*
 * Envía la señal mínima durante algunos segundos
 * para permitir que los ESC se armen.
 */
void app_motor_arm(void);

/*
 * Escribe directamente el porcentaje solicitado
 * en cada ESC.
 *
 * La función solamente limita entre 0 y 100 %.
 * Los límites específicos del controlador se
 * aplican previamente en app_control.c.
 */
void app_motor_set_percent(
    float pwm_left,
    float pwm_right
);

/*
 * Envía 0 % a ambos ESC.
 */
void app_motor_stop(void);

#endif