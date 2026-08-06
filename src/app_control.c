#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

#include "app_control.h"
#include "app_motor.h"
#include "app_adc.h"
#include "app_reference.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_timer.h"

/* =========================================================
 * PUNTO BASE CARACTERIZADO
 * ========================================================= */

#define PWM_LEFT_BASE                         22.50f
#define PWM_RIGHT_BASE                        24.50f

#define PWM_LEFT_MIN                          22.00f
#define PWM_LEFT_MAX                          28.50f

#define PWM_RIGHT_MIN                         23.80f
#define PWM_RIGHT_MAX                         30.50f

/* =========================================================
 * ARRANQUE
 * ========================================================= */

#define STARTUP_PWM_LEFT                      23.50f
#define STARTUP_PWM_RIGHT                     26.00f
#define STARTUP_DURATION_MS                   400U

#define WAIT_PWM_LEFT                         22.50f
#define WAIT_PWM_RIGHT                        24.50f

/* =========================================================
 * CONTROL PID NORMAL
 * ========================================================= */

#define CONTROL_KP                            0.80f
#define CONTROL_KI                            0.03f
#define CONTROL_KD                            0.02f

#define CONTROL_INTEGRAL_MAX_PERCENT          4.00f
#define CONTROL_OUTPUT_MAX_PERCENT            5.00f

/* =========================================================
 * MODO ALTO POSITIVO
 * ========================================================= */

#define HIGH_POSITIVE_CONTROL_KP              1.20f
#define HIGH_POSITIVE_CONTROL_KI              0.06f
#define HIGH_POSITIVE_CONTROL_KD              0.03f

#define HIGH_POSITIVE_INTEGRAL_MAX_PERCENT    7.00f
#define HIGH_POSITIVE_OUTPUT_MAX_PERCENT      10.50f

#define HIGH_POSITIVE_PWM_RIGHT_BASE          24.50f
#define HIGH_POSITIVE_PWM_LEFT_BASE           22.00f

#define HIGH_POSITIVE_PWM_LEFT_MIN            22.00f
#define HIGH_POSITIVE_PWM_RIGHT_MAX           45.00f

/* =========================================================
 * MODO ALTO NEGATIVO
 * ========================================================= */

#define HIGH_NEGATIVE_CONTROL_KP              1.00f
#define HIGH_NEGATIVE_CONTROL_KI              0.06f
#define HIGH_NEGATIVE_CONTROL_KD              0.03f

#define HIGH_NEGATIVE_INTEGRAL_MAX_PERCENT    4.00f
#define HIGH_NEGATIVE_OUTPUT_MAX_PERCENT      7.00f

#define HIGH_NEGATIVE_PWM_LEFT_BASE           22.50f
#define HIGH_NEGATIVE_PWM_RIGHT_BASE          23.80f

#define HIGH_NEGATIVE_PWM_LEFT_MAX            29.50f
#define HIGH_NEGATIVE_PWM_RIGHT_MIN           23.80f

/* =========================================================
 * CAMBIO DE MODO POR REFERENCIA
 * ========================================================= */

#define HIGH_MODE_ENTER_DEG                   24.00f
#define HIGH_MODE_EXIT_DEG                    22.00f

/* =========================================================
 * LIMITADOR DE PENDIENTE
 * ========================================================= */

#define PWM_SLEW_MAX_PERCENT_PER_CYCLE        0.50f

/* =========================================================
 * ZONA MUERTA
 * ========================================================= */

#define ANGLE_DEADBAND_DEG                    0.05f

/* =========================================================
 * EMERGENCIA
 * ========================================================= */

#define EMERGENCY_NEGATIVE_ANGLE_DEG         -42.00f
#define EMERGENCY_POSITIVE_ANGLE_DEG          42.00f

#define EMERGENCY_DIFFERENTIAL_PERCENT        10.00f

#define EMERGENCY_POSITIVE_LEFT               \
    (PWM_LEFT_BASE -                          \
    (EMERGENCY_DIFFERENTIAL_PERCENT * 0.5f))

#define EMERGENCY_POSITIVE_RIGHT              \
    (PWM_RIGHT_BASE +                         \
    (EMERGENCY_DIFFERENTIAL_PERCENT * 0.5f))

#define EMERGENCY_NEGATIVE_LEFT               \
    (PWM_LEFT_BASE +                          \
    (EMERGENCY_DIFFERENTIAL_PERCENT * 0.5f))

#define EMERGENCY_NEGATIVE_RIGHT              \
    (PWM_RIGHT_BASE -                         \
    (EMERGENCY_DIFFERENTIAL_PERCENT * 0.5f))

#define EMERGENCY_RELEASE_ANGLE_DEG           38.00f

/* =========================================================
 * TEMPORIZACIÓN Y FILTROS
 * ========================================================= */

#define CONTROL_PERIOD_MS                    40U

#define REFERENCE_RAMP_DPS                   1.50f

#define ANGLE_FILTER_ALPHA                   0.40f
#define VELOCITY_FILTER_ALPHA                0.30f

#define VELOCITY_WINDOW_SAMPLES              3U

/* =========================================================
 * CENTRADO
 * ========================================================= */

#define CENTER_TOLERANCE_DEG                 0.30f
#define CENTER_VALID_READINGS                5U
#define CENTER_SAMPLE_TIME_MS                200U

#define RUNNING_CENTER_TOLERANCE_DEG         0.40f
#define RUNNING_CENTER_VALID_READINGS        5U
#define RUNNING_CENTER_SAMPLE_TIME_MS        150U

/* =========================================================
 * SEGURIDAD
 * ========================================================= */

#define SAFETY_ANGLE_MIN_DEG                -55.00f
#define SAFETY_ANGLE_MAX_DEG                 55.00f

/*
 * La referencia de visión se limita al rango
 * mecánico caracterizado.
 */
#define CONTROL_REFERENCE_MIN_DEG           -40.00f
#define CONTROL_REFERENCE_MAX_DEG            40.00f

/*
 * Tiempo máximo permitido para considerar vigente
 * una medición del ADC.
 */
#define ADC_MEASUREMENT_TIMEOUT_US           200000LL

/* =========================================================
 * TIPOS
 * ========================================================= */

typedef enum
{
    STATE_NORMAL = 0,
    STATE_EMERGENCY_POSITIVE,
    STATE_EMERGENCY_NEGATIVE

} control_state_t;

typedef enum
{
    OPERATING_MODE_NORMAL = 0,
    OPERATING_MODE_HIGH_POSITIVE,
    OPERATING_MODE_HIGH_NEGATIVE

} operating_mode_t;

typedef struct
{
    float outer_integral;
    float inner_integral;

    float pwm_left_prev;
    float pwm_right_prev;

} cascade_state_t;

/* =========================================================
 * FUNCIONES GENERALES
 * ========================================================= */

static float clamp_float(
    float value,
    float minimum,
    float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }

    if (value > maximum)
    {
        return maximum;
    }

    return value;
}

static bool safety_ok(
    float angle)
{
    return
        (angle > SAFETY_ANGLE_MIN_DEG) &&
        (angle < SAFETY_ANGLE_MAX_DEG);
}

/* =========================================================
 * OBTENER ADC MÁS RECIENTE
 * ========================================================= */

static bool get_latest_angle(
    app_adc_measurement_t *measurement)
{
    if (measurement == NULL)
    {
        return false;
    }

    if (app_adc_get_latest(
            measurement) != ESP_OK)
    {
        return false;
    }

    if (!measurement->valid)
    {
        return false;
    }

    const int64_t age_us =
        esp_timer_get_time() -
        measurement->timestamp_us;

    if (age_us >
        ADC_MEASUREMENT_TIMEOUT_US)
    {
        return false;
    }

    return true;
}

/* =========================================================
 * ESPERAR CENTRO CON MOTORES APAGADOS
 * ========================================================= */

static bool wait_center_motors_off(void)
{
    uint32_t valid_readings = 0U;

    app_motor_stop();

    while (valid_readings <
           CENTER_VALID_READINGS)
    {
        app_adc_measurement_t measurement;

        if (!get_latest_angle(
                &measurement))
        {
            valid_readings = 0U;

            vTaskDelay(
                pdMS_TO_TICKS(
                    CENTER_SAMPLE_TIME_MS
                )
            );

            continue;
        }

        /*
         * Se usa el ángulo crudo convertido porque el
         * controlador original aplicaba posteriormente
         * su propio filtro.
         */
        const float angle =
            measurement.raw_angle_deg;

        if (fabsf(angle) <=
            CENTER_TOLERANCE_DEG)
        {
            valid_readings++;
        }
        else
        {
            valid_readings = 0U;
        }

        vTaskDelay(
            pdMS_TO_TICKS(
                CENTER_SAMPLE_TIME_MS
            )
        );
    }

    return true;
}

/* =========================================================
 * ARRANQUE Y VALIDACIÓN
 * ========================================================= */

static bool startup_and_validate(void)
{
    app_motor_set_percent(
        STARTUP_PWM_LEFT,
        STARTUP_PWM_RIGHT
    );

    const int64_t start_us =
        esp_timer_get_time();

    while ((esp_timer_get_time() -
            start_us) <
           ((int64_t)
            STARTUP_DURATION_MS *
            1000LL))
    {
        app_adc_measurement_t measurement;

        if (!get_latest_angle(
                &measurement))
        {
            app_motor_stop();
            return false;
        }

        if (!safety_ok(
                measurement.raw_angle_deg))
        {
            app_motor_stop();
            return false;
        }

        vTaskDelay(
            pdMS_TO_TICKS(
                CONTROL_PERIOD_MS
            )
        );
    }

    app_motor_set_percent(
        WAIT_PWM_LEFT,
        WAIT_PWM_RIGHT
    );

    uint32_t valid_readings = 0U;

    while (valid_readings <
           RUNNING_CENTER_VALID_READINGS)
    {
        app_adc_measurement_t measurement;

        if (!get_latest_angle(
                &measurement))
        {
            valid_readings = 0U;

            vTaskDelay(
                pdMS_TO_TICKS(
                    RUNNING_CENTER_SAMPLE_TIME_MS
                )
            );

            continue;
        }

        const float angle =
            measurement.raw_angle_deg;

        if (!safety_ok(angle))
        {
            app_motor_stop();
            return false;
        }

        if (fabsf(angle) <=
            RUNNING_CENTER_TOLERANCE_DEG)
        {
            valid_readings++;
        }
        else
        {
            valid_readings = 0U;
        }

        vTaskDelay(
            pdMS_TO_TICKS(
                RUNNING_CENTER_SAMPLE_TIME_MS
            )
        );
    }

    return true;
}

/* =========================================================
 * RAMPA DE REFERENCIA
 * ========================================================= */

static float update_reference(
    float current_reference,
    float target_reference)
{
    const float maximum_step =
        REFERENCE_RAMP_DPS *
        ((float)CONTROL_PERIOD_MS /
         1000.0f);

    const float difference =
        target_reference -
        current_reference;

    if (difference >
        maximum_step)
    {
        current_reference +=
            maximum_step;
    }
    else if (difference <
             -maximum_step)
    {
        current_reference -=
            maximum_step;
    }
    else
    {
        current_reference =
            target_reference;
    }

    return current_reference;
}

/* =========================================================
 * VELOCIDAD ANGULAR
 * ========================================================= */

static float calculate_window_velocity(
    float current_angle,
    int64_t current_time_us,
    float *angle_history,
    int64_t *time_history,
    size_t *history_index,
    size_t *history_count)
{
    float velocity = 0.0f;

    if (*history_count >=
        VELOCITY_WINDOW_SAMPLES)
    {
        const float old_angle =
            angle_history[
                *history_index
            ];

        const int64_t old_time =
            time_history[
                *history_index
            ];

        const float dt =
            (float)(
                current_time_us -
                old_time
            ) /
            1000000.0f;

        if (dt > 0.0f)
        {
            velocity =
                (current_angle -
                 old_angle) /
                dt;
        }
    }

    angle_history[
        *history_index
    ] = current_angle;

    time_history[
        *history_index
    ] = current_time_us;

    *history_index =
        (*history_index + 1U) %
        VELOCITY_WINDOW_SAMPLES;

    if (*history_count <
        VELOCITY_WINDOW_SAMPLES)
    {
        (*history_count)++;
    }

    return velocity;
}

/* =========================================================
 * MODO DE OPERACIÓN
 * ========================================================= */

static operating_mode_t update_operating_mode(
    operating_mode_t current_mode,
    float reference_deg)
{
    switch (current_mode)
    {
        case OPERATING_MODE_NORMAL:
        {
            if (reference_deg >=
                HIGH_MODE_ENTER_DEG)
            {
                return
                    OPERATING_MODE_HIGH_POSITIVE;
            }

            if (reference_deg <=
                -HIGH_MODE_ENTER_DEG)
            {
                return
                    OPERATING_MODE_HIGH_NEGATIVE;
            }

            return
                OPERATING_MODE_NORMAL;
        }

        case OPERATING_MODE_HIGH_POSITIVE:
        {
            if (reference_deg <=
                -HIGH_MODE_ENTER_DEG)
            {
                return
                    OPERATING_MODE_HIGH_NEGATIVE;
            }

            if (reference_deg <=
                HIGH_MODE_EXIT_DEG)
            {
                return
                    OPERATING_MODE_NORMAL;
            }

            return
                OPERATING_MODE_HIGH_POSITIVE;
        }

        case OPERATING_MODE_HIGH_NEGATIVE:
        {
            if (reference_deg >=
                HIGH_MODE_ENTER_DEG)
            {
                return
                    OPERATING_MODE_HIGH_POSITIVE;
            }

            if (reference_deg >=
                -HIGH_MODE_EXIT_DEG)
            {
                return
                    OPERATING_MODE_NORMAL;
            }

            return
                OPERATING_MODE_HIGH_NEGATIVE;
        }

        default:
        {
            return
                OPERATING_MODE_NORMAL;
        }
    }
}

/* =========================================================
 * REINICIO DEL CONTROL
 * ========================================================= */

static void cascade_control_reset(
    cascade_state_t *cascade,
    float pwm_left_initial,
    float pwm_right_initial)
{
    cascade->outer_integral = 0.0f;
    cascade->inner_integral = 0.0f;

    cascade->pwm_left_prev =
        pwm_left_initial;

    cascade->pwm_right_prev =
        pwm_right_initial;
}

/* =========================================================
 * LIMITADOR DE PENDIENTE
 * ========================================================= */

static float slew_limit(
    float target,
    float previous,
    float maximum_step)
{
    float difference =
        target -
        previous;

    if (difference >
        maximum_step)
    {
        difference =
            maximum_step;
    }
    else if (difference <
             -maximum_step)
    {
        difference =
            -maximum_step;
    }

    return previous +
        difference;
}

/* =========================================================
 * ACTUALIZACIÓN PID
 * ========================================================= */

static void cascade_control_update(
    cascade_state_t *cascade,
    operating_mode_t operating_mode,
    float angle_error,
    float filtered_velocity,
    float dt_s,
    float *pwm_left,
    float *pwm_right)
{
    float active_kp =
        CONTROL_KP;

    float active_ki =
        CONTROL_KI;

    float active_kd =
        CONTROL_KD;

    float active_integral_max =
        CONTROL_INTEGRAL_MAX_PERCENT;

    float active_output_max =
        CONTROL_OUTPUT_MAX_PERCENT;

    if (operating_mode ==
        OPERATING_MODE_HIGH_POSITIVE)
    {
        active_kp =
            HIGH_POSITIVE_CONTROL_KP;

        active_ki =
            HIGH_POSITIVE_CONTROL_KI;

        active_kd =
            HIGH_POSITIVE_CONTROL_KD;

        active_integral_max =
            HIGH_POSITIVE_INTEGRAL_MAX_PERCENT;

        active_output_max =
            HIGH_POSITIVE_OUTPUT_MAX_PERCENT;
    }
    else if (operating_mode ==
             OPERATING_MODE_HIGH_NEGATIVE)
    {
        active_kp =
            HIGH_NEGATIVE_CONTROL_KP;

        active_ki =
            HIGH_NEGATIVE_CONTROL_KI;

        active_kd =
            HIGH_NEGATIVE_CONTROL_KD;

        active_integral_max =
            HIGH_NEGATIVE_INTEGRAL_MAX_PERCENT;

        active_output_max =
            HIGH_NEGATIVE_OUTPUT_MAX_PERCENT;
    }

    cascade->outer_integral =
        clamp_float(
            cascade->outer_integral,
            -active_integral_max,
            active_integral_max
        );

    float effective_error =
        angle_error;

    if (fabsf(effective_error) <
        ANGLE_DEADBAND_DEG)
    {
        effective_error = 0.0f;
    }

    float integral_candidate =
        cascade->outer_integral +
        (active_ki *
         effective_error *
         dt_s);

    integral_candidate =
        clamp_float(
            integral_candidate,
            -active_integral_max,
            active_integral_max
        );

    const float provisional_output =
        (active_kp *
         effective_error) +
        integral_candidate -
        (active_kd *
         filtered_velocity);

    const bool saturated_high =
        provisional_output >
        active_output_max;

    const bool saturated_low =
        provisional_output <
        -active_output_max;

    if ((!saturated_high &&
         !saturated_low) ||
        (saturated_high &&
         effective_error < 0.0f) ||
        (saturated_low &&
         effective_error > 0.0f))
    {
        cascade->outer_integral =
            integral_candidate;
    }

    float diff_output =
        (active_kp *
         effective_error) +
        cascade->outer_integral -
        (active_kd *
         filtered_velocity);

    diff_output =
        clamp_float(
            diff_output,
            -active_output_max,
            active_output_max
        );

    cascade->inner_integral = 0.0f;

    float active_pwm_left_base =
        PWM_LEFT_BASE;

    float active_pwm_right_base =
        PWM_RIGHT_BASE;

    if (operating_mode ==
        OPERATING_MODE_HIGH_POSITIVE)
    {
        active_pwm_left_base =
            HIGH_POSITIVE_PWM_LEFT_BASE;

        active_pwm_right_base =
            HIGH_POSITIVE_PWM_RIGHT_BASE;
    }
    else if (operating_mode ==
             OPERATING_MODE_HIGH_NEGATIVE)
    {
        active_pwm_left_base =
            HIGH_NEGATIVE_PWM_LEFT_BASE;

        active_pwm_right_base =
            HIGH_NEGATIVE_PWM_RIGHT_BASE;
    }

    float target_left =
        active_pwm_left_base;

    float target_right =
        active_pwm_right_base;

    if (diff_output > 0.0f)
    {
        target_right =
            active_pwm_right_base +
            diff_output;
    }
    else if (diff_output < 0.0f)
    {
        target_left =
            active_pwm_left_base -
            diff_output;
    }

    *pwm_left =
        slew_limit(
            target_left,
            cascade->pwm_left_prev,
            PWM_SLEW_MAX_PERCENT_PER_CYCLE
        );

    *pwm_right =
        slew_limit(
            target_right,
            cascade->pwm_right_prev,
            PWM_SLEW_MAX_PERCENT_PER_CYCLE
        );

    cascade->pwm_left_prev =
        *pwm_left;

    cascade->pwm_right_prev =
        *pwm_right;
}

/* =========================================================
 * TAREA DE CONTROL
 * ========================================================= */

void app_control_task(void *pvParameters)
{
    (void)pvParameters;

    if (app_motor_init() != ESP_OK)
    {
        vTaskDelete(NULL);
        return;
    }

    app_motor_arm();

    if (!wait_center_motors_off())
    {
        app_motor_stop();
        vTaskDelete(NULL);
        return;
    }

    if (!startup_and_validate())
    {
        app_motor_stop();
        vTaskDelete(NULL);
        return;
    }

    app_adc_measurement_t initial_measurement;

    while (!get_latest_angle(
                &initial_measurement))
    {
        app_motor_stop();

        vTaskDelay(
            pdMS_TO_TICKS(20)
        );
    }

    float filtered_angle =
        initial_measurement.raw_angle_deg;

    float filtered_velocity = 0.0f;

    /*
     * El sistema comienza con referencia de seguridad
     * en cero hasta que TaskReference publique otra.
     */
    float target_reference = 0.0f;
    float ramped_reference = 0.0f;

    float angle_history[
        VELOCITY_WINDOW_SAMPLES
    ];

    int64_t time_history[
        VELOCITY_WINDOW_SAMPLES
    ];

    const int64_t initial_time_us =
        esp_timer_get_time();

    for (size_t index = 0U;
         index < VELOCITY_WINDOW_SAMPLES;
         index++)
    {
        angle_history[index] =
            filtered_angle;

        time_history[index] =
            initial_time_us;
    }

    size_t history_index = 0U;
    size_t history_count = 0U;

    cascade_state_t cascade;

    cascade_control_reset(
        &cascade,
        PWM_LEFT_BASE,
        PWM_RIGHT_BASE
    );

    control_state_t state =
        STATE_NORMAL;

    operating_mode_t operating_mode =
        OPERATING_MODE_NORMAL;

    TickType_t last_wake_time =
        xTaskGetTickCount();

    while (true)
    {
        /*
         * Leer sin bloquear la referencia más reciente.
         *
         * Si no hay una referencia nueva, se conserva
         * la anterior.
         */
        app_control_reference_t reference_message;

        const esp_err_t reference_status =
            app_reference_receive(
                &reference_message,
                0U
            );

        if ((reference_status == ESP_OK) &&
            reference_message.command_valid)
        {
            target_reference =
                clamp_float(
                    (float)
                    reference_message.reference_deg,
                    CONTROL_REFERENCE_MIN_DEG,
                    CONTROL_REFERENCE_MAX_DEG
                );
        }

        app_adc_measurement_t measurement;

        if (!get_latest_angle(
                &measurement))
        {
            /*
             * Si la medición dejó de actualizarse,
             * se apagan inmediatamente los motores.
             */
            app_motor_stop();

            cascade_control_reset(
                &cascade,
                PWM_LEFT_BASE,
                PWM_RIGHT_BASE
            );

            vTaskDelayUntil(
                &last_wake_time,
                pdMS_TO_TICKS(
                    CONTROL_PERIOD_MS
                )
            );

            continue;
        }

        const int64_t current_time_us =
            esp_timer_get_time();

        const float raw_angle =
            measurement.raw_angle_deg;

        filtered_angle =
            (ANGLE_FILTER_ALPHA *
             raw_angle) +
            ((1.0f -
              ANGLE_FILTER_ALPHA) *
             filtered_angle);

        if (!safety_ok(raw_angle))
        {
            app_motor_stop();

            cascade_control_reset(
                &cascade,
                PWM_LEFT_BASE,
                PWM_RIGHT_BASE
            );

            vTaskDelayUntil(
                &last_wake_time,
                pdMS_TO_TICKS(
                    CONTROL_PERIOD_MS
                )
            );

            continue;
        }

        const float raw_velocity =
            calculate_window_velocity(
                filtered_angle,
                current_time_us,
                angle_history,
                time_history,
                &history_index,
                &history_count
            );

        filtered_velocity =
            (VELOCITY_FILTER_ALPHA *
             raw_velocity) +
            ((1.0f -
              VELOCITY_FILTER_ALPHA) *
             filtered_velocity);

        ramped_reference =
            update_reference(
                ramped_reference,
                target_reference
            );

        operating_mode =
            update_operating_mode(
                operating_mode,
                ramped_reference
            );

        const float error =
            ramped_reference -
            filtered_angle;

        const control_state_t previous_state =
            state;

        if (filtered_angle <=
            EMERGENCY_NEGATIVE_ANGLE_DEG)
        {
            state =
                STATE_EMERGENCY_POSITIVE;
        }
        else if (filtered_angle >=
                 EMERGENCY_POSITIVE_ANGLE_DEG)
        {
            state =
                STATE_EMERGENCY_NEGATIVE;
        }
        else if (state ==
                 STATE_EMERGENCY_POSITIVE)
        {
            if ((filtered_angle >=
                 -EMERGENCY_RELEASE_ANGLE_DEG) &&
                (filtered_velocity >= 0.0f))
            {
                state = STATE_NORMAL;
            }
        }
        else if (state ==
                 STATE_EMERGENCY_NEGATIVE)
        {
            if ((filtered_angle <=
                 EMERGENCY_RELEASE_ANGLE_DEG) &&
                (filtered_velocity <= 0.0f))
            {
                state = STATE_NORMAL;
            }
        }
        else
        {
            state = STATE_NORMAL;
        }

        if ((state != STATE_NORMAL) &&
            (previous_state == STATE_NORMAL))
        {
            cascade_control_reset(
                &cascade,
                PWM_LEFT_BASE,
                PWM_RIGHT_BASE
            );
        }

        float pwm_left =
            PWM_LEFT_BASE;

        float pwm_right =
            PWM_RIGHT_BASE;

        if (state ==
            STATE_EMERGENCY_POSITIVE)
        {
            pwm_left =
                EMERGENCY_POSITIVE_LEFT;

            pwm_right =
                EMERGENCY_POSITIVE_RIGHT;
        }
        else if (state ==
                 STATE_EMERGENCY_NEGATIVE)
        {
            pwm_left =
                EMERGENCY_NEGATIVE_LEFT;

            pwm_right =
                EMERGENCY_NEGATIVE_RIGHT;
        }
        else
        {
            cascade_control_update(
                &cascade,
                operating_mode,
                error,
                filtered_velocity,
                (float)CONTROL_PERIOD_MS /
                1000.0f,
                &pwm_left,
                &pwm_right
            );
        }

        float active_pwm_left_min =
            PWM_LEFT_MIN;

        float active_pwm_left_max =
            PWM_LEFT_MAX;

        float active_pwm_right_min =
            PWM_RIGHT_MIN;

        float active_pwm_right_max =
            PWM_RIGHT_MAX;

        if (state == STATE_NORMAL)
        {
            if (operating_mode ==
                OPERATING_MODE_HIGH_POSITIVE)
            {
                active_pwm_left_min =
                    HIGH_POSITIVE_PWM_LEFT_MIN;

                active_pwm_right_max =
                    HIGH_POSITIVE_PWM_RIGHT_MAX;
            }
            else if (operating_mode ==
                     OPERATING_MODE_HIGH_NEGATIVE)
            {
                active_pwm_left_max =
                    HIGH_NEGATIVE_PWM_LEFT_MAX;

                active_pwm_right_min =
                    HIGH_NEGATIVE_PWM_RIGHT_MIN;
            }
        }

        pwm_left =
            clamp_float(
                pwm_left,
                active_pwm_left_min,
                active_pwm_left_max
            );

        pwm_right =
            clamp_float(
                pwm_right,
                active_pwm_right_min,
                active_pwm_right_max
            );

        app_motor_set_percent(
            pwm_left,
            pwm_right
        );

        /*
         * No hay printf dentro del ciclo para evitar
         * alterar el periodo del controlador.
         */
        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(
                CONTROL_PERIOD_MS
            )
        );
    }
}