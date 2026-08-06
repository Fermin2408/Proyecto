#include <stdbool.h>
#include <stdint.h>

#include "app_motor.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/ledc.h"

/* =========================================================
 * CONFIGURACIÓN ESC
 * ========================================================= */

#define ESC_LEFT_GPIO             14
#define ESC_RIGHT_GPIO            21

#define ESC_LEFT_CHANNEL          LEDC_CHANNEL_1
#define ESC_RIGHT_CHANNEL         LEDC_CHANNEL_0

#define ESC_TIMER                 LEDC_TIMER_0
#define ESC_SPEED_MODE            LEDC_LOW_SPEED_MODE

#define ESC_FREQUENCY_HZ          50

#define ESC_DUTY_RESOLUTION       LEDC_TIMER_14_BIT
#define ESC_MAX_DUTY              16383UL

#define ESC_MIN_PULSE_US          1000.0f
#define ESC_MAX_PULSE_US          2000.0f
#define ESC_PERIOD_US             20000.0f

#define ESC_ARM_TIME_MS           5000U

static bool motor_initialized = false;

/* =========================================================
 * FUNCIONES INTERNAS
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

static uint32_t pulse_us_to_duty(
    float pulse_us)
{
    pulse_us = clamp_float(
        pulse_us,
        ESC_MIN_PULSE_US,
        ESC_MAX_PULSE_US
    );

    return (uint32_t)(
        (pulse_us / ESC_PERIOD_US) *
        (float)ESC_MAX_DUTY
    );
}

static float percent_to_pulse_us(
    float percent)
{
    percent = clamp_float(
        percent,
        0.0f,
        100.0f
    );

    return ESC_MIN_PULSE_US +
           ((percent / 100.0f) *
            (ESC_MAX_PULSE_US -
             ESC_MIN_PULSE_US));
}

static void esc_write_percent(
    ledc_channel_t channel,
    float percent)
{
    const float pulse_us =
        percent_to_pulse_us(percent);

    const uint32_t duty =
        pulse_us_to_duty(pulse_us);

    (void)ledc_set_duty(
        ESC_SPEED_MODE,
        channel,
        duty
    );

    (void)ledc_update_duty(
        ESC_SPEED_MODE,
        channel
    );
}

/* =========================================================
 * API PÚBLICA
 * ========================================================= */

esp_err_t app_motor_init(void)
{
    if (motor_initialized)
    {
        return ESP_OK;
    }

    const ledc_timer_config_t timer_config =
    {
        .speed_mode = ESC_SPEED_MODE,
        .duty_resolution = ESC_DUTY_RESOLUTION,
        .timer_num = ESC_TIMER,
        .freq_hz = ESC_FREQUENCY_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };

    esp_err_t status =
        ledc_timer_config(&timer_config);

    if (status != ESP_OK)
    {
        return status;
    }

    const ledc_channel_config_t left_config =
    {
        .gpio_num = ESC_LEFT_GPIO,
        .speed_mode = ESC_SPEED_MODE,
        .channel = ESC_LEFT_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = ESC_TIMER,
        .duty = pulse_us_to_duty(
            ESC_MIN_PULSE_US
        ),
        .hpoint = 0,
        .flags.output_invert = 0
    };

    status = ledc_channel_config(
        &left_config
    );

    if (status != ESP_OK)
    {
        return status;
    }

    const ledc_channel_config_t right_config =
    {
        .gpio_num = ESC_RIGHT_GPIO,
        .speed_mode = ESC_SPEED_MODE,
        .channel = ESC_RIGHT_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = ESC_TIMER,
        .duty = pulse_us_to_duty(
            ESC_MIN_PULSE_US
        ),
        .hpoint = 0,
        .flags.output_invert = 0
    };

    status = ledc_channel_config(
        &right_config
    );

    if (status != ESP_OK)
    {
        return status;
    }

    motor_initialized = true;

    app_motor_stop();

    return ESP_OK;
}

void app_motor_set_percent(
    float pwm_left,
    float pwm_right)
{
    if (!motor_initialized)
    {
        return;
    }

    esc_write_percent(
        ESC_LEFT_CHANNEL,
        pwm_left
    );

    esc_write_percent(
        ESC_RIGHT_CHANNEL,
        pwm_right
    );
}

void app_motor_stop(void)
{
    if (!motor_initialized)
    {
        return;
    }

    esc_write_percent(
        ESC_LEFT_CHANNEL,
        0.0f
    );

    esc_write_percent(
        ESC_RIGHT_CHANNEL,
        0.0f
    );
}

void app_motor_arm(void)
{
    if (!motor_initialized)
    {
        return;
    }

    app_motor_stop();

    vTaskDelay(
        pdMS_TO_TICKS(
            ESC_ARM_TIME_MS
        )
    );
}