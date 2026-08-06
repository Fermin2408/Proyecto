#include <string.h>

#include "app_wifi.h"
#include "app_config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_err.h"

static EventGroupHandle_t wifi_event_group = NULL;

#define WIFI_CONNECTED_BIT BIT0

static void wifi_event_handler(
    void *arg,
    esp_event_base_t event_base,
    int32_t event_id,
    void *event_data)
{
    (void)arg;

    if ((event_base == WIFI_EVENT) &&
        (event_id == WIFI_EVENT_STA_START))
    {
        (void)esp_wifi_connect();
    }
    else if ((event_base == WIFI_EVENT) &&
             (event_id == WIFI_EVENT_STA_DISCONNECTED))
    {
        (void)esp_wifi_connect();
    }
    else if ((event_base == IP_EVENT) &&
             (event_id == IP_EVENT_STA_GOT_IP))
    {
        (void)event_data;

        if (wifi_event_group != NULL)
        {
            xEventGroupSetBits(
                wifi_event_group,
                WIFI_CONNECTED_BIT
            );
        }
    }
}

esp_err_t app_wifi_init(void)
{
    wifi_event_group =
        xEventGroupCreate();

    if (wifi_event_group == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t ret =
        nvs_flash_init();

    if ((ret == ESP_ERR_NVS_NO_FREE_PAGES) ||
        (ret == ESP_ERR_NVS_NEW_VERSION_FOUND))
    {
        ret = nvs_flash_erase();

        if (ret != ESP_OK)
        {
            return ret;
        }

        ret = nvs_flash_init();

        if (ret != ESP_OK)
        {
            return ret;
        }
    }
    else if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_netif_init();

    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_event_loop_create_default();

    if ((ret != ESP_OK) &&
        (ret != ESP_ERR_INVALID_STATE))
    {
        return ret;
    }

    esp_netif_t *sta_netif =
        esp_netif_create_default_wifi_sta();

    if (sta_netif == NULL)
    {
        return ESP_FAIL;
    }

    wifi_init_config_t cfg =
        WIFI_INIT_CONFIG_DEFAULT();

    ret = esp_wifi_init(&cfg);

    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_event_handler_register(
        WIFI_EVENT,
        ESP_EVENT_ANY_ID,
        &wifi_event_handler,
        NULL
    );

    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_event_handler_register(
        IP_EVENT,
        IP_EVENT_STA_GOT_IP,
        &wifi_event_handler,
        NULL
    );

    if (ret != ESP_OK)
    {
        return ret;
    }

    wifi_config_t wifi_config =
    {
        0
    };

    strncpy(
        (char *)wifi_config.sta.ssid,
        WIFI_SSID,
        sizeof(wifi_config.sta.ssid) - 1U
    );

    strncpy(
        (char *)wifi_config.sta.password,
        WIFI_PASS,
        sizeof(wifi_config.sta.password) - 1U
    );

    wifi_config.sta.threshold.authmode =
        WIFI_AUTH_WPA2_PSK;

    wifi_config.sta.scan_method =
        WIFI_FAST_SCAN;

    wifi_config.sta.sort_method =
        WIFI_CONNECT_AP_BY_SIGNAL;

    wifi_config.sta.channel =
        WIFI_CHANNEL;

    ret = esp_wifi_set_mode(
        WIFI_MODE_STA
    );

    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_wifi_set_config(
        WIFI_IF_STA,
        &wifi_config
    );

    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_wifi_start();

    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_wifi_set_ps(
        WIFI_PS_NONE
    );

    if (ret != ESP_OK)
    {
        return ret;
    }

    const EventBits_t bits =
        xEventGroupWaitBits(
            wifi_event_group,
            WIFI_CONNECTED_BIT,
            pdFALSE,
            pdTRUE,
            pdMS_TO_TICKS(15000U)
        );

    if ((bits & WIFI_CONNECTED_BIT) == 0U)
    {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}