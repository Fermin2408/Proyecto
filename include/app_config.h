#ifndef APP_CONFIG_H
#define APP_CONFIG_H

// =====================================================
// CONFIGURACIÓN WIFI
// =====================================================

#define WIFI_SSID      "MEGACABLE-F29F"
//#define WIFI_SSID      "ASUS_FERMIN"
#define WIFI_PASS      "bB2vk9Dy"
//#define WIFI_PASS      "123456789"
#define WIFI_CHANNEL   2

// =====================================================
// PINES DE LA CÁMARA OV3660
// =====================================================

#define CAM_PIN_PWDN   -1
#define CAM_PIN_RESET  -1
#define CAM_PIN_XCLK   15

#define CAM_PIN_SIOD   4
#define CAM_PIN_SIOC   5

#define CAM_PIN_D7     16
#define CAM_PIN_D6     17
#define CAM_PIN_D5     18
#define CAM_PIN_D4     12
#define CAM_PIN_D3     10
#define CAM_PIN_D2     8
#define CAM_PIN_D1     9
#define CAM_PIN_D0     11

#define CAM_PIN_VSYNC  6
#define CAM_PIN_HREF   7
#define CAM_PIN_PCLK   13

// =====================================================
// CONFIGURACIÓN DE IMAGEN
// =====================================================

#define CAMERA_JPEG_QUALITY 18

#endif