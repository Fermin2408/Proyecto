#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "vision_color.h"

/*
 * Umbrales utilizados para detectar blanco.
 *
 * Un píxel blanco debe tener:
 *
 * - saturación baja;
 * - brillo alto.
 *
 * Estos valores son menos estrictos que los anteriores
 * para reducir pérdidas causadas por la autoexposición
 * y el balance automático de blancos de la cámara.
 */
#define WHITE_MAX_SATURATION 65U
#define WHITE_MIN_VALUE      180U


/*
 * Devuelve el valor máximo entre tres números.
 */
static uint8_t max_u8(
    uint8_t value_1,
    uint8_t value_2,
    uint8_t value_3)
{
    uint8_t maximum = value_1;

    if (value_2 > maximum)
    {
        maximum = value_2;
    }

    if (value_3 > maximum)
    {
        maximum = value_3;
    }

    return maximum;
}


/*
 * Devuelve el valor mínimo entre tres números.
 */
static uint8_t min_u8(
    uint8_t value_1,
    uint8_t value_2,
    uint8_t value_3)
{
    uint8_t minimum = value_1;

    if (value_2 < minimum)
    {
        minimum = value_2;
    }

    if (value_3 < minimum)
    {
        minimum = value_3;
    }

    return minimum;
}


/*
 * Convierte un píxel RGB888 al espacio HSV.
 *
 * Todas las salidas utilizan un intervalo de 0 a 255.
 *
 * Hue:
 *   0   a 255
 *
 * Saturation:
 *   0   a 255
 *
 * Value:
 *   0   a 255
 */
void rgb_to_hsv(
    uint8_t red,
    uint8_t green,
    uint8_t blue,
    hsv_pixel_t *hsv)
{
    if (hsv == NULL)
    {
        return;
    }

    uint8_t maximum =
        max_u8(red, green, blue);

    uint8_t minimum =
        min_u8(red, green, blue);

    uint8_t delta =
        maximum - minimum;

    /*
     * El brillo corresponde al canal RGB más alto.
     */
    hsv->v = maximum;

    /*
     * Si el máximo es cero, el píxel es negro.
     *
     * En este caso no existe saturación ni tonalidad.
     */
    if (maximum == 0U)
    {
        hsv->h = 0U;
        hsv->s = 0U;

        return;
    }

    /*
     * Calcular la saturación:
     *
     * S = delta / máximo
     *
     * Escalada al intervalo 0–255.
     */
    hsv->s =
        (uint8_t)(
            (
                (uint32_t)delta *
                255U
            ) /
            (uint32_t)maximum
        );

    /*
     * Si delta es cero, los tres canales RGB son iguales.
     *
     * Por lo tanto, el píxel pertenece a la escala de grises
     * y no tiene una tonalidad definida.
     */
    if (delta == 0U)
    {
        hsv->h = 0U;

        return;
    }

    /*
     * Se utiliza una variable con signo porque, durante
     * el cálculo de H, pueden aparecer valores negativos.
     */
    int32_t hue_scaled = 0;

    /*
     * El círculo HSV se divide originalmente en seis
     * sectores de 60 grados.
     *
     * Aquí se escala directamente al intervalo 0–255.
     */
    if (maximum == red)
    {
        hue_scaled =
            (
                43 *
                (
                    (int32_t)green -
                    (int32_t)blue
                )
            ) /
            (int32_t)delta;
    }
    else if (maximum == green)
    {
        hue_scaled =
            85 +
            (
                43 *
                (
                    (int32_t)blue -
                    (int32_t)red
                )
            ) /
            (int32_t)delta;
    }
    else
    {
        hue_scaled =
            171 +
            (
                43 *
                (
                    (int32_t)red -
                    (int32_t)green
                )
            ) /
            (int32_t)delta;
    }

    /*
     * Asegurar que Hue permanezca dentro de 0–255.
     */
    if (hue_scaled < 0)
    {
        hue_scaled += 256;
    }

    if (hue_scaled > 255)
    {
        hue_scaled -= 256;
    }

    hsv->h = (uint8_t)hue_scaled;
}


/*
 * Detecta píxeles blancos.
 *
 * Para detectar blanco no importa la tonalidad H.
 *
 * Únicamente se evalúan:
 *
 * - saturación baja;
 * - brillo alto.
 */
bool hsv_is_white(const hsv_pixel_t *hsv)
{
    if (hsv == NULL)
    {
        return false;
    }

    if (
        hsv->s <= WHITE_MAX_SATURATION &&
        hsv->v >= WHITE_MIN_VALUE
    )
    {
        return true;
    }

    return false;
}