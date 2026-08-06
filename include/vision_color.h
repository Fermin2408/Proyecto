#ifndef VISION_COLOR_H
#define VISION_COLOR_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Representación HSV de un píxel.
 *
 * h: tonalidad, de 0 a 255.
 * s: saturación, de 0 a 255.
 * v: brillo, de 0 a 255.
 */
typedef struct
{
    uint8_t h;
    uint8_t s;
    uint8_t v;

} hsv_pixel_t;


/*
 * Convierte un píxel RGB888 al espacio HSV.
 */
void rgb_to_hsv(
    uint8_t red,
    uint8_t green,
    uint8_t blue,
    hsv_pixel_t *hsv
);


/*
 * Determina si un píxel puede considerarse blanco.
 *
 * Se acepta blanco puro, blanco grisáceo y blanco
 * afectado ligeramente por cambios de exposición.
 */
bool hsv_is_white(const hsv_pixel_t *hsv);

#endif