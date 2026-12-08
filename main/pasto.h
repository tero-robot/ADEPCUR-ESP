#pragma once
/* ¿Qué parte de la imagen es pasto? Clasificador por color, sin dependencias del ESP
 * (se prueba en la PC: tests/test_pasto.c).
 *
 * La imagen se divide en una grilla fija de PASTO_COLS x PASTO_FILAS celdas. Un píxel
 * "es pasto" si su tono (H), saturación (S) y brillo (V) caen dentro de los umbrales;
 * una celda "no es pasto" si menos de `frac` % de sus píxeles lo son.
 *
 * Límites conocidos: una manguera verde es pasto; el pasto seco o con hojas no lo es. */
#include <stdbool.h>
#include <stdint.h>

#define PASTO_COLS   20
#define PASTO_FILAS  15
#define PASTO_BYTES  ((PASTO_COLS * PASTO_FILAS + 7) / 8)     /* 38: un bit por celda */

typedef struct {
    uint8_t h_min, h_max;   /* tono en grados/2 (0..179): rojo 0, amarillo 30, verde 60, celeste 90 */
    uint8_t s_min;          /* saturación mínima, 0..255: por debajo es gris (baldosa, cemento) */
    uint8_t v_min, v_max;   /* brillo, 0..255: por debajo es sombra negra, por arriba reflejo */
    uint8_t frac;           /* % de píxeles-pasto que necesita una celda para contar como pasto */
} pasto_cfg_t;

#define PASTO_CFG_DEF { .h_min = 20, .h_max = 85, .s_min = 45, .v_min = 35, .v_max = 255, .frac = 50 }

/** ¿Este color es pasto? r, g, b de 0 a 255. */
bool pasto_pixel(const pasto_cfg_t *c, unsigned r, unsigned g, unsigned b);

/** Clasifica una imagen RGB565 (cada píxel en 2 bytes, el bajo primero) de ancho x alto.
 *  celdas: PASTO_BYTES bytes; el bit (fila * PASTO_COLS + col), contando desde el bit 0 del
 *  primer byte, queda en 1 si esa celda NO es pasto. Devuelve el % de celdas que sí lo son. */
int pasto_clasificar(const pasto_cfg_t *c, const uint8_t *rgb565, int ancho, int alto, uint8_t *celdas);

/** celdas → texto hexadecimal (2 * PASTO_BYTES letras + el cero final). */
void pasto_hex(const uint8_t *celdas, char *out);
