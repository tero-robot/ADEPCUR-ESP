/* Prueba en la PC del clasificador de pasto (main/pasto.c).
 *   python -m ziglang cc -std=c11 -Wall -Wextra -I main tests/test_pasto.c main/pasto.c -o test_pasto && ./test_pasto */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pasto.h"

static int fallas;
#define VER(c) do { if (!(c)) { printf("FALLA %s:%d  %s\n", __FILE__, __LINE__, #c); fallas++; } } while (0)

#define W 80
#define H 60
static uint8_t img[W * H * 2];

static void poner(int x, int y, unsigned r, unsigned g, unsigned b)
{
    const unsigned v = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
    img[2 * (y * W + x)] = (uint8_t)(v & 255u);
    img[2 * (y * W + x) + 1] = (uint8_t)(v >> 8);
}

static void llenar(int x0, int x1, unsigned r, unsigned g, unsigned b)
{
    for (int y = 0; y < H; y++) {
        for (int x = x0; x < x1; x++) {
            poner(x, y, r, g, b);
        }
    }
}

static int bit(const uint8_t *c, int fila, int col)
{
    const int i = fila * PASTO_COLS + col;
    return (c[i >> 3] >> (i & 7)) & 1;
}

int main(void)
{
    const pasto_cfg_t c = PASTO_CFG_DEF;
    uint8_t cel[PASTO_BYTES];

    /* colores sueltos */
    VER(pasto_pixel(&c, 60, 140, 40));          /* verde pasto */
    VER(pasto_pixel(&c, 120, 150, 50));         /* verde amarillento */
    VER(pasto_pixel(&c, 150, 140, 60));         /* pasto seco, amarillo verdoso */
    VER(!pasto_pixel(&c, 128, 128, 128));       /* cemento */
    VER(!pasto_pixel(&c, 200, 190, 180));       /* baldosa clara */
    VER(!pasto_pixel(&c, 170, 60, 40));         /* ladrillo */
    VER(!pasto_pixel(&c, 40, 80, 200));         /* juguete azul */
    VER(!pasto_pixel(&c, 10, 20, 8));           /* sombra negra */
    VER(!pasto_pixel(&c, 110, 80, 50));         /* tierra */
    VER(!pasto_pixel(&c, 0, 0, 0));

    /* todo pasto */
    llenar(0, W, 60, 140, 40);
    VER(pasto_clasificar(&c, img, W, H, cel) == 100);
    for (int i = 0; i < PASTO_BYTES; i++) VER(cel[i] == 0);

    /* mitad derecha de cemento: columnas 10..19 marcadas, 0..9 no */
    llenar(W / 2, W, 128, 128, 128);
    VER(pasto_clasificar(&c, img, W, H, cel) == 50);
    for (int f = 0; f < PASTO_FILAS; f++) {
        for (int col = 0; col < PASTO_COLS; col++) {
            VER(bit(cel, f, col) == (col >= 10));
        }
    }

    /* una pelota roja de 8 x 8 en (40..47, 20..27): celdas col 10-11, filas 5-6 */
    llenar(0, W, 60, 140, 40);
    for (int y = 20; y < 28; y++) for (int x = 40; x < 48; x++) poner(x, y, 220, 30, 30);
    VER(pasto_clasificar(&c, img, W, H, cel) == 100 * (300 - 4) / 300);
    VER(bit(cel, 5, 10) && bit(cel, 5, 11) && bit(cel, 6, 10) && bit(cel, 6, 11));
    VER(!bit(cel, 4, 10) && !bit(cel, 5, 9) && !bit(cel, 7, 11) && !bit(cel, 6, 12));

    /* una mancha chica (menos de media celda) no marca */
    llenar(0, W, 60, 140, 40);
    for (int y = 0; y < 2; y++) for (int x = 0; x < 3; x++) poner(x, y, 220, 30, 30);
    VER(pasto_clasificar(&c, img, W, H, cel) == 100);

    /* tamaño que no es múltiplo de la grilla (40 x 30 y 53 x 37) */
    llenar(0, W, 128, 128, 128);
    VER(pasto_clasificar(&c, img, 40, 30, cel) == 0);
    VER(pasto_clasificar(&c, img, 53, 37, cel) == 0);
    for (int i = 0; i < 300; i++) VER((cel[i >> 3] >> (i & 7)) & 1);
    VER(pasto_clasificar(&c, img, 10, 10, cel) == 0);   /* demasiado chica: no rompe */

    /* texto */
    char hex[2 * PASTO_BYTES + 1];
    memset(cel, 0, sizeof cel);
    cel[0] = 0xA5; cel[37] = 0x0F;
    pasto_hex(cel, hex);
    VER(strlen(hex) == 76 && strncmp(hex, "a5", 2) == 0 && strcmp(hex + 74, "0f") == 0);

    printf(fallas ? "test_pasto: %d FALLAS\n" : "test_pasto: OK\n", fallas);
    return fallas != 0;
}
