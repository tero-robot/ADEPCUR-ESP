#include "pasto.h"

#include <string.h>

bool pasto_pixel(const pasto_cfg_t *c, unsigned r, unsigned g, unsigned b)
{
    const unsigned max = r > g ? (r > b ? r : b) : (g > b ? g : b);
    const unsigned min = r < g ? (r < b ? r : b) : (g < b ? g : b);
    if (max < c->v_min || max > c->v_max || max == 0) {
        return false;
    }
    const unsigned d = max - min;
    if (d * 255u < (unsigned)c->s_min * max) {      /* saturación = 255 * d / max */
        return false;
    }
    if (d == 0) {
        return false;                               /* gris puro: sin tono */
    }
    int h;                                          /* grados / 2, como OpenCV */
    if (max == r) {
        h = (30 * ((int)g - (int)b)) / (int)d;
    } else if (max == g) {
        h = 60 + (30 * ((int)b - (int)r)) / (int)d;
    } else {
        h = 120 + (30 * ((int)r - (int)g)) / (int)d;
    }
    if (h < 0) {
        h += 180;
    }
    return h >= c->h_min && h <= c->h_max;
}

int pasto_clasificar(const pasto_cfg_t *c, const uint8_t *rgb565, int ancho, int alto, uint8_t *celdas)
{
    memset(celdas, 0, PASTO_BYTES);
    if (ancho < PASTO_COLS || alto < PASTO_FILAS) {
        return 0;
    }
    int de_pasto = 0;
    for (int fila = 0; fila < PASTO_FILAS; fila++) {
        const int y0 = fila * alto / PASTO_FILAS, y1 = (fila + 1) * alto / PASTO_FILAS;
        for (int col = 0; col < PASTO_COLS; col++) {
            const int x0 = col * ancho / PASTO_COLS, x1 = (col + 1) * ancho / PASTO_COLS;
            int si = 0;
            for (int y = y0; y < y1; y++) {
                const uint8_t *p = rgb565 + 2 * ((size_t)y * (size_t)ancho + (size_t)x0);
                for (int x = x0; x < x1; x++, p += 2) {
                    const unsigned v = (unsigned)p[0] | ((unsigned)p[1] << 8);
                    const unsigned r = (v >> 11) & 31u, g = (v >> 5) & 63u, b = v & 31u;
                    si += pasto_pixel(c, (r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2));
                }
            }
            const int total = (y1 - y0) * (x1 - x0);
            if (si * 100 >= (int)c->frac * total) {
                de_pasto++;
            } else {
                const int i = fila * PASTO_COLS + col;
                celdas[i >> 3] |= (uint8_t)(1u << (i & 7));
            }
        }
    }
    return de_pasto * 100 / (PASTO_COLS * PASTO_FILAS);
}

void pasto_hex(const uint8_t *celdas, char *out)
{
    static const char H[] = "0123456789abcdef";
    for (int i = 0; i < PASTO_BYTES; i++) {
        out[2 * i] = H[celdas[i] >> 4];
        out[2 * i + 1] = H[celdas[i] & 15];
    }
    out[2 * PASTO_BYTES] = 0;
}
