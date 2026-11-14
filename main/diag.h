#ifndef DIAG_H
#define DIAG_H

#include <stdint.h>
#include <esp_http_server.h>

/**
 * Diagnóstico de la cadena de control (para cazar los "golpes" en marcha atrás).
 *
 * Registra, sin afectar el control:
 *   - comandos de throttle que llegan por el WebSocket (app / web): cantidad,
 *     hueco máximo entre dos seguidos mientras el rover se mueve, cambios de
 *     signo bruscos y salto máximo entre comandos consecutivos;
 *   - cortes del failsafe de WiFi de 500 ms que FRENARON el rover (no los que
 *     disparan en reposo);
 *   - aperturas del WebSocket (reconexiones);
 *   - telemetría TM_STATE del Blackpill (1 Hz): enlace con el hover, flags de
 *     timeout/falla del hover y códigos de error de motor.
 * Más un registro de los últimos eventos con su hora relativa.
 *
 *   GET  /diag         página (se actualiza sola)
 *   GET  /diag/json    los mismos datos en JSON
 *   POST /diag/reset   pone todo en cero
 */
void diag_init(void);
void diag_register(httpd_handle_t server);

/* Ganchos (seguros desde cualquier tarea). */
void diag_on_throttle(int16_t left, int16_t right, const char *src);
void diag_on_stop(const char *src);
void diag_on_ws_open(void);
void diag_on_failsafe(uint32_t gap_ms, int16_t left, int16_t right);
void diag_on_uart_rx(const uint8_t *data, int len);   /* bytes crudos del Blackpill */

/* Telemetría compacta para la web de manejo (JSON, sin espacios). Devuelve el largo. */
int diag_tele_json(char *out, size_t n);

#endif
