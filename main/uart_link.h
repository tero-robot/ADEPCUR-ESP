#ifndef UART_LINK_H
#define UART_LINK_H

#include <stdbool.h>
#include <stdint.h>

/* UART0 (TX=GPIO1 -> Blackpill PA10, RX=GPIO3 <- Blackpill PA9), 115200 8N1. */
void uart_link_init(void);

/* Tráfico normal (rover_control_task). Se descarta en silencio mientras el
 * link está pausado por un update de firmware. */
void uart_link_send(const uint8_t *data, int len);

/* Para el updater de firmware: pausar el tráfico normal y hablar directo. */
void uart_link_pause(bool paused);
bool uart_link_is_paused(void);
void uart_link_send_raw(const uint8_t *data, int len);
/* Lee hasta `max` bytes, esperando a lo sumo `timeout_ms`. Devuelve los leídos (0 = nada). */
int  uart_link_read(uint8_t *buf, int max, int timeout_ms);
void uart_link_flush_rx(void);

#endif
