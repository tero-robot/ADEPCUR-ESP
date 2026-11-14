#ifndef FW_UPDATE_H
#define FW_UPDATE_H

#include <esp_http_server.h>

/**
 * Actualización por UART del firmware del Blackpill (fase 2) y de la placa del
 * hoverboard (fase 3), con el bootloader ADEPCUR-BOOT en cada una. Protocolo:
 * ADEPCUR-BOOT/doc/protocol.md.
 *
 *   POST /update/blackpill   rover-firmware.bin (-DUSE_BOOTLOADER=ON, 0x08004200)
 *   POST /update/hover       hover.bin (VARIANT_ADEPCUR con ADEPCUR_BOOT=1, 0x08002200)
 *   GET  /update/status      JSON {state, target, progress, msg}
 *
 * El .bin se guarda primero en la partición `fwstage` (así un bache de WiFi no
 * deja la placa a medias) y después una tarea propia lo manda: desarma, pausa
 * el tráfico normal de la UART y llega al bootloader de la placa:
 *   Blackpill: TC_BOOT_ENTER -> su bootloader.
 *   hover:     TC_HOVER_BRIDGE -> el Blackpill hace de puente de bytes, y por
 *              el puente RL_TC_BOOT_ENTER -> el hover salta a su bootloader.
 * Después BEGIN / WRITE x N / END / BOOT con ACK y reintentos, y al final
 * confirma por la telemetría del Blackpill que la app nueva arrancó.
 */
void fw_update_register(httpd_handle_t server);

#endif
