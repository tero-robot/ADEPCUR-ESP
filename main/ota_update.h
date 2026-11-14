#ifndef OTA_UPDATE_H
#define OTA_UPDATE_H

#include <esp_http_server.h>

/**
 * Actualización por WiFi del firmware del ESP (fase 1 del sistema de update).
 *
 *   GET  /update       página para subir el .bin (con barra de progreso)
 *   GET  /update/info  JSON: versión, slot corriendo, estado de confirmación
 *   POST /update/esp   cuerpo = el .bin crudo (application/octet-stream)
 *
 * Flujo: se desarman los motores, se graba el slot OTA que no está corriendo,
 * ESP-IDF valida la imagen (checksum + SHA-256), se marca como próximo arranque
 * y se reinicia. Con CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE la versión nueva
 * arranca "a prueba": recién se confirma cuando un navegador vuelve a pedir una
 * página (ota_update_confirm), lo que prueba que el WiFi y el servidor andan.
 * Si se reinicia antes de eso, el bootloader vuelve a la versión anterior.
 */
void ota_update_register(httpd_handle_t server);

/** Confirma la versión que está corriendo si estaba "a prueba". Idempotente y barata. */
void ota_update_confirm(void);

#endif
