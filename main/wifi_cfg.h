#ifndef WIFI_CFG_H
#define WIFI_CFG_H

#include <esp_http_server.h>

/**
 * WiFi del rover: AP propio SIEMPRE + cliente opcional de la red de la casa.
 *
 *  - AP `ROVER_WIFI` (192.168.4.1): siempre encendido, como hasta ahora. Es el
 *    camino de respaldo: si la red de la casa no está, cambió la clave o el
 *    router no anda, al rover se llega igual.
 *  - STA: si hay credenciales guardadas, se conecta a la red de la casa y
 *    reintenta solo cada 5 s si se corta. Se anuncia por mDNS como
 *    `rovercam.local`. Sin red guardada se conecta a la del oído (ADEPCUR_OIDO) y toma
 *    192.168.5.200, para que el oído la encuentre sin pasar por el router de la casa.
 *
 * Las credenciales se guardan en NVS (namespace "wifi_cfg"), nunca en el código.
 * Ojo: la NVS no está cifrada; quien tenga la placa en la mano puede leerla.
 *
 * Páginas (servidor del puerto 80):
 *   GET  /wifi          configuración: estado, escaneo, guardar, olvidar
 *   GET  /wifi/status   JSON con el estado de AP y STA
 *   GET  /wifi/scan     JSON con las redes visibles (bloquea ~2 s)
 *   POST /wifi/save     form: ssid, pass
 *   POST /wifi/forget   borra las credenciales y se desconecta
 */
void wifi_cfg_start(void);
void wifi_cfg_register(httpd_handle_t server);

#endif
