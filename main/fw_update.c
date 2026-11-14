#include "fw_update.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "rover_cmd.h"
#include "rover_protocol.h"
#include "uart_link.h"

extern QueueHandle_t cmd_queue;   // main.c

/* ---- Protocolo de ADEPCUR-BOOT (espejo de core/include/boot/boot_proto.h) -- */
#define BOOT_TC_ENTER         0x20
#define BOOT_ENTER_KEY        0xB007ADE0u   /* app del Blackpill            */
#define HOVER_BOOT_ENTER_KEY  0xB007ADE2u   /* app del hover (roverlink)    */
#define TC_HOVER_BRIDGE       0x30          /* app del Blackpill: modo puente */
#define BOOT_REQ_PING         0x21
#define BOOT_REQ_BEGIN        0x22
#define BOOT_REQ_WRITE        0x23
#define BOOT_REQ_END          0x24
#define BOOT_REQ_BOOT         0x25
#define BOOT_RSP_ACK          0xA0
#define BOOT_RSP_INFO         0xA1
#define BOOT_PROTO_VERSION    1
#define BOOT_TARGET_BLACKPILL 1
#define BOOT_TARGET_HOVER     2
#define BOOT_WRITE_MAX        128
#define BOOT_OK               0
#define BOOT_ERR_OFFSET       5

#define TM_STATE              0x80
#define TM_STATE_HOVER_LINK   13            /* offset de hover_link en TM_STATE (fw >= 0.2.0) */

#define RX_CHUNK              4096

/* ---- Placas actualizables ------------------------------------------------- */
typedef struct {
    const char *name;          /* para mensajes y /update/status */
    uint8_t     target_id;     /* el que debe reportar el bootloader en INFO */
    uint32_t    app_base;      /* la app tiene que estar linkeada acá */
    uint32_t    app_end;
    uint32_t    ram_end;
    uint32_t    stage_off;     /* dónde se guarda en la partición fwstage */
    uint32_t    stage_size;
    bool        via_bridge;    /* el hover se alcanza a través del Blackpill */
} fw_target_t;

static const fw_target_t T_BLACKPILL = {
    .name = "Blackpill", .target_id = BOOT_TARGET_BLACKPILL,
    .app_base = 0x08004200u, .app_end = 0x08080000u, .ram_end = 0x20020000u,
    .stage_off = 0x0, .stage_size = 0x80000, .via_bridge = false,
};
static const fw_target_t T_HOVER = {
    .name = "hover", .target_id = BOOT_TARGET_HOVER,
    .app_base = 0x08002200u, .app_end = 0x08010000u, .ram_end = 0x2000C000u,
    .stage_off = 0x80000, .stage_size = 0x60000, .via_bridge = true,
};

/* ---- Estado visible desde /update/status --------------------------------- */
typedef enum { FWU_IDLE = 0, FWU_RUNNING, FWU_OK, FWU_ERROR } fwu_state_t;
static const char *const STATE_NAMES[] = {"idle", "running", "ok", "error"};

static struct {
    volatile fwu_state_t state;
    volatile int progress;      /* 0..100 */
    char msg[160];
    const fw_target_t *t;
    uint32_t size;
    uint32_t crc;
} s_st;

static bool s_began;   /* BEGIN aceptado: la app vieja ya se borró */

static void set_msg(const char *m)
{
    strncpy(s_st.msg, m, sizeof s_st.msg - 1);
    s_st.msg[sizeof s_st.msg - 1] = 0;
}

static void set_msgf(const char *fmt, const char *a)
{
    snprintf(s_st.msg, sizeof s_st.msg, fmt, a);
}

/* ---- CRC-32 (zlib), igual que boot_crc32 del bootloader -------------------- */
static uint32_t crc32_update(uint32_t crc, const uint8_t *d, size_t n)
{
    crc = ~crc;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int k = 0; k < 8; k++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    }
    return ~crc;
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* ---- Framing: envío y recepción de un frame ------------------------------- */
static void send_payload(const uint8_t *p, int len)
{
    uint8_t f[BOOT_WRITE_MAX + 16];
    f[0] = 0x40;
    f[1] = 0x3C;
    f[2] = (uint8_t)len;
    memcpy(&f[3], p, len);
    f[3 + len] = simpleprotocol_crc8(p, len);
    f[4 + len] = 0x0A;
    uart_link_send_raw(f, len + 5);
}

static void send_key_cmd(uint8_t op, uint32_t key)
{
    uint8_t p[5] = {op};
    put32(&p[1], key);
    send_payload(p, 5);
}

typedef struct {
    int state, len, idx;
    uint8_t buf[64];
} dec_t;

/* true cuando hay frame completo y válido en d->buf[0..len) */
static bool dec_push(dec_t *d, uint8_t b)
{
    switch (d->state) {
    case 0: if (b == 0x40) d->state = 1; break;
    case 1: d->state = (b == 0x3C) ? 2 : (b == 0x40 ? 1 : 0); break;
    case 2:
        if (b == 0 || b > sizeof d->buf) { d->state = 0; break; }
        d->len = b; d->idx = 0; d->state = 3; break;
    case 3:
        d->buf[d->idx++] = b;
        if (d->idx >= d->len) d->state = 4;
        break;
    case 4: d->state = (b == simpleprotocol_crc8(d->buf, d->len)) ? 5 : 0; break;
    case 5: d->state = 0; return b == 0x0A;
    }
    return false;
}

static dec_t s_dec;

static void rx_reset(void)
{
    uart_link_flush_rx();
    memset(&s_dec, 0, sizeof s_dec);
}

/* Espera un frame cuyo opcode sea `op`. Devuelve su largo o 0 si vence. */
static int recv_frame(uint8_t *out, int max, uint8_t op, int timeout_ms)
{
    const TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    uint8_t rx[64];
    while ((int32_t)(end - xTaskGetTickCount()) > 0) {
        int n = uart_link_read(rx, sizeof rx, 10);
        for (int i = 0; i < n; i++) {
            if (dec_push(&s_dec, rx[i]) && s_dec.buf[0] == op) {
                int len = s_dec.len < max ? s_dec.len : max;
                memcpy(out, s_dec.buf, len);
                return len;
            }
        }
    }
    return 0;
}

/* Manda un pedido y espera su ACK. true si llegó; status/arg devueltos. */
static bool request(const uint8_t *req, int len, int timeout_ms, int tries, uint8_t *status, uint32_t *arg)
{
    uint8_t rsp[16];
    for (int t = 0; t < tries; t++) {
        send_payload(req, len);
        int n;
        while ((n = recv_frame(rsp, sizeof rsp, BOOT_RSP_ACK, timeout_ms)) > 0) {
            if (n >= 7 && rsp[1] == req[0]) {   /* ACK de ESTE pedido (descarta ACKs viejos) */
                *status = rsp[2];
                *arg = get32(&rsp[3]);
                return true;
            }
        }
    }
    return false;
}

/* ---- Tarea de actualización ------------------------------------------------ */
static const esp_partition_t *stage_partition(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "fwstage");
}

static bool fail_msg(const char *m)
{
    set_msg(m);
    s_st.state = FWU_ERROR;
    return false;
}

/* Poner a la placa destino en su bootloader y esperar su INFO. */
static bool enter_bootloader(const fw_target_t *t, uint8_t *info)
{
    uint8_t req[1];
    if (t->via_bridge) {
        /* Blackpill en modo puente (desarma y deja de manejar el hover), y a
         * través del puente, el hover a su bootloader. */
        set_msg("Poniendo el Blackpill en modo puente...");
        send_key_cmd(TC_HOVER_BRIDGE, BOOT_ENTER_KEY);
        vTaskDelay(pdMS_TO_TICKS(300));
        rx_reset();
        set_msg("Pasando el hover a modo bootloader...");
        send_key_cmd(BOOT_TC_ENTER, HOVER_BOOT_ENTER_KEY);
    } else {
        set_msg("Reiniciando el Blackpill en modo bootloader...");
        send_key_cmd(BOOT_TC_ENTER, BOOT_ENTER_KEY);
    }
    vTaskDelay(pdMS_TO_TICKS(400));

    int n = 0;
    for (int tries = 0; tries < 25 && n == 0; tries++) {
        req[0] = BOOT_REQ_PING;
        send_payload(req, 1);
        n = recv_frame(info, 32, BOOT_RSP_INFO, 200);
    }
    if (n < 17) {
        if (t->via_bridge) {
            return fail_msg("El bootloader del hover no responde. ¿Tiene ADEPCUR-BOOT grabado? "
                            "¿El Blackpill tiene el firmware con modo puente (0.2.0+)? ¿Cable de sideboard?");
        }
        return fail_msg("El bootloader del Blackpill no responde. ¿Tiene ADEPCUR-BOOT grabado? "
                        "¿Está conectado el cable RX (GPIO3 <- PA9)?");
    }
    if (info[1] != BOOT_PROTO_VERSION) {
        return fail_msg("Respondió un bootloader de otra versión de protocolo");
    }
    if (info[2] != t->target_id) {
        if (t->via_bridge && info[2] == BOOT_TARGET_BLACKPILL) {
            /* El Blackpill estaba en SU bootloader (update anterior fallido): no
             * hay puente. Dejarlo arrancar su app si la tiene. */
            req[0] = BOOT_REQ_BOOT;
            send_payload(req, 1);
            return fail_msg("Contestó el bootloader del Blackpill, no el del hover: actualizá primero el Blackpill");
        }
        return fail_msg("Contestó el bootloader de otra placa");
    }
    return true;
}

static bool run_update(void)
{
    const fw_target_t *t = s_st.t;
    const esp_partition_t *part = stage_partition();
    const uint32_t size = s_st.size;
    uint8_t req[5 + BOOT_WRITE_MAX];
    uint8_t rsp[32];
    uint8_t st;
    uint32_t arg;

    /* 1. Motores: desarmar por el camino normal y dejar que salga el frame. */
    set_msg("Desarmando motores...");
    rover_cmd_msg_t disarm = {.cmd = CMD_DISARM};
    xQueueSend(cmd_queue, &disarm, pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(300));

    /* 2. Tomar el link y llegar al bootloader de la placa. */
    uart_link_pause(true);
    vTaskDelay(pdMS_TO_TICKS(150));
    rx_reset();
    if (!enter_bootloader(t, rsp)) {
        return false;
    }
    if (get32(&rsp[4]) < size) {
        set_msgf("La imagen no entra en la flash del %s", t->name);
        s_st.state = FWU_ERROR;
        return false;
    }

    /* 3. BEGIN (el Blackpill borra todo acá; el hover borra de a una página a
     *    medida que llegan los datos, para no dejar el puente en silencio). */
    set_msgf("Borrando flash del %s...", t->name);
    req[0] = BOOT_REQ_BEGIN;
    put32(&req[1], size);
    put32(&req[5], s_st.crc);
    if (!request(req, 9, 20000, 2, &st, &arg) || st != BOOT_OK) {
        return fail_msg("Falló el borrado de la flash (BEGIN)");
    }
    s_began = true;

    /* 4. WRITE de a 128 bytes, cada uno con ACK. */
    set_msgf("Grabando el %s...", t->name);
    uint32_t off = 0;
    int resyncs = 0;
    while (off < size) {
        const uint32_t chunk = (size - off) < BOOT_WRITE_MAX ? (size - off) : BOOT_WRITE_MAX;
        req[0] = BOOT_REQ_WRITE;
        put32(&req[1], off);
        if (esp_partition_read(part, t->stage_off + off, &req[5], chunk) != ESP_OK) {
            return fail_msg("No se pudo leer la imagen guardada en el ESP");
        }
        if (!request(req, 5 + (int)chunk, 500, 6, &st, &arg)) {
            return fail_msg("Se perdió la comunicación con el bootloader mientras grababa");
        }
        if (st == BOOT_OK) {
            off = arg;                      /* próximo offset que espera el bootloader */
        } else if (st == BOOT_ERR_OFFSET && arg <= size && ++resyncs < 20) {
            off = arg;                      /* resincronizar donde dice el bootloader */
        } else {
            char m[64];
            snprintf(m, sizeof m, "El bootloader rechazó un bloque (status %u)", st);
            return fail_msg(m);
        }
        s_st.progress = (int)((uint64_t)off * 100u / size);
    }

    /* 5. END: el bootloader recalcula el CRC32 sobre su flash y escribe el descriptor. */
    set_msg("Verificando...");
    req[0] = BOOT_REQ_END;
    if (!request(req, 1, 5000, 3, &st, &arg)) {
        return fail_msg("Sin respuesta al verificar (END)");
    }
    if (st != BOOT_OK || arg != s_st.crc) {
        return fail_msg("El CRC de la flash no coincide: la imagen no se marcó como válida");
    }

    /* 6. BOOT. */
    set_msg("Arrancando la app nueva...");
    req[0] = BOOT_REQ_BOOT;
    if (!request(req, 1, 1000, 3, &st, &arg) || st != BOOT_OK) {
        return fail_msg("El bootloader no aceptó arrancar la app");
    }

    /* 7. Confirmar que la app nueva anda, mirando la telemetría del Blackpill. */
    if (t->via_bridge) {
        /* El Blackpill sale del modo puente solo (reset) a los 3 s sin tráfico. */
        set_msg("Esperando que el Blackpill salga del modo puente...");
        vTaskDelay(pdMS_TO_TICKS(3800));
    } else {
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    rx_reset();
    uart_link_pause(false);               /* vuelve el tráfico normal (desarmado) */

    const TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(t->via_bridge ? 6000 : 3500);
    bool tm = false, hover_ok = false;
    while ((int32_t)(end - xTaskGetTickCount()) > 0 && !(tm && (hover_ok || !t->via_bridge))) {
        int n = recv_frame(rsp, sizeof rsp, TM_STATE, 1200);
        if (n > 0) {
            tm = true;
            if (n > TM_STATE_HOVER_LINK && rsp[TM_STATE_HOVER_LINK] == 1) {
                hover_ok = true;
            }
        }
    }
    if (!t->via_bridge) {
        set_msg(tm ? "Listo: el Blackpill arrancó con el firmware nuevo y manda telemetría."
                   : "Grabado y verificado, pero no llegó telemetría de la app en 3 s "
                     "(¿la app nueva arranca? ¿cable RX?).");
    } else if (hover_ok) {
        set_msg("Listo: el hover arrancó con el firmware nuevo y el Blackpill volvió a verlo.");
    } else if (tm) {
        set_msg("Grabado y verificado, pero el Blackpill no ve al hover (hover_link = 0). "
                "¿Arranca la app nueva? ¿Quedó encendida la placa?");
    } else {
        set_msg("Grabado y verificado, pero no llegó telemetría del Blackpill.");
    }
    s_st.progress = 100;
    s_st.state = FWU_OK;
    return true;
}

static void fwu_task(void *arg)
{
    (void)arg;
    s_began = false;
    if (!run_update() && s_began) {
        /* Falló después del BEGIN: la placa quedó en su bootloader sin app
         * válida. Está a salvo y esperando; se reintenta subiendo de nuevo. */
        char tail[80];
        snprintf(tail, sizeof tail, " — Reintentá: el %s espera en su bootloader.", s_st.t->name);
        strncat(s_st.msg, tail, sizeof s_st.msg - strlen(s_st.msg) - 1);
    }
    uart_link_pause(false);
    vTaskDelete(NULL);
}

/* ---- HTTP ------------------------------------------------------------------ */
static esp_err_t http_fail(httpd_req_t *req, const char *status, const char *msg)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t upload(httpd_req_t *req, const fw_target_t *t)
{
    if (s_st.state == FWU_RUNNING) {
        return http_fail(req, "409 Conflict", "Ya hay una actualización en curso");
    }
    const esp_partition_t *part = stage_partition();
    if (part == NULL) {
        return http_fail(req, "500 Internal Server Error", "Falta la partición fwstage (tabla de particiones vieja)");
    }
    const size_t len = req->content_len;
    if (len < 8 || len > t->app_end - t->app_base || len > t->stage_size) {
        return http_fail(req, "400 Bad Request", "Tamaño inválido para este firmware");
    }
    if (esp_partition_erase_range(part, t->stage_off, (len + 4095u) & ~4095u) != ESP_OK) {
        return http_fail(req, "500 Internal Server Error", "No se pudo borrar el área de staging");
    }

    char *buf = malloc(RX_CHUNK);
    if (buf == NULL) {
        return http_fail(req, "500 Internal Server Error", "Sin memoria");
    }
    size_t got = 0;
    uint32_t crc = 0;
    const char *err = NULL;
    while (got < len) {
        int n = httpd_req_recv(req, buf, (len - got) < RX_CHUNK ? (len - got) : RX_CHUNK);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (n <= 0) { err = "Se cortó la subida"; break; }
        if (esp_partition_write(part, t->stage_off + got, buf, n) != ESP_OK) {
            err = "Error escribiendo el área de staging";
            break;
        }
        crc = crc32_update(crc, (const uint8_t *)buf, n);
        got += n;
    }
    free(buf);
    if (err) {
        return http_fail(req, "400 Bad Request", err);
    }

    /* Tiene que ser una app de ESTA placa linkeada DETRÁS del bootloader: SP
     * inicial dentro de su RAM y Reset_Handler dentro de su zona de app. Así se
     * rechazan el .bin de la otra placa, el del ESP, o un build sin bootloader. */
    uint8_t vec[8];
    esp_partition_read(part, t->stage_off, vec, sizeof vec);
    const uint32_t sp = get32(vec), pc = get32(&vec[4]);
    if (!(sp > 0x20000000u && sp <= t->ram_end)) {
        return http_fail(req, "400 Bad Request", t->via_bridge
                         ? "No parece un firmware del hover (STM32F103)"
                         : "No parece un firmware del Blackpill (STM32F411)");
    }
    if (!((pc & 1u) && pc > t->app_base && pc < t->app_end)) {
        return http_fail(req, "400 Bad Request", t->via_bridge
                         ? "Este firmware no está compilado para el bootloader: make VARIANT=VARIANT_ADEPCUR (ADEPCUR_BOOT=1)"
                         : "Este firmware no está compilado para el bootloader: usá -DUSE_BOOTLOADER=ON");
    }

    s_st.t = t;
    s_st.size = len;
    s_st.crc = crc;
    s_st.progress = 0;
    set_msg("Imagen recibida, empezando...");
    s_st.state = FWU_RUNNING;
    if (xTaskCreate(fwu_task, "fw_update", 4096, NULL, 4, NULL) != pdPASS) {
        s_st.state = FWU_ERROR;
        return http_fail(req, "500 Internal Server Error", "No se pudo lanzar la tarea de update");
    }
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, "Imagen recibida y verificada, actualizando...");
}

static esp_err_t blackpill_post_handler(httpd_req_t *req) { return upload(req, &T_BLACKPILL); }
static esp_err_t hover_post_handler(httpd_req_t *req)     { return upload(req, &T_HOVER); }

static esp_err_t status_handler(httpd_req_t *req)
{
    char json[320];
    snprintf(json, sizeof json, "{\"state\":\"%s\",\"target\":\"%s\",\"progress\":%d,\"msg\":\"%s\"}",
             STATE_NAMES[s_st.state], s_st.t ? s_st.t->name : "", s_st.progress, s_st.msg);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

void fw_update_register(httpd_handle_t server)
{
    const httpd_uri_t bp = {.uri = "/update/blackpill", .method = HTTP_POST, .handler = blackpill_post_handler};
    const httpd_uri_t hv = {.uri = "/update/hover", .method = HTTP_POST, .handler = hover_post_handler};
    const httpd_uri_t stat = {.uri = "/update/status", .method = HTTP_GET, .handler = status_handler};
    httpd_register_uri_handler(server, &bp);
    httpd_register_uri_handler(server, &hv);
    httpd_register_uri_handler(server, &stat);
}
