#include "web_server.h"
#include <esp_http_server.h>
#include <string.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_camera.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "rover_cmd.h"
#include "ota_update.h"
#include "fw_update.h"
#include "wifi_cfg.h"
#include "diag.h"
#include "lwip/sockets.h"
#include "img_converters.h"
#include "nvs.h"
#include "pasto.h"

// Cola global definida en main.c
extern QueueHandle_t cmd_queue;

/* Página de manejo estilo radiocontrol (main/www/manejo.html, incrustada al
 * compilar con EMBED_TXTFILES: termina en '\0'). */
extern const char manejo_html_start[] asm("_binary_manejo_html_start");

/* Control clásico (D-pad), queda en /clasico. */
static const char* HTML_CONTENT =
"<!DOCTYPE html><html lang='es'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width, initial-scale=1, maximum-scale=1, user-scalable=0'>"
"<title>Rover Control</title>"
"<style>"
"body { background: #0f172a; color: #f8fafc; font-family: 'Inter', sans-serif; text-align: center; touch-action: none; margin: 0; padding: 20px; }"
"h1 { margin-top: 10px; font-weight: 600; letter-spacing: 1px; color: #38bdf8; }"
".container { max-width: 400px; margin: 0 auto; }"
".stream { width: 100%; border-radius: 12px; margin-bottom: 20px; box-shadow: 0 8px 30px rgba(0,0,0,0.5); min-height: 200px; background: #1e293b; }"
".arm-btn { width: 100%; max-width: 200px; background: #e11d48; border: none; border-radius: 12px; color: #fff; font-size: 20px; font-weight: bold; padding: 20px; box-shadow: 0 4px 15px rgba(225, 29, 72, 0.4); margin-bottom: 40px; transition: all 0.2s; }"
".arm-btn:active { background: #be123c; transform: scale(0.95); }"
".grid { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 15px; align-items: center; justify-items: center; }"
".dir-btn { touch-action: none; width: 80px; height: 80px; background: rgba(56, 189, 248, 0.1); border: 2px solid #38bdf8; border-radius: 20px; color: #38bdf8; font-size: 32px; display: flex; align-items: center; justify-content: center; box-shadow: 0 4px 15px rgba(56, 189, 248, 0.15); transition: all 0.2s; user-select: none; }"
".dir-btn:active { background: #38bdf8; color: #0f172a; transform: scale(0.90); box-shadow: 0 0 20px rgba(56, 189, 248, 0.5); }"
".empty { visibility: hidden; }"
".speed { margin: 0 auto 30px; max-width: 280px; color: #94a3b8; }"
".speed input { width: 100%; accent-color: #38bdf8; }"
"#status { display: inline-block; width: 12px; height: 12px; border-radius: 50%; background: #e11d48; margin-left: 10px; }"
".connected { background: #10b981 !important; box-shadow: 0 0 10px #10b981; }"
"</style>"
"<script>"
"let ws = null;"
"function connect() {"
"  ws = new WebSocket('ws://' + window.location.host + '/ws');"
"  ws.onopen = () => document.getElementById('status').classList.add('connected');"
"  ws.onclose = () => { stopAll(); document.getElementById('status').classList.remove('connected'); setTimeout(connect, 1000); };"
"}"
"function snd(dir) { if(ws && ws.readyState === WebSocket.OPEN) ws.send(dir); }"
/* Las flechas mandan throttle proporcional ("T izq der", milli-unidades) escalado
 * por el control de velocidad, en vez del todo-o-nada de "fwd"/"rev" (±1000).
 * Los signos replican el mapeo fijo de rover_control_task (main.c), incluido el
 * giro intercambiado de izquierda/derecha por el cableado del chasis. */
"let spd = 30;"
"try { spd = parseInt(localStorage.getItem('spd')) || 30; } catch(e) {}"
"const DIRS = { up: [1, 1], dn: [-1, -1], lt: [1, -1], rt: [-1, 1] };"
"function thr(id) { const k = Math.round(spd * 10), d = DIRS[id]; return 'T ' + d[0] * k + ' ' + d[1] * k; }"
/* SEGURIDAD: una sola flecha activa a la vez, con UN temporizador. Antes había
 * un único `intv` global: con dos flechas apretadas (dos dedos, o el dedo
 * corriéndose de un botón a otro) o un touchend que no llegaba, el primer
 * setInterval quedaba huérfano mandando comandos para siempre -> el rover
 * seguía andando después de soltar, y dos temporizadores alternando
 * adelante/giro daban "golpes" (visto en /diag, 2026-11-09). Ahora:
 *  - Pointer Events + setPointerCapture: el botón recibe el "soltar" aunque el
 *    dedo se salga de él;
 *  - apretar otra flecha corta la anterior;
 *  - cualquier forma de soltar (pointerup/cancel, perder la captura, la pestaña
 *    pasa a segundo plano, la ventana pierde el foco, se cae el WebSocket)
 *    corta el envío y manda stop. */
"let active = null, timer = null;"
"function stopAll() {"
"  if (timer) { clearInterval(timer); timer = null; }"
"  if (active) { active = null; snd('stop'); }"
"}"
"function setupBtn(id) {"
"  let b = document.getElementById(id);"
"  b.addEventListener('pointerdown', function(e) {"
"    e.preventDefault();"
"    try { b.setPointerCapture(e.pointerId); } catch(err) {}"
"    stopAll();"
"    active = id; snd(thr(id));"
"    timer = setInterval(()=>{ if (active === id) snd(thr(id)); }, 100);" // 100ms vía WS es baratísimo
"  });"
"  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(function(ev) {"
"    b.addEventListener(ev, function() { if (active === id) stopAll(); });"
"  });"
"  b.addEventListener('contextmenu', function(e) { e.preventDefault(); });"
"}"
"window.addEventListener('blur', stopAll);"
"document.addEventListener('visibilitychange', function() { if (document.hidden) stopAll(); });"
"let armed = false;"
"window.onload = function() {"
"  document.getElementById('cam').src = 'http://' + location.hostname + ':81/stream';"
"  connect();"
"  setupBtn('up'); setupBtn('dn'); setupBtn('lt'); setupBtn('rt');"
"  let sl = document.getElementById('spd'), sv = document.getElementById('spdv');"
"  sl.value = spd; sv.textContent = spd + '%';"
"  sl.oninput = function() { spd = parseInt(sl.value); sv.textContent = spd + '%'; try { localStorage.setItem('spd', spd); } catch(e) {} };"
"  let armBtn = document.getElementById('arm');"
"  armBtn.onclick = function() {"
"    armed = !armed;"
"    snd(armed ? 'arm' : 'disarm');"
"    armBtn.textContent = armed ? 'DISARM MOTORS' : 'ARM MOTORS';"
"  };"
"};"
"</script></head><body>"
"<div class='container'>"
"<h1>ROVER <span id='status'></span></h1>"
"<img id='cam' class='stream' />"
"<button id='arm' class='arm-btn'>ARM MOTORS</button>"
"<div class='speed'>Velocidad: <b id='spdv'>30%</b><input type='range' id='spd' min='5' max='100' step='5' value='30'></div>"
"<div class='grid'>"
"<div class='empty'></div><div id='up' class='dir-btn'>&#8593;</div><div class='empty'></div>"
"<div id='lt' class='dir-btn'>&#8592;</div><div id='dn' class='dir-btn'>&#8595;</div><div id='rt' class='dir-btn'>&#8594;</div>"
"</div>"
"<p style='margin-top:30px'><a style='color:#94a3b8' href='/wifi'>WiFi</a> &middot; <a style='color:#94a3b8' href='/update'>Actualizar firmware</a></p>"
"</div>"
"</body></html>";

static esp_err_t root_get_handler(httpd_req_t *req) {
    ota_update_confirm();   // un navegador llegó: WiFi y servidor andan
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, manejo_html_start, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t clasico_get_handler(httpd_req_t *req) {
    ota_update_confirm();
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, HTML_CONTENT, HTTPD_RESP_USE_STRLEN);
}

/* Mandar cada paquete apenas se escribe, sin esperar a juntar más datos
 * (algoritmo de Nagle): los comandos y pings son de pocos bytes. */
static void sock_nodelay(httpd_req_t *req) {
    int fd = httpd_req_to_sockfd(req);
    int one = 1;
    if (fd >= 0) setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
}

#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
/* Con ?pasto=1 cada cuadro lleva además qué celdas no son pasto: "X-Pasto: <hex>;<% pasto>;<ms>". */
static const char* _STREAM_PART_PASTO = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Pasto: %s;%d;%d\r\n\r\n";

/* ---- pasto / no pasto --------------------------------------------------------
 * Umbrales del clasificador (pasto.h). Se cambian en caliente con GET /pasto?hmin=..&...
 * y quedan guardados con &guardar=1. Los lee la tarea del video: son bytes sueltos, no
 * hace falta candado. */
static pasto_cfg_t s_pasto = PASTO_CFG_DEF;
#define PASTO_DIV   4                       /* el cuadro se decodifica a 1/4: 320x240 -> 80x60 */
#define PASTO_MAX_W 80
#define PASTO_MAX_H 60

static void pasto_cargar(void)
{
    nvs_handle_t h;
    if (nvs_open("pasto", NVS_READONLY, &h) == ESP_OK) {
        pasto_cfg_t c;
        size_t n = sizeof c;
        if (nvs_get_blob(h, "cfg", &c, &n) == ESP_OK && n == sizeof c) {
            s_pasto = c;
        }
        nvs_close(h);
    }
}

static esp_err_t pasto_handler(httpd_req_t *req)
{
    char q[160], v[12];
    bool guardar = false;
    if (httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK) {
        static const char *const K[] = {"hmin", "hmax", "smin", "vmin", "vmax", "frac"};
        uint8_t *const P[] = {&s_pasto.h_min, &s_pasto.h_max, &s_pasto.s_min, &s_pasto.v_min, &s_pasto.v_max, &s_pasto.frac};
        static const int TOPE[] = {179, 179, 255, 255, 255, 100};
        for (int i = 0; i < 6; i++) {
            if (httpd_query_key_value(q, K[i], v, sizeof v) == ESP_OK) {
                int x = atoi(v);
                if (x < 0) x = 0;
                if (x > TOPE[i]) x = TOPE[i];
                *P[i] = (uint8_t)x;
            }
        }
        if (httpd_query_key_value(q, "def", v, sizeof v) == ESP_OK && atoi(v) == 1) {
            s_pasto = (pasto_cfg_t)PASTO_CFG_DEF;
        }
        guardar = httpd_query_key_value(q, "guardar", v, sizeof v) == ESP_OK && atoi(v) == 1;
    }
    bool guardado = false;
    if (guardar) {
        nvs_handle_t h;
        if (nvs_open("pasto", NVS_READWRITE, &h) == ESP_OK) {
            guardado = nvs_set_blob(h, "cfg", &s_pasto, sizeof s_pasto) == ESP_OK && nvs_commit(h) == ESP_OK;
            nvs_close(h);
        }
    }
    char j[200];
    snprintf(j, sizeof j, "{\"hmin\":%u,\"hmax\":%u,\"smin\":%u,\"vmin\":%u,\"vmax\":%u,\"frac\":%u,"
             "\"cols\":%d,\"filas\":%d,\"guardado\":%s}", s_pasto.h_min, s_pasto.h_max, s_pasto.s_min,
             s_pasto.v_min, s_pasto.v_max, s_pasto.frac, PASTO_COLS, PASTO_FILAS, guardado ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, j, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t stream_handler(httpd_req_t *req) {
    camera_fb_t * fb = NULL;
    esp_err_t res = ESP_OK;
    size_t _jpg_buf_len = 0;
    uint8_t * _jpg_buf = NULL;
    char part_buf[192];

    res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
    if(res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    /* Ritmo del video. Sin límite, el stream manda cuadros tan rápido como
     * acepta TCP y llena la cola de salida del WiFi: cada respuesta del
     * WebSocket (comandos, pings) queda esperando detrás de varios cuadros y
     * la latencia pasa de ~20 ms a más de 1 s. Por eso:
     *  - tope de cuadros por segundo (?fps=N, 1..25, 12 por defecto), y
     *  - después de cada cuadro se espera al menos lo que tardó en salir:
     *    si el WiFi está lento (señal floja), el video baja solo y nunca
     *    ocupa más de la mitad del aire. */
    int fps = 12;
    char q[48], v[8];
    uint8_t *rgb = NULL;                 /* sólo con ?pasto=1: el cuadro achicado, para clasificar */
    if (httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK) {
        if (httpd_query_key_value(q, "fps", v, sizeof v) == ESP_OK) {
            fps = atoi(v);
            if (fps < 1) fps = 1;
            if (fps > 25) fps = 25;
        }
        if (httpd_query_key_value(q, "pasto", v, sizeof v) == ESP_OK && atoi(v) == 1) {
            rgb = malloc(PASTO_MAX_W * PASTO_MAX_H * 2);
        }
    }
    const int64_t period_us = 1000000 / fps;

    while(true){
        const int64_t t0 = esp_timer_get_time();
        fb = esp_camera_fb_get();
        if (!fb) {
            res = ESP_FAIL;
            break;
        }
        _jpg_buf_len = fb->len;
        _jpg_buf = fb->buf;

        if(res == ESP_OK){
            size_t hlen;
            const int w = (int)fb->width / PASTO_DIV, h = (int)fb->height / PASTO_DIV;
            if (rgb != NULL && fb->format == PIXFORMAT_JPEG && w > 0 && h > 0 && w <= PASTO_MAX_W && h <= PASTO_MAX_H &&
                jpg2rgb565(fb->buf, fb->len, rgb, JPG_SCALE_4X)) {
                uint8_t cel[PASTO_BYTES];
                char hex[2 * PASTO_BYTES + 1];
                const int pct = pasto_clasificar(&s_pasto, rgb, w, h, cel);
                pasto_hex(cel, hex);
                hlen = snprintf(part_buf, sizeof part_buf, _STREAM_PART_PASTO, _jpg_buf_len, hex, pct,
                                (int)((esp_timer_get_time() - t0) / 1000));
            } else {
                hlen = snprintf(part_buf, sizeof part_buf, _STREAM_PART, _jpg_buf_len);
            }
            res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
        }
        if(res == ESP_OK){
            res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
        }
        if(res == ESP_OK){
            res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
        }
        esp_camera_fb_return(fb);
        if(res != ESP_OK) break;

        const int64_t t1 = esp_timer_get_time();
        int64_t wait = period_us - (t1 - t0);
        if (wait < t1 - t0) wait = t1 - t0;          /* ciclo de trabajo <= 50 % */
        if (wait > 1000000) wait = 1000000;
        vTaskDelay(pdMS_TO_TICKS(wait / 1000) + 1);
    }
    free(rgb);
    return res;
}

/* Exact match, not a prefix match: strncmp(payload, "arm", n) would also
 * accept "arm-anything" for n > 3, and reads n bytes of the literal even
 * when n exceeds its length. */
static bool ws_cmd_is(const httpd_ws_frame_t *pkt, const char *text) {
    size_t n = strlen(text);
    return pkt->len == n && memcmp(pkt->payload, text, n) == 0;
}

static esp_err_t ws_handler(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        // Handshake inicial
        sock_nodelay(req);
        diag_on_ws_open();
        return ESP_OK;
    }
    
    httpd_ws_frame_t ws_pkt;
    uint8_t buf[128] = { 0 };
    memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
    ws_pkt.payload = buf;
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;
    
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 127);
    if (ret != ESP_OK) {
        return ret;
    }
    
    if (ws_pkt.type == HTTPD_WS_TYPE_TEXT && ws_pkt.len > 0) {
        // "p <n>": ping de la web de manejo. Se contesta en el acto con el mismo
        // número (la web mide la latencia ida y vuelta) más la telemetría.
        if (ws_pkt.len >= 3 && ws_pkt.payload[0] == 'p' && ws_pkt.payload[1] == ' ') {
            char out[224];
            int n = snprintf(out, sizeof out, "p %.12s ", (char *)ws_pkt.payload + 2);
            n += diag_tele_json(out + n, sizeof out - n);
            if (n >= (int)sizeof out) n = sizeof out - 1;
            httpd_ws_frame_t r = { .type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)out, .len = (size_t)n };
            return httpd_ws_send_frame(req, &r);
        }

        // "T <left> <right>", milli-units -1000..1000 -- analog joystick.
        // httpd_ws_recv_frame() only ever wrote ws_pkt.len bytes into buf
        // (zero-initialized, 128 bytes, len capped at 127), so the rest is
        // still 0: safe to treat as a NUL-terminated C string here.
        int left_mv, right_mv;
        if (ws_pkt.len >= 3 && ws_pkt.payload[0] == 'T' && ws_pkt.payload[1] == ' ' &&
            sscanf((char *)ws_pkt.payload + 2, "%d %d", &left_mv, &right_mv) == 2) {
            if (left_mv > 1000) left_mv = 1000;
            if (left_mv < -1000) left_mv = -1000;
            if (right_mv > 1000) right_mv = 1000;
            if (right_mv < -1000) right_mv = -1000;
            rover_cmd_msg_t msg = { .cmd = CMD_THROTTLE, .left = (int16_t)left_mv, .right = (int16_t)right_mv };
            diag_on_throttle(msg.left, msg.right, "ws");
            xQueueSend(cmd_queue, &msg, 0);
            return ESP_OK;
        }

        rover_cmd_msg_t msg = { .cmd = CMD_STOP, .left = 0, .right = 0 };
        if (ws_cmd_is(&ws_pkt, "fwd")) msg.cmd = CMD_FWD;
        else if (ws_cmd_is(&ws_pkt, "rev")) msg.cmd = CMD_REV;
        else if (ws_cmd_is(&ws_pkt, "left")) msg.cmd = CMD_LEFT;
        else if (ws_cmd_is(&ws_pkt, "right")) msg.cmd = CMD_RIGHT;
        else if (ws_cmd_is(&ws_pkt, "arm")) msg.cmd = CMD_ARM;
        else if (ws_cmd_is(&ws_pkt, "disarm")) msg.cmd = CMD_DISARM;
        if (msg.cmd == CMD_STOP) diag_on_stop("ws");

        xQueueSend(cmd_queue, &msg, 0);
    }
    return ESP_OK;
}

static esp_err_t stream_redirect_handler(httpd_req_t *req) {
    /* Redirigir al mismo host por el que llegó el pedido (192.168.4.1 en el AP,
     * la IP de casa o rover.local en la red de casa), puerto 81. */
    char host[64] = "192.168.4.1";
    httpd_req_get_hdr_value_str(req, "Host", host, sizeof host);
    char *colon = strchr(host, ':');
    if (colon) *colon = 0;
    static char location[96];
    snprintf(location, sizeof location, "http://%s:81/stream", host);
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", location);
    return httpd_resp_send(req, NULL, 0);
}

void start_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 26;
    pasto_cargar();
    /* Conexiones muertas: si el celular pierde el WiFi o recarga la página
     * sin cerrar, el socket viejo queda abierto para siempre y, cuando se
     * acaban, el puerto 80 deja de aceptar (pasó: ping OK y web colgada).
     *  - lru_purge: si está lleno, se cierra el menos usado para atender al nuevo.
     *  - keep-alive TCP: un cliente que desapareció se detecta en ~6 s. */
    config.lru_purge_enable = true;
    config.keep_alive_enable = true;
    config.keep_alive_idle = 3;
    config.keep_alive_interval = 1;
    config.keep_alive_count = 3;
    
    // Servidor 1: Web y Comandos (Puerto 80)
    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t root = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler, .user_ctx = NULL };
        httpd_uri_t ws = { .uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .user_ctx = NULL, .is_websocket = true };
        httpd_uri_t stream_redir = { .uri = "/stream", .method = HTTP_GET, .handler = stream_redirect_handler, .user_ctx = NULL };
        httpd_uri_t clasico = { .uri = "/clasico", .method = HTTP_GET, .handler = clasico_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &root);
        httpd_register_uri_handler(server, &clasico);
        httpd_register_uri_handler(server, &ws);
        httpd_register_uri_handler(server, &stream_redir);
        httpd_uri_t pasto = { .uri = "/pasto", .method = HTTP_GET, .handler = pasto_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &pasto);
        ota_update_register(server);   // /update, /update/info, /update/esp
        fw_update_register(server);    // /update/blackpill, /update/hover, /update/status
        wifi_cfg_register(server);     // /wifi, /wifi/status, /wifi/scan, /wifi/save, /wifi/forget
        diag_register(server);         // /diag, /diag/json, /diag/reset
    }
    
    // Servidor 2: Stream de Video (Puerto 81)
    // ESP-IDF httpd es de un solo hilo. Si el stream bloquea el puerto 80, 
    // los comandos de las flechas nunca entran. Al poner el video en el 81,
    // pueden correr en paralelo sin estorbarse.
    config.server_port += 1;
    config.ctrl_port += 1;
    config.task_priority = tskIDLE_PRIORITY + 4;   /* por debajo del servidor de comandos (5) */
    config.max_open_sockets = 2;                   /* el handler del video atiende de a un cliente igual */
    httpd_handle_t stream_server = NULL;
    if (httpd_start(&stream_server, &config) == ESP_OK) {
        httpd_uri_t stream = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
        httpd_register_uri_handler(stream_server, &stream);
    }
}
