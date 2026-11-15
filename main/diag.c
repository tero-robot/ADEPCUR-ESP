#include "diag.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"

#include "rover_protocol.h"

#define EVENTS        40
#define JUMP_BIG      300     /* salto entre comandos consecutivos que se registra (milli) */
#define GAP_WARN_MS   250     /* hueco entre comandos (en movimiento) que se registra */
#define TM_STATE      0x80

typedef struct {
    uint32_t t_ms;
    char     text[72];
} event_t;

static struct {
    /* comandos */
    uint32_t n_throttle, n_stop, n_ws_open;
    uint32_t gap_max_ms, n_gap_warn;
    uint32_t n_sign_flip, jump_max;
    int16_t  last_l, last_r;
    uint32_t last_cmd_ms;
    bool     moving;           /* último comando != 0 */
    /* failsafe */
    uint32_t n_failsafe;
    /* hover (vía TM_STATE del Blackpill) */
    uint32_t n_tm, n_hover_link_down, n_hover_timeout, n_hover_fault;
    uint8_t  hv_link, hv_flags, hv_err;
    int16_t  hv_speed_l, hv_speed_r;
    uint16_t hv_bat;
    uint8_t  bp_armed, bp_failsafe;   /* del Blackpill: ARM y failsafe de comandos */
    uint32_t last_tm_ms;              /* cuándo llegó el último TM_STATE */
    uint8_t  prev_link, prev_flags;
    /* eventos */
    event_t  ev[EVENTS];
    int      ev_head, ev_count;
    uint32_t t0_ms;
} s;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* Llamar con s_mux tomado. */
__attribute__((format(printf, 1, 2)))
static void ev_add(const char *fmt, ...)
{
    event_t *e = &s.ev[s.ev_head];
    e->t_ms = now_ms();
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e->text, sizeof e->text, fmt, ap);
    va_end(ap);
    s.ev_head = (s.ev_head + 1) % EVENTS;
    if (s.ev_count < EVENTS) s.ev_count++;
}

void diag_init(void)
{
    memset(&s, 0, sizeof s);
    s.t0_ms = now_ms();
    s.prev_link = 0xFF;
}

static int sgn(int v) { return (v > 0) - (v < 0); }

void diag_on_throttle(int16_t l, int16_t r, const char *src)
{
    (void)src;
    const uint32_t t = now_ms();
    portENTER_CRITICAL(&s_mux);
    s.n_throttle++;
    if (s.moving && s.last_cmd_ms) {
        uint32_t gap = t - s.last_cmd_ms;
        if (gap > s.gap_max_ms) s.gap_max_ms = gap;
        if (gap >= GAP_WARN_MS) {
            s.n_gap_warn++;
            ev_add("hueco de %d ms entre comandos (L=%d R=%d)", (int)gap, l, r);
        }
    }
    /* cambio de signo de un comando al siguiente, ignorando valores chicos */
    bool flip = (abs(s.last_l) > 100 && abs(l) > 100 && sgn(l) != sgn(s.last_l)) ||
                (abs(s.last_r) > 100 && abs(r) > 100 && sgn(r) != sgn(s.last_r));
    int jump = abs(l - s.last_l) > abs(r - s.last_r) ? abs(l - s.last_l) : abs(r - s.last_r);
    if (flip) {
        s.n_sign_flip++;
        ev_add("CAMBIO DE SIGNO: L %d, R %d (salto %d)", l, r, jump);
    } else if (jump >= JUMP_BIG && s.moving) {
        ev_add("salto grande: L=%d R=%d (salto %d)", l, r, jump);
    }
    if ((uint32_t)jump > s.jump_max && s.moving) s.jump_max = jump;
    s.last_l = l;
    s.last_r = r;
    s.last_cmd_ms = t;
    s.moving = (l != 0 || r != 0);
    portEXIT_CRITICAL(&s_mux);
}

void diag_on_stop(const char *src)
{
    (void)src;
    portENTER_CRITICAL(&s_mux);
    s.n_stop++;
    if (s.moving) ev_add("stop (soltó el joystick / botón)%.0d%.0d%.0d", 0, 0, 0);
    s.last_l = s.last_r = 0;
    s.moving = false;
    s.last_cmd_ms = now_ms();
    portEXIT_CRITICAL(&s_mux);
}

void diag_on_ws_open(void)
{
    portENTER_CRITICAL(&s_mux);
    s.n_ws_open++;
    ev_add("WebSocket conectado (#%d)%.0d%.0d", (int)s.n_ws_open, 0, 0);
    portEXIT_CRITICAL(&s_mux);
}

void diag_on_failsafe(uint32_t gap_ms, int16_t l, int16_t r)
{
    portENTER_CRITICAL(&s_mux);
    s.n_failsafe++;
    ev_add("FAILSAFE 500ms FRENO el rover: %d ms sin comandos (venia L=%d R=%d)", (int)gap_ms, l, r);
    s.moving = false;
    portEXIT_CRITICAL(&s_mux);
}

/* ---- TM_STATE del Blackpill ------------------------------------------------- */
static struct { int st, len, idx; uint8_t buf[64]; } s_dec;

static void on_tm(const uint8_t *p, int len)
{
    portENTER_CRITICAL(&s_mux);
    s.n_tm++;
    s.last_tm_ms = now_ms();
    if (len >= 9) {
        s.bp_armed    = p[7];
        s.bp_failsafe = p[8];
    }
    if (len >= 32) {   /* firmware con hover: campos desde el offset 13 */
        s.hv_link  = p[13];
        s.hv_flags = p[14];
        s.hv_err   = p[15];
        s.hv_speed_l = (int16_t)(p[16] | (p[17] << 8));
        s.hv_speed_r = (int16_t)(p[18] | (p[19] << 8));
        s.hv_bat   = (uint16_t)(p[28] | (p[29] << 8));
        if (s.prev_link == 1 && s.hv_link == 0) {
            s.n_hover_link_down++;
            ev_add("el Blackpill PERDIO al hover (sin feedback)%.0d%.0d%.0d", 0, 0, 0);
        }
        if ((s.hv_flags & 0x02) && !(s.prev_flags & 0x02)) {
            s.n_hover_timeout++;
            ev_add("HOVER: timeout de comandos del Blackpill%.0d%.0d%.0d", 0, 0, 0);
        }
        if ((s.hv_flags & 0x0C) && !(s.prev_flags & 0x0C)) {
            s.n_hover_fault++;
            ev_add("HOVER: error de motor L=%d R=%d%.0d", s.hv_err & 0x0F, s.hv_err >> 4, 0);
        }
        s.prev_link = s.hv_link;
        s.prev_flags = s.hv_flags;
    }
    portEXIT_CRITICAL(&s_mux);
}

void diag_on_uart_rx(const uint8_t *d, int n)
{
    for (int i = 0; i < n; i++) {
        uint8_t b = d[i];
        switch (s_dec.st) {
        case 0: if (b == 0x40) s_dec.st = 1; break;
        case 1: s_dec.st = (b == 0x3C) ? 2 : (b == 0x40 ? 1 : 0); break;
        case 2:
            if (b == 0 || b > sizeof s_dec.buf) { s_dec.st = 0; break; }
            s_dec.len = b; s_dec.idx = 0; s_dec.st = 3; break;
        case 3:
            s_dec.buf[s_dec.idx++] = b;
            if (s_dec.idx >= s_dec.len) s_dec.st = 4;
            break;
        case 4: s_dec.st = (b == simpleprotocol_crc8(s_dec.buf, s_dec.len)) ? 5 : 0; break;
        case 5:
            s_dec.st = 0;
            if (b == 0x0A && s_dec.buf[0] == TM_STATE) on_tm(s_dec.buf, s_dec.len);
            break;
        }
    }
}

int diag_tele_json(char *out, size_t n)
{
    portENTER_CRITICAL(&s_mux);
    const uint32_t age = s.last_tm_ms ? now_ms() - s.last_tm_ms : 999999u;
    const uint8_t arm = s.bp_armed, fs = s.bp_failsafe, lk = s.hv_link, fl = s.hv_flags, er = s.hv_err;
    const int16_t rl = s.hv_speed_l, rr = s.hv_speed_r;
    const uint16_t bat = s.hv_bat;
    const uint32_t nfs = s.n_failsafe;
    portEXIT_CRITICAL(&s_mux);
    /* rssi: señal con la que el ESP recibe al router de casa (dBm; 0 = no
     * está conectado como estación, p. ej. si solo se usa ROVER_WIFI). */
    wifi_ap_record_t ap;
    const int rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
    /* tm: edad del último TM_STATE en ms (llega a 1 Hz; > 2500 = Blackpill mudo) */
    return snprintf(out, n,
        "{\"tm\":%u,\"arm\":%u,\"fs\":%u,\"lk\":%u,\"fl\":%u,\"er\":%u,\"rl\":%d,\"rr\":%d,\"bat\":%u,\"wfs\":%u,\"rssi\":%d}",
        (unsigned)age, arm, fs, lk, fl, er, rl, rr, bat, (unsigned)nfs, rssi);
}

/* ---- HTTP ------------------------------------------------------------------- */
static esp_err_t json_handler(httpd_req_t *req)
{
    /* Copiar bajo el lock y formatear afuera: no tener las interrupciones
     * bloqueadas mientras se arma un JSON de varios KB. */
    char *out = malloc(6144);
    __typeof__(s) *c = malloc(sizeof s);
    if (!out || !c) { free(out); free(c); return httpd_resp_send_500(req); }
    portENTER_CRITICAL(&s_mux);
    memcpy(c, &s, sizeof s);
    portEXIT_CRITICAL(&s_mux);
    const uint32_t t = now_ms();
    int o = 0;
    o += snprintf(out + o, 6144 - o,
        "{\"uptime_s\":%u,\"desde_reset_s\":%u,"
        "\"cmd\":{\"throttle\":%u,\"stop\":%u,\"hueco_max_ms\":%u,\"huecos_250ms\":%u,"
        "\"cambios_signo\":%u,\"salto_max\":%u,\"ultimo\":[%d,%d]},"
        "\"failsafe_frenadas\":%u,\"ws_conexiones\":%u,"
        "\"hover\":{\"tm_recibidas\":%u,\"link\":%u,\"flags\":%u,\"err_l\":%u,\"err_r\":%u,"
        "\"rpm\":[%d,%d],\"bat_v\":%u.%02u,\"perdidas_link\":%u,\"timeouts\":%u,\"fallas\":%u},"
        "\"eventos\":[",
        (unsigned)(t / 1000), (unsigned)((t - c->t0_ms) / 1000),
        (unsigned)c->n_throttle, (unsigned)c->n_stop, (unsigned)c->gap_max_ms, (unsigned)c->n_gap_warn,
        (unsigned)c->n_sign_flip, (unsigned)c->jump_max, c->last_l, c->last_r,
        (unsigned)c->n_failsafe, (unsigned)c->n_ws_open,
        (unsigned)c->n_tm, c->hv_link, c->hv_flags, c->hv_err & 0x0F, c->hv_err >> 4,
        c->hv_speed_l, c->hv_speed_r, c->hv_bat / 100, c->hv_bat % 100,
        (unsigned)c->n_hover_link_down, (unsigned)c->n_hover_timeout, (unsigned)c->n_hover_fault);
    for (int i = 0; i < c->ev_count && o < 6000; i++) {   /* más nuevo primero */
        const event_t *e = &c->ev[(c->ev_head - 1 - i + EVENTS) % EVENTS];
        o += snprintf(out + o, 6144 - o, "%s{\"hace_s\":%.1f,\"txt\":\"%s\"}", i ? "," : "",
                      (t - e->t_ms) / 1000.0, e->text);
    }
    o += snprintf(out + o, 6144 - o, "]}");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t r = httpd_resp_send(req, out, o);
    free(out);
    free(c);
    return r;
}

static esp_err_t reset_handler(httpd_req_t *req)
{
    portENTER_CRITICAL(&s_mux);
    diag_init();
    portEXIT_CRITICAL(&s_mux);
    return httpd_resp_sendstr(req, "ok");
}

static const char *DIAG_HTML =
"<!DOCTYPE html><html lang='es'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width, initial-scale=1'><title>Rover diag</title>"
"<style>body{background:#0f172a;color:#f8fafc;font-family:sans-serif;margin:0;padding:16px}"
".c{max-width:560px;margin:0 auto}h1{color:#38bdf8;font-weight:600;font-size:22px}"
".card{background:#1e293b;border-radius:12px;padding:14px;margin-bottom:14px}"
"td{padding:3px 8px 3px 0}.k{color:#94a3b8}.bad{color:#f43f5e;font-weight:bold}.ok{color:#10b981}"
"button{background:#38bdf8;color:#0f172a;border:0;border-radius:8px;padding:10px 16px;font-weight:bold}"
"li{margin:4px 0;font-size:14px}a{color:#38bdf8}</style></head><body><div class='c'>"
"<h1>Diagn&oacute;stico</h1><div class='card' id='sum'>...</div>"
"<div class='card'><b>&Uacute;ltimos eventos</b> <span class='k'>(m&aacute;s nuevo arriba)</span><ul id='ev'></ul></div>"
"<button onclick=\"fetch('/diag/reset',{method:'POST'}).then(u)\">Poner en cero</button>"
"<p><a href='/'>&larr; Control</a></p></div><script>"
"const $=i=>document.getElementById(i);const b=(v,bad)=>`<span class='${bad?'bad':'ok'}'>${v}</span>`;"
"function u(){fetch('/diag/json').then(r=>r.json()).then(j=>{const c=j.cmd,h=j.hover;"
"$('sum').innerHTML=`<table>"
"<tr><td class=k>Desde la puesta en cero</td><td>${j.desde_reset_s} s</td></tr>"
"<tr><td class=k>Comandos de throttle / stop</td><td>${c.throttle} / ${c.stop}</td></tr>"
"<tr><td class=k>Hueco m&aacute;x. entre comandos (en movimiento)</td><td>${b(c.hueco_max_ms+' ms',c.hueco_max_ms>=250)}</td></tr>"
"<tr><td class=k>Huecos de 250 ms o m&aacute;s</td><td>${b(c.huecos_250ms,c.huecos_250ms>0)}</td></tr>"
"<tr><td class=k>Frenadas por failsafe de 500 ms</td><td>${b(j.failsafe_frenadas,j.failsafe_frenadas>0)}</td></tr>"
"<tr><td class=k>Cambios de signo bruscos</td><td>${b(c.cambios_signo,c.cambios_signo>0)}</td></tr>"
"<tr><td class=k>Salto m&aacute;x. entre comandos</td><td>${c.salto_max}</td></tr>"
"<tr><td class=k>Reconexiones del WebSocket</td><td>${j.ws_conexiones}</td></tr>"
"<tr><td class=k>Hover: link / bater&iacute;a</td><td>${b(h.link?'OK':'CAIDO',!h.link)} / ${h.bat_v} V</td></tr>"
"<tr><td class=k>Hover: p&eacute;rdidas de link / timeouts / fallas</td><td>${b(h.perdidas_link,h.perdidas_link>0)} / ${b(h.timeouts,h.timeouts>0)} / ${b(h.fallas,h.fallas>0)}</td></tr>"
"<tr><td class=k>Hover: rpm L / R</td><td>${h.rpm[0]} / ${h.rpm[1]}</td></tr></table>`;"
"$('ev').innerHTML=j.eventos.map(e=>`<li><span class=k>hace ${e.hace_s} s</span> &mdash; ${e.txt}</li>`).join('')||'<li class=k>(nada)</li>';"
"}).catch(()=>{});}u();setInterval(u,1000);"
"</script></body></html>";

static esp_err_t page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, DIAG_HTML, HTTPD_RESP_USE_STRLEN);
}

void diag_register(httpd_handle_t server)
{
    const httpd_uri_t u[] = {
        {.uri = "/diag",       .method = HTTP_GET,  .handler = page_handler},
        {.uri = "/diag/json",  .method = HTTP_GET,  .handler = json_handler},
        {.uri = "/diag/reset", .method = HTTP_POST, .handler = reset_handler},
    };
    for (size_t i = 0; i < sizeof u / sizeof u[0]; i++) httpd_register_uri_handler(server, &u[i]);
}
