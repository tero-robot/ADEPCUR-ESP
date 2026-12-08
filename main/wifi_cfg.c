#include "wifi_cfg.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "nvs.h"

#include "ota_update.h"

#define AP_SSID          "ROVER_WIFI"
#define HOSTNAME         "rovercam"     /* "rover" es el oído: dos placas con el mismo nombre se pisan */
/* Red del oído (el AP de la S3, 192.168.5.1): es la red de la cámara si no se le configuró
 * otra. Ahí toma siempre la misma dirección, para que el oído la encuentre sin router. */
#define OIDO_SSID        "ADEPCUR_OIDO"
#define OIDO_PASS        "adepcur123"
#define OIDO_GW          ESP_IP4TOADDR(192, 168, 5, 1)
#define OIDO_IP_FIJA     ESP_IP4TOADDR(192, 168, 5, 200)
#define NVS_NS           "wifi_cfg"
#define RETRY_US         (5 * 1000 * 1000)

typedef enum { STA_OFF = 0, STA_CONNECTING, STA_CONNECTED, STA_FAILED } sta_state_t;
static const char *const STA_NAMES[] = {"off", "connecting", "connected", "failed"};

static struct {
    char ssid[33];
    char pass[65];
    volatile sta_state_t state;
    char ip[16];
    bool propia;                  /* true: red guardada con /wifi; false: la del oído (por defecto) */
    uint8_t last_reason;          /* motivo de la última desconexión (wifi_err_reason_t) */
} s_sta;

static esp_netif_t *s_sta_netif;
static esp_timer_handle_t s_retry_timer;

/* ---- NVS -------------------------------------------------------------------- */
static void creds_load(void)
{
    nvs_handle_t h;
    s_sta.ssid[0] = s_sta.pass[0] = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t n = sizeof s_sta.ssid;
    if (nvs_get_str(h, "ssid", s_sta.ssid, &n) != ESP_OK) s_sta.ssid[0] = 0;
    n = sizeof s_sta.pass;
    if (nvs_get_str(h, "pass", s_sta.pass, &n) != ESP_OK) s_sta.pass[0] = 0;
    nvs_close(h);
}

/* Sin red guardada, la del oído. */
static void creds_default(void)
{
    s_sta.propia = s_sta.ssid[0] != 0;
    if (!s_sta.propia) {
        strcpy(s_sta.ssid, OIDO_SSID);
        strcpy(s_sta.pass, OIDO_PASS);
    }
}

static esp_err_t creds_store(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (e != ESP_OK) return e;
    if (ssid[0]) {
        e = nvs_set_str(h, "ssid", ssid);
        if (e == ESP_OK) e = nvs_set_str(h, "pass", pass);
    } else {
        nvs_erase_key(h, "ssid");
        nvs_erase_key(h, "pass");
    }
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e;
}

/* ---- STA -------------------------------------------------------------------- */
static void sta_connect(void)
{
    if (!s_sta.ssid[0]) {
        s_sta.state = STA_OFF;
        return;
    }
    wifi_config_t c = {0};
    strncpy((char *)c.sta.ssid, s_sta.ssid, sizeof c.sta.ssid);
    strncpy((char *)c.sta.password, s_sta.pass, sizeof c.sta.password);
    c.sta.threshold.authmode = s_sta.pass[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    c.sta.pmf_cfg.capable = true;
    esp_wifi_set_config(WIFI_IF_STA, &c);
    s_sta.state = STA_CONNECTING;
    s_sta.ip[0] = 0;
    esp_netif_dhcpc_start(s_sta_netif);   /* pudo quedar parado por la IP fija en la red del oído */
    esp_wifi_connect();
}

static void retry_cb(void *arg)
{
    (void)arg;
    if (s_sta.ssid[0] && s_sta.state != STA_CONNECTED) {
        sta_connect();
    }
}

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        sta_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = data;
        s_sta.ip[0] = 0;
        if (d->reason == WIFI_REASON_ASSOC_LEAVE) {
            return;   /* lo desconectamos nosotros (cambio de red / olvidar): no es una falla */
        }
        s_sta.last_reason = d->reason;
        if (s_sta.ssid[0]) {
            s_sta.state = STA_FAILED;
            /* Reintento espaciado, sin martillar: el AP sigue andando mientras tanto. */
            esp_timer_stop(s_retry_timer);
            esp_timer_start_once(s_retry_timer, RETRY_US);
        } else {
            s_sta.state = STA_OFF;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        esp_netif_ip_info_t info = e->ip_info;
        if (info.gw.addr == OIDO_GW && info.ip.addr != OIDO_IP_FIJA) {
            /* Es la red del oído: quedarse con la dirección fija. */
            info.ip.addr = OIDO_IP_FIJA;
            esp_netif_dhcpc_stop(s_sta_netif);
            esp_netif_set_ip_info(s_sta_netif, &info);
        }
        snprintf(s_sta.ip, sizeof s_sta.ip, IPSTR, IP2STR(&info.ip));
        s_sta.state = STA_CONNECTED;
        s_sta.last_reason = 0;
    }
}

void wifi_cfg_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    s_sta_netif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(s_sta_netif, HOSTNAME);   /* nombre que ve el router (DHCP) */

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    /* La configuración la manejamos nosotros (NVS propia): que el driver no
     * guarde copias propias que después pisen lo que decidimos acá. */
    esp_wifi_set_storage(WIFI_STORAGE_RAM);

    const esp_timer_create_args_t targs = {.callback = retry_cb, .name = "sta_retry"};
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_retry_timer));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi_event, NULL));

    wifi_config_t ap = {
        .ap = {
            .ssid = AP_SSID,
            .ssid_len = strlen(AP_SSID),
            .channel = 1,          /* con STA conectado, el AP sigue el canal del router */
            .password = "",
            .max_connection = 4,
            .authmode = WIFI_AUTH_OPEN,
            .pmf_cfg = {.required = false},
        },
    };
    creds_load();
    creds_default();
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());   /* STA_START -> sta_connect() si hay credenciales */
    // Forzar antena al máximo para evitar cortes de telemetría y video
    esp_wifi_set_max_tx_power(78);
    /* LATENCIA: sin esto la estación queda en WIFI_PS_MIN_MODEM (el default de
     * ESP-IDF) y apaga la radio entre beacons del router: cada paquete que llega
     * por la red de casa espera hasta ~100 ms (DTIM). Medido el 2026-11-14: ping
     * al ESP 43–262 ms (media 138) contra 1–12 ms al router. Un rover a control
     * remoto no puede dormir la radio; gasta unos 100 mA más. */
    esp_wifi_set_ps(WIFI_PS_NONE);

    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(HOSTNAME);
        mdns_instance_name_set("ADEPCUR rover");
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    }
}

/* ---- HTTP ------------------------------------------------------------------- */
static const char *WIFI_HTML =
"<!DOCTYPE html><html lang='es'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width, initial-scale=1'>"
"<title>Rover WiFi</title>"
"<style>"
"body{background:#0f172a;color:#f8fafc;font-family:sans-serif;margin:0;padding:20px}"
".c{max-width:480px;margin:0 auto}h1{color:#38bdf8;font-weight:600}"
".card{background:#1e293b;border-radius:12px;padding:16px;margin-bottom:16px}"
".k{color:#94a3b8}.ok{color:#10b981}.warn{color:#f59e0b}.err{color:#f43f5e}"
"button{background:#38bdf8;color:#0f172a;border:0;border-radius:8px;padding:10px 16px;font-weight:bold;font-size:15px;margin-top:10px}"
"button.sec{background:#334155;color:#f8fafc}input,select{width:100%;box-sizing:border-box;padding:10px;margin-top:6px;"
"border-radius:8px;border:1px solid #334155;background:#0f172a;color:#f8fafc;font-size:15px}a{color:#38bdf8}"
"</style></head><body><div class='c'>"
"<h1>WiFi del rover</h1>"
"<div class='card' id='st'>Cargando...</div>"
"<div class='card'><b>Conectar a otra red (por ejemplo la de casa)</b>"
"<button class='sec' onclick='scan()' id='sb'>Buscar redes</button>"
"<select id='nets' onchange=\"$('ssid').value=this.value\"><option value=''>(eleg&iacute; una red o escrib&iacute; el nombre)</option></select>"
"<input id='ssid' placeholder='Nombre de la red (SSID)' maxlength='32'>"
"<input id='pass' type='password' placeholder='Clave (vac&iacute;a si es abierta)' maxlength='64'>"
"<button onclick='save()'>Guardar y conectar</button> <button class='sec' onclick='forget()'>Olvidar red</button>"
"<div id='msg' class='k'></div></div>"
"<div class='card k'>Sin otra red configurada, la c&aacute;mara se conecta sola a la red del o&iacute;do "
"(<b>ADEPCUR_OIDO</b>) y queda en <b>192.168.5.200</b>. La red <b>ROVER_WIFI</b> (192.168.4.1) queda siempre "
"encendida, como respaldo. En otra red responde en <b>http://rovercam.local</b> o en la IP de arriba.</div>"
"<p><a href='/'>&larr; Control</a> &middot; <a href='/update'>Actualizar firmware</a></p>"
"</div><script>"
"const $=id=>document.getElementById(id);"
"const N={off:'sin configurar',connecting:\"<span class='warn'>conectando...</span>\",connected:\"<span class='ok'>conectado</span>\",failed:\"<span class='err'>no se pudo conectar (reintenta cada 5 s)</span>\"};"
"function st(){fetch('/wifi/status').then(r=>r.json()).then(j=>{"
" let s=`<span class='k'>Red:</span> ${j.sta_ssid||'-'}${j.propia?'':' (la del o&iacute;do)'} &mdash; ${N[j.state]}`;"
" if(j.ip)s+=`<br><span class='k'>IP en esa red:</span> <a href='http://${j.ip}/'>${j.ip}</a>`;"
" if(j.state=='failed'&&j.reason)s+=`<br><span class='k'>motivo:</span> ${j.reason}`;"
" s+=`<br><span class='k'>Red propia:</span> ROVER_WIFI (192.168.4.1)`;$('st').innerHTML=s;}).catch(()=>{});}"
"function scan(){$('sb').disabled=true;$('sb').textContent='Buscando...';fetch('/wifi/scan').then(r=>r.json()).then(l=>{"
" let o=\"<option value=''>(\"+l.length+\" redes)</option>\";l.forEach(n=>o+=`<option value=\"${n.ssid.replace(/\"/g,'&quot;')}\">${n.ssid} (${n.rssi} dBm${n.open?', abierta':''})</option>`);"
" $('nets').innerHTML=o;}).finally(()=>{$('sb').disabled=false;$('sb').textContent='Buscar redes';});}"
"function post(u,b){return fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b}).then(r=>r.text().then(t=>{$('msg').textContent=t;}));}"
"function save(){const s=$('ssid').value.trim();if(!s){$('msg').textContent='Falta el nombre de la red';return;}"
" post('/wifi/save','ssid='+encodeURIComponent(s)+'&pass='+encodeURIComponent($('pass').value)).then(()=>{$('pass').value='';});}"
"function forget(){if(confirm('\\u00bfOlvidar la red guardada y volver a la del o\\u00eddo?'))post('/wifi/forget','');}"
"st();setInterval(st,2000);"
"</script></body></html>";

static esp_err_t page_handler(httpd_req_t *req)
{
    ota_update_confirm();
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, WIFI_HTML, HTTPD_RESP_USE_STRLEN);
}

/* Escapa para meter dentro de un string JSON. */
static void json_esc(char *out, size_t cap, const char *in)
{
    size_t o = 0;
    for (; *in && o + 7 < cap; in++) {
        unsigned char c = (unsigned char)*in;
        if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = (char)c; }
        else if (c < 0x20) { o += snprintf(out + o, cap - o, "\\u%04x", c); }
        else out[o++] = (char)c;
    }
    out[o] = 0;
}

static const char *reason_text(uint8_t r)
{
    switch (r) {
    case WIFI_REASON_NO_AP_FOUND:          return "no se encuentra la red";
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:    return "clave incorrecta";
    case WIFI_REASON_ASSOC_FAIL:           return "el router rechazó la conexión";
    case WIFI_REASON_BEACON_TIMEOUT:       return "se perdió la señal";
    default:                               return "";
    }
}

static esp_err_t status_handler(httpd_req_t *req)
{
    char ssid[80];
    json_esc(ssid, sizeof ssid, s_sta.ssid);
    char json[288];
    snprintf(json, sizeof json, "{\"sta_ssid\":\"%s\",\"propia\":%s,\"state\":\"%s\",\"ip\":\"%s\",\"reason\":\"%s\"}",
             ssid, s_sta.propia ? "true" : "false", STA_NAMES[s_sta.state], s_sta.ip, reason_text(s_sta.last_reason));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t scan_handler(httpd_req_t *req)
{
    wifi_scan_config_t sc = {.show_hidden = false};
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) {     /* bloqueante, ~2 s */
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "[]");
    }
    uint16_t n = 20;
    wifi_ap_record_t *recs = calloc(n, sizeof *recs);
    if (recs == NULL) {
        esp_wifi_clear_ap_list();
        return httpd_resp_sendstr(req, "[]");
    }
    esp_wifi_scan_get_ap_records(&n, recs);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr_chunk(req, "[");
    char item[160], ssid[80];
    bool first = true;
    for (uint16_t i = 0; i < n; i++) {
        if (!recs[i].ssid[0]) continue;
        bool dup = false;   /* mismo SSID en varios APs/bandas: mostrar uno */
        for (uint16_t j = 0; j < i && !dup; j++) dup = !strcmp((char *)recs[i].ssid, (char *)recs[j].ssid);
        if (dup) continue;
        json_esc(ssid, sizeof ssid, (char *)recs[i].ssid);
        snprintf(item, sizeof item, "%s{\"ssid\":\"%s\",\"rssi\":%d,\"open\":%s}", first ? "" : ",",
                 ssid, recs[i].rssi, recs[i].authmode == WIFI_AUTH_OPEN ? "true" : "false");
        httpd_resp_sendstr_chunk(req, item);
        first = false;
    }
    free(recs);
    httpd_resp_sendstr_chunk(req, "]");
    return httpd_resp_sendstr_chunk(req, NULL);
}

/* Decodifica application/x-www-form-urlencoded en el lugar ('+' y %XX). */
static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') {
            *o++ = ' ';
        } else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            char hex[3] = {s[1], s[2], 0};
            *o++ = (char)strtol(hex, NULL, 16);
            s += 2;
        } else {
            *o++ = *s;
        }
    }
    *o = 0;
}

static esp_err_t reply(httpd_req_t *req, const char *status, const char *msg)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, msg);
}

static esp_err_t save_handler(httpd_req_t *req)
{
    char body[320];
    if (req->content_len >= sizeof body) {
        return reply(req, "400 Bad Request", "Datos demasiado largos");
    }
    int got = 0;
    while (got < (int)req->content_len) {
        int n = httpd_req_recv(req, body + got, req->content_len - got);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (n <= 0) return reply(req, "400 Bad Request", "Se cortó el envío");
        got += n;
    }
    body[got] = 0;

    char ssid[100] = "", pass[200] = "";
    httpd_query_key_value(body, "ssid", ssid, sizeof ssid);
    httpd_query_key_value(body, "pass", pass, sizeof pass);
    url_decode(ssid);
    url_decode(pass);
    if (!ssid[0] || strlen(ssid) > 32) {
        return reply(req, "400 Bad Request", "Nombre de red inválido (1 a 32 caracteres)");
    }
    if (pass[0] && (strlen(pass) < 8 || strlen(pass) > 64)) {
        return reply(req, "400 Bad Request", "La clave WPA tiene entre 8 y 64 caracteres");
    }
    if (creds_store(ssid, pass) != ESP_OK) {
        return reply(req, "500 Internal Server Error", "No se pudo guardar en la memoria del ESP");
    }
    strcpy(s_sta.ssid, ssid);
    strcpy(s_sta.pass, pass);
    s_sta.propia = true;
    esp_timer_stop(s_retry_timer);
    esp_wifi_disconnect();      /* si estaba en otra red */
    sta_connect();
    return reply(req, "200 OK", "Guardado. Conectando... (mirá el estado arriba)");
}

static esp_err_t forget_handler(httpd_req_t *req)
{
    creds_store("", "");
    s_sta.ssid[0] = s_sta.pass[0] = 0;
    creds_default();
    esp_timer_stop(s_retry_timer);
    esp_wifi_disconnect();
    sta_connect();
    return reply(req, "200 OK", "Red olvidada. Vuelve a la red del oído (ADEPCUR_OIDO).");
}

void wifi_cfg_register(httpd_handle_t server)
{
    const httpd_uri_t u[] = {
        {.uri = "/wifi",        .method = HTTP_GET,  .handler = page_handler},
        {.uri = "/wifi/status", .method = HTTP_GET,  .handler = status_handler},
        {.uri = "/wifi/scan",   .method = HTTP_GET,  .handler = scan_handler},
        {.uri = "/wifi/save",   .method = HTTP_POST, .handler = save_handler},
        {.uri = "/wifi/forget", .method = HTTP_POST, .handler = forget_handler},
    };
    for (size_t i = 0; i < sizeof u / sizeof u[0]; i++) {
        httpd_register_uri_handler(server, &u[i]);
    }
}
