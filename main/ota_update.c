#include "ota_update.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "rover_cmd.h"

extern QueueHandle_t cmd_queue;   // main.c

#define OTA_CHUNK  4096

static const char *UPDATE_HTML =
"<!DOCTYPE html><html lang='es'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width, initial-scale=1'>"
"<title>Rover Update</title>"
"<style>"
"body{background:#0f172a;color:#f8fafc;font-family:sans-serif;margin:0;padding:20px}"
".c{max-width:480px;margin:0 auto}h1{color:#38bdf8;font-weight:600}"
".card{background:#1e293b;border-radius:12px;padding:16px;margin-bottom:16px}"
".k{color:#94a3b8}.ok{color:#10b981}.warn{color:#f59e0b}.err{color:#f43f5e}"
"button{background:#38bdf8;color:#0f172a;border:0;border-radius:8px;padding:12px 18px;font-weight:bold;font-size:16px;margin-top:10px}"
"button:disabled{opacity:.4}input{margin-top:8px;color:#f8fafc;max-width:100%}"
"progress{width:100%;height:18px;margin-top:12px}a{color:#38bdf8}"
"</style></head><body><div class='c'>"
"<h1>Actualizar firmware</h1>"
"<div class='card' id='info'>Cargando...</div>"
"<div class='card'><b>ESP32-CAM</b> <span class='k'>(este equipo)</span><br>"
"<span class='k'>Archivo: build/rover_esp32.bin</span><br>"
"<input type='file' id='f' accept='.bin'><br>"
"<button id='go' onclick='up()'>Subir y actualizar</button>"
"<progress id='p' value='0' max='100' hidden></progress>"
"<div id='msg'></div></div>"
"<div class='card'><b>Blackpill</b> <span class='k'>(por UART, a trav&eacute;s del ESP)</span><br>"
"<span class='k'>Archivo: ADEPCUR-RCBSW0/build/rover-firmware.bin (-DUSE_BOOTLOADER=ON)</span><br>"
"<input type='file' id='f_blackpill' accept='.bin'><br>"
"<button id='go_blackpill' onclick=\"upfw('blackpill','el Blackpill')\">Subir y actualizar</button>"
"<progress id='p_blackpill' value='0' max='100' hidden></progress>"
"<div id='m_blackpill'></div></div>"
"<div class='card'><b>Placa del hoverboard</b> <span class='k'>(por UART, a trav&eacute;s del Blackpill)</span><br>"
"<span class='k'>Archivo: ADEPCUR-HOVER/build-adepcur/hover.bin (make VARIANT=VARIANT_ADEPCUR)</span><br>"
"<input type='file' id='f_hover' accept='.bin'><br>"
"<button id='go_hover' onclick=\"upfw('hover','el hover')\">Subir y actualizar</button>"
"<progress id='p_hover' value='0' max='100' hidden></progress>"
"<div id='m_hover'></div></div>"
"<p><a href='/'>&larr; Volver al control</a> &middot; <a href='/wifi'>WiFi</a></p>"
"</div><script>"
"const $=id=>document.getElementById(id);"
"function info(){fetch('/update/info').then(r=>r.json()).then(j=>{"
" let st=j.pending?\"<span class='warn'>a prueba (se confirma ahora)</span>\":\"<span class='ok'>confirmada</span>\";"
" $('info').innerHTML=`<span class='k'>Versi&oacute;n:</span> ${j.version} <span class='k'>(${j.date})</span><br>`+"
"  `<span class='k'>Slot:</span> ${j.running} &rarr; pr&oacute;ximo ${j.next}<br><span class='k'>Estado:</span> ${st}`;"
"}).catch(()=>$('info').textContent='Sin conexi\\u00f3n con el rover');}"
"function up(){const f=$('f').files[0];if(!f){$('msg').innerHTML=\"<span class='err'>Eleg\\u00ed un archivo</span>\";return;}"
" if(!confirm('Se desarman los motores y el rover se reinicia. \\u00bfSeguir?'))return;"
" $('go').disabled=true;$('p').hidden=false;$('msg').textContent='Subiendo...';"
" const x=new XMLHttpRequest();x.open('POST','/update/esp');"
" x.setRequestHeader('Content-Type','application/octet-stream');"
" x.upload.onprogress=e=>{if(e.lengthComputable)$('p').value=100*e.loaded/e.total;};"
" x.onload=()=>{if(x.status==200){$('msg').innerHTML=\"<span class='ok'>\"+x.responseText+\"</span><br>Reiniciando, esper\\u00e1...\";"
"   setTimeout(()=>{let t=setInterval(()=>fetch('/update/info').then(r=>{if(r.ok){clearInterval(t);"
"   $('msg').innerHTML=\"<span class='ok'>Listo: el rover volvi\\u00f3 con la versi\\u00f3n nueva.</span>\";$('go').disabled=false;info();}}).catch(()=>{}),2000);},4000);}"
"  else{$('msg').innerHTML=\"<span class='err'>Error: \"+x.responseText+\"</span>\";$('go').disabled=false;}};"
" x.onerror=()=>{$('msg').innerHTML=\"<span class='err'>Se cort\\u00f3 la conexi\\u00f3n</span>\";$('go').disabled=false;};"
" x.send(f);}"
"function upfw(k,n){const f=$('f_'+k).files[0],m=$('m_'+k),g=$('go_'+k),p=$('p_'+k);"
" if(!f){m.innerHTML=\"<span class='err'>Eleg\\u00ed un archivo</span>\";return;}"
" if(!confirm('Se desarman los motores y '+n+' se reinicia. \\u00bfSeguir?'))return;"
" g.disabled=true;p.hidden=false;p.value=0;m.textContent='Subiendo al ESP...';"
" const x=new XMLHttpRequest();x.open('POST','/update/'+k);"
" x.setRequestHeader('Content-Type','application/octet-stream');"
" x.onload=()=>{if(x.status!=200){m.innerHTML=\"<span class='err'>Error: \"+x.responseText+\"</span>\";g.disabled=false;return;}"
"  let t=setInterval(()=>fetch('/update/status').then(r=>r.json()).then(j=>{p.value=j.progress;"
"   let c=j.state=='error'?'err':(j.state=='ok'?'ok':'k');m.innerHTML=`<span class='${c}'>${j.msg}</span>`;"
"   if(j.state!='running'){clearInterval(t);g.disabled=false;}}).catch(()=>{}),500);};"
" x.onerror=()=>{m.innerHTML=\"<span class='err'>Se cort\\u00f3 la conexi\\u00f3n</span>\";g.disabled=false;};"
" x.send(f);}"
"info();"
"</script></body></html>";

void ota_update_confirm(void)
{
    static bool done = false;
    if (done) {
        return;
    }
    esp_ota_img_states_t state;
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (esp_ota_get_state_partition(running, &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_ota_mark_app_valid_cancel_rollback();
    }
    done = true;
}

static esp_err_t update_page_handler(httpd_req_t *req)
{
    ota_update_confirm();
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, UPDATE_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t update_info_handler(httpd_req_t *req)
{
    /* Leer el estado ANTES de confirmar, para que la página pueda mostrar que
     * esta versión venía "a prueba". */
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    esp_ota_get_state_partition(running, &state);
    const esp_app_desc_t *app = esp_app_get_description();

    char json[256];
    snprintf(json, sizeof json,
             "{\"version\":\"%s\",\"date\":\"%s %s\",\"running\":\"%s\",\"next\":\"%s\",\"pending\":%s}",
             app->version, app->date, app->time,
             running ? running->label : "?", next ? next->label : "?",
             state == ESP_OTA_IMG_PENDING_VERIFY ? "true" : "false");

    ota_update_confirm();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t fail(httpd_req_t *req, const char *status, const char *msg)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
}

static void restart_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(800));   // que la respuesta HTTP llegue al navegador
    esp_restart();
}

static esp_err_t update_esp_handler(httpd_req_t *req)
{
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (target == NULL) {
        return fail(req, "500 Internal Server Error", "No hay slot OTA (tabla de particiones vieja?)");
    }
    if (req->content_len == 0 || req->content_len > target->size) {
        return fail(req, "400 Bad Request", "Tamano invalido para el slot OTA");
    }

    /* Seguridad primero: motores desarmados durante todo el update. El WebSocket
     * comparte este servidor, así que mientras subimos no entra ningún comando;
     * igual mandamos DISARM explícito en vez de depender del failsafe de 500 ms. */
    rover_cmd_msg_t disarm = {.cmd = CMD_DISARM, .left = 0, .right = 0};
    xQueueSend(cmd_queue, &disarm, pdMS_TO_TICKS(50));

    char *buf = malloc(OTA_CHUNK);
    if (buf == NULL) {
        return fail(req, "500 Internal Server Error", "Sin memoria");
    }

    esp_ota_handle_t ota = 0;
    bool started = false;
    size_t remaining = req->content_len;
    const char *err = NULL;

    /* 1. Juntar el header completo (puede llegar partido) y validarlo antes de
     *    tocar la flash: rechaza temprano archivos que no son una app de ESP32,
     *    p.ej. el .bin del Blackpill subido por error. */
    const size_t desc_off = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
    const size_t hdr_len  = desc_off + sizeof(esp_app_desc_t);
    size_t have = 0;
    if (req->content_len < hdr_len) {
        err = "No es un firmware de ESP32 (archivo muy chico)";
    }
    while (err == NULL && have < hdr_len) {
        int n = httpd_req_recv(req, buf + have, hdr_len - have);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (n <= 0) { err = "Se corto la subida"; break; }
        have += (size_t)n;
    }
    if (err == NULL) {
        esp_app_desc_t desc;
        memcpy(&desc, buf + desc_off, sizeof desc);
        if ((uint8_t)buf[0] != ESP_IMAGE_HEADER_MAGIC || desc.magic_word != ESP_APP_DESC_MAGIC_WORD) {
            err = "No es un firmware de ESP32";
        } else if (esp_ota_begin(target, req->content_len, &ota) != ESP_OK) {
            err = "No se pudo preparar el slot OTA";
        } else {
            started = true;
            if (esp_ota_write(ota, buf, have) != ESP_OK) err = "Error escribiendo la flash";
            remaining -= have;
        }
    }

    /* 2. El resto, de a OTA_CHUNK. */
    while (err == NULL && remaining > 0) {
        int n = httpd_req_recv(req, buf, remaining < OTA_CHUNK ? remaining : OTA_CHUNK);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;   // reintentar, la red puede tener baches
        if (n <= 0) { err = "Se corto la subida"; break; }
        if (esp_ota_write(ota, buf, n) != ESP_OK) { err = "Error escribiendo la flash"; break; }
        remaining -= (size_t)n;
    }
    free(buf);

    if (err != NULL) {
        if (started) {
            esp_ota_abort(ota);
        }
        return fail(req, "400 Bad Request", err);
    }

    /* esp_ota_end verifica la imagen completa (checksum y SHA-256). */
    esp_err_t e = esp_ota_end(ota);
    if (e != ESP_OK) {
        return fail(req, "400 Bad Request",
                    e == ESP_ERR_OTA_VALIDATE_FAILED ? "Imagen corrupta o invalida" : "Error al cerrar el update");
    }
    if (esp_ota_set_boot_partition(target) != ESP_OK) {
        return fail(req, "500 Internal Server Error", "No se pudo marcar el slot nuevo");
    }

    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "Firmware grabado y verificado");
    xTaskCreate(restart_task, "ota_restart", 2048, NULL, 5, NULL);
    return ESP_OK;
}

void ota_update_register(httpd_handle_t server)
{
    const httpd_uri_t page = {.uri = "/update", .method = HTTP_GET, .handler = update_page_handler};
    const httpd_uri_t info = {.uri = "/update/info", .method = HTTP_GET, .handler = update_info_handler};
    const httpd_uri_t esp = {.uri = "/update/esp", .method = HTTP_POST, .handler = update_esp_handler};
    httpd_register_uri_handler(server, &page);
    httpd_register_uri_handler(server, &info);
    httpd_register_uri_handler(server, &esp);
}
