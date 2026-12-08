#include <stdio.h>
#include <string.h>
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "uart_link.h"
#include "rover_protocol.h"
#include "rover_cmd.h"
#include "web_server.h"
#include "wifi_cfg.h"
#include "diag.h"

QueueHandle_t cmd_queue;

// Pines para la cámara OV2640 (Modelo AI-Thinker ESP32-CAM)
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

static void init_camera(void) {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.frame_size = FRAMESIZE_QVGA; // 320x240 (Baja latencia)
    config.pixel_format = PIXFORMAT_JPEG; // Stream JPEG directo
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_DRAM; // RAM interna
    config.jpeg_quality = 12; // 0-63 (menor es mejor calidad)
    config.fb_count = 1;

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        // En producción podríamos encender un LED de error
        return;
    }
}


static void rover_control_task(void *arg) {
    // Estado de throttle actual del rover -- reemplaza al viejo "current_cmd"
    // enum-based, porque CMD_THROTTLE (joystick analógico) necesita valores
    // arbitrarios, no solo los 5 combos fijos que representaba el D-pad.
    int16_t cur_left = 0;
    int16_t cur_right = 0;
    uint8_t frame_buf[32];
    int frame_len;
    uint32_t last_web_cmd_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    /* La placa de motores escucha a la vez a esta cámara (USART1) y al oído (USART3), y obedece
     * a la última orden que le llega. Si la cámara repite "throttle 0" cada 100 ms mientras el
     * que maneja es el oído, el rover anda y frena a los tirones. Por eso la cámara solo repite
     * la orden mientras ELLA tiene armado el rover; al soltarlo manda unos ceros más y se calla. */
    bool cam_maneja = false;
    int ceros = 0;

    while(1) {
        rover_cmd_msg_t msg;
        // Esperamos un comando nuevo hasta 100ms
        if (xQueueReceive(cmd_queue, &msg, pdMS_TO_TICKS(100))) {
            last_web_cmd_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
            switch (msg.cmd) {
                case CMD_ARM:
                case CMD_DISARM:
                    frame_len = simpleprotocol_encode_tc_arm(frame_buf, msg.cmd == CMD_ARM);
                    uart_link_send(frame_buf, frame_len);
                    if (cam_maneja || msg.cmd == CMD_ARM) ceros = 10;
                    cam_maneja = msg.cmd == CMD_ARM;
                    cur_left = 0;
                    cur_right = 0;
                    break;
                case CMD_THROTTLE:
                    cur_left = msg.left;
                    cur_right = msg.right;
                    break;
                case CMD_FWD: cur_left = 1000; cur_right = 1000; break;
                case CMD_REV: cur_left = -1000; cur_right = -1000; break;
                // Debido a cómo están conectados los cables en el chasis (motores invertidos),
                // intercambiamos el giro para la izquierda y la derecha:
                case CMD_LEFT: cur_left = 1000; cur_right = -1000; break;
                case CMD_RIGHT: cur_left = -1000; cur_right = 1000; break;
                case CMD_STOP:
                default: cur_left = 0; cur_right = 0; break;
            }
        } else {
            // Failsafe de WiFi: Si pasaron > 500ms sin recibir NINGUN comando de la web, cortamos motores.
            uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
            if ((now - last_web_cmd_ms) > 500) {
                if (cur_left != 0 || cur_right != 0) {
                    diag_on_failsafe(now - last_web_cmd_ms, cur_left, cur_right);  // frenó en movimiento
                }
                cur_left = 0;
                cur_right = 0;
            }
        }

        // Enviar trama de throttle a la placa Blackpill, solo si es la cámara la que maneja
        if (cam_maneja && (xTaskGetTickCount() * portTICK_PERIOD_MS - last_web_cmd_ms) > 3000) {
            cam_maneja = false;         // se fue el que manejaba por acá
        }
        if (!cam_maneja) {
            cur_left = 0;
            cur_right = 0;
        }
        if (cam_maneja || ceros > 0) {
            if (!cam_maneja) ceros--;
            frame_len = simpleprotocol_encode_tc_throttle(frame_buf, cur_left, cur_right);
            uart_link_send(frame_buf, frame_len);
        }

        // Telemetría del Blackpill (TM_STATE, 1 Hz) para /diag. Sin bloquear, y
        // nunca mientras un update de firmware tiene la UART.
        if (!uart_link_is_paused()) {
            uint8_t rx[128];
            int n = uart_link_read(rx, sizeof rx, 0);
            if (n > 0) diag_on_uart_rx(rx, n);
        }
    }
}

void app_main(void) {
    // Inicializar NVS (requerido para Wi-Fi)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Crear cola para pasar comandos del hilo Web al hilo de Control (10 elementos)
    cmd_queue = xQueueCreate(10, sizeof(rover_cmd_msg_t));
    diag_init();

    // Inicializar periféricos
    uart_link_init();
    wifi_cfg_start();     // AP ROVER_WIFI siempre + red de casa si está configurada
    init_camera();
    start_webserver();

    // Arrancar la tarea principal de control, enviando tramas periódicas al STM32
    xTaskCreate(rover_control_task, "rover_ctrl", 4096, NULL, 5, NULL);
}
