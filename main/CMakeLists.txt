idf_component_register(SRCS "main.c" "web_server.c" "uart_link.c" "rover_protocol.c" "ota_update.c" "fw_update.c" "wifi_cfg.c" "diag.c" "pasto.c"
                    INCLUDE_DIRS "."
                    EMBED_TXTFILES "www/manejo.html"
                    REQUIRES esp_timer app_update esp_app_format esp_partition esp_wifi esp_http_server nvs_flash esp_event driver esp32-camera)
