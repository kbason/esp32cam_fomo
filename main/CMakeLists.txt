idf_component_register(SRCS "ota_http.c" "board_id.c" "wifi_preview.cpp" "main.cpp" "wifi_preview.cpp" "udp_sender.c" "board_id.c" "ota_http.c"
                       INCLUDE_DIRS "."
                       REQUIRES ei_model_96_noeon_final esp_http_server esp_wifi nvs_flash esp_netif esp_event esp_timer app_update
                       PRIV_REQUIRES mbedtls)
target_compile_options(${COMPONENT_LIB} PRIVATE
-Wno-error -O0 
-Wno-error=format 
-Wno-error=unused-but-set-parameter 
"-Wa,-I${CMAKE_CURRENT_SOURCE_DIR}/../models/ei_model_96_noeon_final"
 )                    