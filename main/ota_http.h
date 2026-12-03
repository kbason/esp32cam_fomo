// ota_http.h – aktualizacja firmware przez Wi-Fi (ESP-IDF 5.x)
//
//   POST /ota        – ciało żądania = plik .bin aplikacji (build/<projekt>.bin),
//                      nagłówek X-OTA-Token: <token>. Po sukcesie płytka sama się restartuje.
//   GET  /ota/info   – JSON: nazwa płytki, projekt, wersja, data kompilacji,
//                      aktywna partycja, SHA ELF, czas pracy, stan rollbacku.
//
// Wymaga tablicy partycji z ota_0/ota_1 (patrz partitions.csv) oraz, dla
// automatycznego powrotu do poprzedniej wersji, CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *token;          // wymagany nagłówek X-OTA-Token (NULL/"" = bez tokenu – niezalecane)
    const char *board_name;     // np. "cam3" – zwracane w /ota/info
    void (*on_begin)(void);     // opcjonalnie: wołane przed zapisem (np. wstrzymaj pętlę FOMO)
    void (*on_fail)(void);      // opcjonalnie: wołane po nieudanej aktualizacji (np. wznów pętlę)
} ota_http_cfg_t;

// Dopisuje /ota i /ota/info do istniejącego serwera HTTP (np. Twojego na porcie 80).
esp_err_t ota_http_register(httpd_handle_t server, const ota_http_cfg_t *cfg);

// Dla firmware bez serwera HTTP: uruchamia mały serwer tylko z OTA.
esp_err_t ota_http_start(uint16_t port, const ota_http_cfg_t *cfg);

// WOŁAJ na samym początku app_main(). Jeśli działa świeżo wgrana wersja (czeka na
// potwierdzenie) i w ciągu `seconds` nie wywoła ota_mark_app_valid() – np. zawiesi się na
// łączeniu z Wi-Fi – płytka wraca do poprzedniej wersji i restartuje się.
void ota_rollback_guard(int seconds);

// WOŁAJ po udanym starcie (np. po uzyskaniu IP). Przy włączonym rollbacku nowa wersja,
// która tego nie wywoła, przy następnym restarcie zostanie zastąpiona poprzednią.
void ota_mark_app_valid(void);

#ifdef __cplusplus
}
#endif
