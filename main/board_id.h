#pragma once
// Identyfikacja wezla po adresie MAC: jeden firmware na wszystkie kamery.
// Na podstawie MAC STA wybierane sa: numer kamery (CAM_ID -> pakiet UDP + LUT),
// statyczne IP i hostname. Tablica BOARDS[] jest w board_id.c.

#include <stdint.h>
#include "esp_err.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_CAM_UNKNOWN  0xFF

typedef struct {
    uint8_t     mac[6];   // MAC STA (linia "wifi:mode : sta (...)" w logu, NIE bssid)
    uint8_t     cam_id;   // 0..5: numer kamery = indeks LUT = CAM_ID w pakiecie UDP
    const char *ip;       // statyczne IP; NULL = DHCP
    const char *name;     // hostname widoczny w routerze
} board_t;

// Zawsze zwraca wskaznik (nigdy NULL). Dla nieznanego MAC:
// cam_id = BOARD_CAM_UNKNOWN, ip = NULL (DHCP), name = "cam_unknown".
// Pierwsze wywolanie czyta MAC i loguje wynik, kolejne zwracaja to samo.
const board_t *board_get(void);

// Po esp_netif_create_default_wifi_sta(), przed esp_wifi_start(): ustawia hostname.
void board_netif_setup(esp_netif_t *sta_netif);

// W obsludze WIFI_EVENT_STA_CONNECTED: wylacza DHCP i ustawia statyczne IP
// (jak w przykladzie IDF static_ip). esp_netif_set_ip_info() samo wysyla
// IP_EVENT_STA_GOT_IP, wiec reszta kodu czekajacego na IP dziala bez zmian.
// Dla plytki spoza tablicy nic nie robi (zostaje DHCP).
void board_apply_static_ip(esp_netif_t *sta_netif);

#ifdef __cplusplus
}
#endif
