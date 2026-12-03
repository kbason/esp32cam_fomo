#include <string.h>
#include "esp_log.h"
#include "esp_mac.h"
#include "board_id.h"

static const char *TAG = "board";

// Adresy plytek SPOZA puli DHCP routera (pula .100-.199 -> kamery .200-.205).
// Mozna nadpisac w wifi_secrets.h (jesli jest dolaczony przed tym plikiem) albo -D.
#ifndef NET_GW
#define NET_GW   "192.168.1.1"
#endif
#ifndef NET_MASK
#define NET_MASK "255.255.255.0"
#endif
#ifndef NET_DNS
#define NET_DNS  "192.168.1.1"
#endif

// Ta sama tablica co w firmware podgladu (MJPEG + capture). Nowa plytka:
// wgraj firmware, przepisz MAC z logu "MAC STA: ...", dopisz wiersz.
static const board_t BOARDS[] = {
    { {0x28, 0x84, 0x85, 0x61, 0x12, 0x3C}, 0, "192.168.1.200", "cam0" },
    { {0x28, 0x84, 0x85, 0x61, 0x13, 0xA0}, 1, "192.168.1.201", "cam1" },
    { {0x28, 0x84, 0x85, 0x61, 0x11, 0xA8}, 2, "192.168.1.202", "cam2" },
    { {0x28, 0x84, 0x85, 0x9E, 0xF5, 0x7C}, 3, "192.168.1.203", "cam3" },
    { {0x28, 0x84, 0x85, 0x9E, 0xF5, 0x8C}, 4, "192.168.1.204", "cam4" },
    { {0x28, 0x84, 0x85, 0x61, 0x13, 0x8C}, 5, "192.168.1.205", "cam5" },
};

static board_t        s_unknown = { {0}, BOARD_CAM_UNKNOWN, NULL, "cam_unknown" };
static const board_t *s_board   = NULL;

const board_t *board_get(void)
{
    if (s_board) return s_board;

    uint8_t mac[6] = {0};
    esp_err_t e = esp_read_mac(mac, ESP_MAC_WIFI_STA);   // z eFuse, dziala przed startem WiFi
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "esp_read_mac: 0x%x", e);
    }
    ESP_LOGI(TAG, "MAC STA: " MACSTR, MAC2STR(mac));

    for (size_t i = 0; i < sizeof(BOARDS) / sizeof(BOARDS[0]); i++) {
        if (memcmp(mac, BOARDS[i].mac, 6) == 0) {
            s_board = &BOARDS[i];
            ESP_LOGI(TAG, "plytka %s: CAM_ID %u, IP %s",
                     s_board->name, (unsigned)s_board->cam_id, s_board->ip ? s_board->ip : "DHCP");
            return s_board;
        }
    }

    memcpy(s_unknown.mac, mac, 6);
    s_board = &s_unknown;
    ESP_LOGE(TAG, "MAC nie ma w BOARDS[] -> DHCP, CAM_ID %u, bez LUT. Dopisz plytke w board_id.c",
             (unsigned)BOARD_CAM_UNKNOWN);
    return s_board;
}

void board_netif_setup(esp_netif_t *sta_netif)
{
    const board_t *b = board_get();
    if (!sta_netif || !b->name) return;
    esp_err_t e = esp_netif_set_hostname(sta_netif, b->name);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "set_hostname: 0x%x", e);
    }
}

void board_apply_static_ip(esp_netif_t *sta_netif)
{
    const board_t *b = board_get();
    if (!sta_netif || !b->ip) return;      // nieznana plytka -> DHCP

    esp_err_t e = esp_netif_dhcpc_stop(sta_netif);
    if (e != ESP_OK && e != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
        ESP_LOGE(TAG, "dhcpc_stop: 0x%x", e);
        return;
    }

    esp_netif_ip_info_t ip = { 0 };
    if (esp_netif_str_to_ip4(b->ip,    &ip.ip)      != ESP_OK ||
        esp_netif_str_to_ip4(NET_MASK, &ip.netmask) != ESP_OK ||
        esp_netif_str_to_ip4(NET_GW,   &ip.gw)      != ESP_OK) {
        ESP_LOGE(TAG, "zly format adresu w BOARDS[] / NET_*");
        return;
    }
    e = esp_netif_set_ip_info(sta_netif, &ip);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "set_ip_info: 0x%x", e);
        return;
    }

    esp_netif_dns_info_t dns = { 0 };
    dns.ip.type = ESP_IPADDR_TYPE_V4;
    if (esp_netif_str_to_ip4(NET_DNS, &dns.ip.u_addr.ip4) == ESP_OK) {
        esp_netif_set_dns_info(sta_netif, ESP_NETIF_DNS_MAIN, &dns);
    }
}
