// ota_http.c – patrz ota_http.h
#include "ota_http.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *TAG = "ota";

#define OTA_BUF_SIZE 4096
#define TOKEN_MAX    64

static char s_token[TOKEN_MAX];
static char s_board[24] = "?";
static void (*s_on_begin)(void);
static void (*s_on_fail)(void);
static volatile bool s_busy;

// ------------------------------------------------------------------ pomocnicze
static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(800));          // czas na wysłanie odpowiedzi HTTP
    esp_restart();
}

static esp_err_t reply(httpd_req_t *req, const char *status, const char *msg)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, msg);
}

static bool token_ok(httpd_req_t *req)
{
    if (s_token[0] == 0) return true;
    char got[TOKEN_MAX] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-OTA-Token", got, sizeof got) != ESP_OK) return false;
    return strcmp(got, s_token) == 0;
}

static void elf_sha_hex(char *out, size_t len)   // pierwsze 16 znaków wystarcza do porównania
{
    const esp_app_desc_t *d = esp_app_get_description();
    size_t n = 0;
    for (int i = 0; i < 8 && n + 2 < len; i++) n += snprintf(out + n, len - n, "%02x", d->app_elf_sha256[i]);
    out[n] = 0;
}

static const char *ota_state_str(void)
{
    esp_ota_img_states_t st;
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (esp_ota_get_state_partition(run, &st) != ESP_OK) return "brak_otadata";
    switch (st) {
    case ESP_OTA_IMG_NEW:            return "nowa";
    case ESP_OTA_IMG_PENDING_VERIFY: return "czeka_na_potwierdzenie";
    case ESP_OTA_IMG_VALID:          return "potwierdzona";
    case ESP_OTA_IMG_INVALID:        return "niepoprawna";
    case ESP_OTA_IMG_ABORTED:        return "przerwana";
    default:                         return "nieznany";
    }
}

// ------------------------------------------------------------------ GET /ota/info
static esp_err_t info_handler(httpd_req_t *req)
{
    const esp_app_desc_t *d = esp_app_get_description();
    const esp_partition_t *run = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    char sha[20];
    elf_sha_hex(sha, sizeof sha);
    char json[512];
    int n = snprintf(json, sizeof json,
        "{\"board\":\"%s\",\"project\":\"%s\",\"version\":\"%s\",\"date\":\"%s\",\"time\":\"%s\","
        "\"idf\":\"%s\",\"elf_sha\":\"%s\",\"partition\":\"%s\",\"next_partition\":\"%s\","
        "\"next_size\":%lu,\"state\":\"%s\",\"uptime_s\":%lld,\"free_heap\":%lu}",
        s_board, d->project_name, d->version, d->date, d->time, d->idf_ver, sha,
        run ? run->label : "?", next ? next->label : "brak",
        next ? (unsigned long)next->size : 0UL, ota_state_str(),
        (long long)(esp_timer_get_time() / 1000000), (unsigned long)esp_get_free_heap_size());
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, n);
}

// ------------------------------------------------------------------ POST /ota
static esp_err_t ota_handler(httpd_req_t *req)
{
    if (!token_ok(req)) return reply(req, "403 Forbidden", "zly token OTA\n");
    if (s_busy) return reply(req, "409 Conflict", "aktualizacja juz trwa\n");

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) return reply(req, "500 Internal Server Error",
                            "brak partycji OTA - wgraj raz przez USB wersje z partitions.csv (ota_0/ota_1)\n");
    size_t total = req->content_len;
    if (total == 0) return reply(req, "411 Length Required", "brak Content-Length\n");
    if (total > part->size) {
        char m[96];
        snprintf(m, sizeof m, "plik %u B > partycja %lu B\n", (unsigned)total, (unsigned long)part->size);
        return reply(req, "413 Payload Too Large", m);
    }

    uint8_t *buf = heap_caps_malloc(OTA_BUF_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!buf) return reply(req, "500 Internal Server Error", "brak pamieci\n");

    s_busy = true;
    if (s_on_begin) s_on_begin();
    ESP_LOGI(TAG, "start: %u B -> %s (0x%lx)", (unsigned)total, part->label, (unsigned long)part->address);

    esp_ota_handle_t h = 0;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h);
    size_t got = 0;
    int64_t t0 = esp_timer_get_time();
    int timeouts = 0;
    bool header_checked = false;
    char why[128] = "";

    while (err == ESP_OK && got < total) {
        size_t want = total - got < OTA_BUF_SIZE ? total - got : OTA_BUF_SIZE;
        int r = httpd_req_recv(req, (char *)buf, want);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            if (++timeouts > 6) { snprintf(why, sizeof why, "timeout odbioru"); err = ESP_ERR_TIMEOUT; }
            continue;
        }
        if (r <= 0) { snprintf(why, sizeof why, "zerwane polaczenie"); err = ESP_FAIL; break; }
        timeouts = 0;

        if (!header_checked) {     // obraz aplikacji ESP zaczyna się od 0xE9
            header_checked = true;
            if (buf[0] != 0xE9) { snprintf(why, sizeof why, "to nie jest plik aplikacji ESP (.bin)"); err = ESP_ERR_INVALID_ARG; break; }
        }
        err = esp_ota_write(h, buf, r);
        if (err != ESP_OK) { snprintf(why, sizeof why, "esp_ota_write: %s", esp_err_to_name(err)); break; }
        got += r;
        if ((got & 0x3FFFF) < (size_t)r) ESP_LOGI(TAG, "%u / %u kB", (unsigned)(got / 1024), (unsigned)(total / 1024));
    }

    if (err == ESP_OK) {
        err = esp_ota_end(h);       // sprawdza sumy kontrolne / SHA obrazu
        h = 0;
        if (err == ESP_ERR_OTA_VALIDATE_FAILED) snprintf(why, sizeof why, "obraz uszkodzony (zla suma kontrolna)");
        else if (err != ESP_OK) snprintf(why, sizeof why, "esp_ota_end: %s", esp_err_to_name(err));
    } else if (h) {
        esp_ota_abort(h);
    }
    if (err == ESP_OK) {
        err = esp_ota_set_boot_partition(part);
        if (err != ESP_OK) snprintf(why, sizeof why, "set_boot_partition: %s", esp_err_to_name(err));
    }
    free(buf);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nieudane: %s", why);
        s_busy = false;
        if (s_on_fail) s_on_fail();
        char m[160];
        snprintf(m, sizeof m, "BLAD: %s\n", why);
        return reply(req, "500 Internal Server Error", m);
    }

    float dt = (esp_timer_get_time() - t0) / 1e6f;
    ESP_LOGI(TAG, "OK: %u B w %.1f s, restart do %s", (unsigned)got, dt, part->label);
    char m[128];
    snprintf(m, sizeof m, "OK %u B w %.1f s -> %s, restart\n", (unsigned)got, dt, part->label);
    reply(req, "200 OK", m);
    xTaskCreate(restart_task, "ota_restart", 2048, NULL, 5, NULL);
    return ESP_OK;
}

// ------------------------------------------------------------------ publiczne
static void set_cfg(const ota_http_cfg_t *cfg)
{
    s_token[0] = 0;
    if (cfg && cfg->token) { strncpy(s_token, cfg->token, TOKEN_MAX - 1); s_token[TOKEN_MAX - 1] = 0; }
    if (cfg && cfg->board_name) { strncpy(s_board, cfg->board_name, sizeof s_board - 1); s_board[sizeof s_board - 1] = 0; }
    s_on_begin = cfg ? cfg->on_begin : NULL;
    s_on_fail  = cfg ? cfg->on_fail  : NULL;
    if (!s_token[0]) ESP_LOGW(TAG, "OTA bez tokenu - kazdy w sieci moze wgrac firmware");
}

esp_err_t ota_http_register(httpd_handle_t server, const ota_http_cfg_t *cfg)
{
    set_cfg(cfg);
    const httpd_uri_t up   = { .uri = "/ota",      .method = HTTP_POST, .handler = ota_handler,  .user_ctx = NULL };
    const httpd_uri_t info = { .uri = "/ota/info", .method = HTTP_GET,  .handler = info_handler, .user_ctx = NULL };
    esp_err_t e = httpd_register_uri_handler(server, &up);
    if (e == ESP_OK) e = httpd_register_uri_handler(server, &info);
    if (e != ESP_OK) ESP_LOGE(TAG, "rejestracja /ota: %s (za malo max_uri_handlers?)", esp_err_to_name(e));
    else ESP_LOGI(TAG, "OTA gotowe: POST /ota, GET /ota/info (partycja: %s, stan: %s)",
                  esp_ota_get_running_partition()->label, ota_state_str());
    return e;
}

esp_err_t ota_http_start(uint16_t port, const ota_http_cfg_t *cfg)
{
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.server_port      = port;
    c.ctrl_port        = 32700;          // inny niż domyślny, gdyby działał drugi serwer
    c.core_id          = 0;              // rdzeń Wi-Fi
    c.task_priority    = tskIDLE_PRIORITY + 2;
    c.stack_size       = 6144;
    c.max_open_sockets = 3;
    c.lru_purge_enable = true;
    httpd_handle_t srv = NULL;
    esp_err_t e = httpd_start(&srv, &c);
    if (e != ESP_OK) { ESP_LOGE(TAG, "httpd_start: %s", esp_err_to_name(e)); return e; }
    return ota_http_register(srv, cfg);
}

static esp_timer_handle_t s_guard;

static void guard_cb(void *arg)
{
    ESP_LOGE(TAG, "nowa wersja nie potwierdzona na czas - powrot do poprzedniej");
    esp_ota_mark_app_invalid_rollback_and_reboot();
    esp_restart();   // gdyby rollback był niemożliwy (brak drugiej wersji)
}

void ota_rollback_guard(int seconds)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    if (esp_ota_get_state_partition(run, &st) != ESP_OK || st != ESP_OTA_IMG_PENDING_VERIFY) return;
    const esp_timer_create_args_t a = { .callback = guard_cb, .name = "ota_guard" };
    if (esp_timer_create(&a, &s_guard) == ESP_OK) {
        esp_timer_start_once(s_guard, (uint64_t)seconds * 1000000ULL);
        ESP_LOGW(TAG, "nowa wersja na probe: %d s na potwierdzenie", seconds);
    }
}

void ota_mark_app_valid(void)
{
    if (s_guard) { esp_timer_stop(s_guard); esp_timer_delete(s_guard); s_guard = NULL; }
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    if (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
        if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK)
            ESP_LOGI(TAG, "nowa wersja potwierdzona (%s) - rollback anulowany", run->label);
    }
}
