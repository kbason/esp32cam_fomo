#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_camera.h"

// Interpreter TFLite i arena tworzone raz, a nie przy kazdej klatce.
// Wymaga zmienionego tflite_micro.h w SDK (szukaj EI_PERSISTENT_INTERPRETER).
// Zakomentuj, zeby wrocic do oryginalnego zachowania SDK.
#define EI_PERSISTENT_INTERPRETER 1
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

static const char *TAG = "fomo";

// Podglad przez WiFi (wifi_preview.cpp): wpisz w przegladarce IP z logu.
#include "wifi_preview.h"
#include "esp_http_server.h"
httpd_handle_t wifi_preview_server(void);   // z wifi_preview.cpp (mozna tez dopisac do wifi_preview.h)

// OTA (aktualizacja przez Wi-Fi, ten sam modul co w firmware podgladu):
//   POST http://<ip>/ota       plik build/<projekt>.bin, naglowek X-OTA-Token
//   GET  http://<ip>/ota/info  wersja, partycja, stan
//   Wgrywanie z PC: python wgraj_ota.py (z folderu tego projektu)
#include "ota_http.h"
#ifndef OTA_TOKEN
#define OTA_TOKEN "inzynierka-ota"   // ten sam co TOKEN w wgraj_ota.py (mozna nadpisac w wifi_secrets.h)
#endif
#define OTA_CONFIRM_S  60            // swiezo wgrana wersja ma tyle sekund na 1. udana inferencje

// Wysylanie wynikow detekcji po UDP do komputera (udp_sender.c),
// odbior: python fomo_udp_receiver.py
#include "esp_timer.h"
#include "udp_sender.h"

#include "wifi_secrets.h"   // UDP_TARGET_IP, UDP_TARGET_PORT

#ifndef UDP_TARGET_IP
#error "Brak UDP_TARGET_IP w wifi_secrets.h"
#endif
#ifndef UDP_TARGET_PORT
#define UDP_TARGET_PORT  5005
#endif

// Numer kamery (CAM_ID w pakiecie UDP), statyczne IP i LUT wybierane po MAC
// z tablicy BOARDS[] w board_id.c -> jeden firmware na wszystkie wezly.
#include "board_id.h"

static const board_t *s_board = nullptr;

// ---------------------------------------------------------------------------
// LUT (metoda B2): undistort + squash 320x240 -> 96x96 w jednym przebiegu.
// Naglowki lut_camN.h generuje calib_lut.py / calib_gui.py (zakladka LUT).
// Wszystkie 6 lezy w main/ obok main.cpp i wszystkie ida do flasha
// (6 x 36 kB = 216 kB); w runtime wybierana jest tablica wg cam_id z board_id.c.
//
// USE_LUT 0 = stary tryb: kamera 96x96, bez korekcji dystorsji
//             (np. do porownania metody A i B2 na tym samym firmware).
// ---------------------------------------------------------------------------
#define USE_LUT  1

#if USE_LUT
#include "lut_cam0.h"
#include "lut_cam1.h"
#include "lut_cam2.h"
#include "lut_cam3.h"
#include "lut_cam4.h"
#include "lut_cam5.h"

#define LUT_OUT      96          // LUT zawsze daje 96x96
#define LUT_Q        7           // Q9.7: wspolrzedna zrodlowa * 128
#define LUT_FMASK    ((1u << LUT_Q) - 1u)
#define LUT_INVALID  0xFFFFu     // brak piksela zrodlowego
#define LUT_FILL     0           // kolor dla 0xFFFF; MUSI byc taki sam jak fill w apply_lut (Python)

// Kamera w QVGA, bo w tej rozdzielczosci byla kalibracja.
#define CAM_WIDTH      320
#define CAM_HEIGHT     240
#define CAM_FRAMESIZE  FRAMESIZE_QVGA

// Kontrola rozmiaru i typu kazdej tablicy (blad kompilacji zamiast smieci w obrazie)
#define LUT_CHECK(n)                                                                              \
    static_assert(sizeof(lut_cam##n##_x) / sizeof(lut_cam##n##_x[0]) == LUT_OUT * LUT_OUT,        \
                  "lut_cam" #n "_x: zly rozmiar tablicy");                                        \
    static_assert(sizeof(lut_cam##n##_y) / sizeof(lut_cam##n##_y[0]) == LUT_OUT * LUT_OUT,        \
                  "lut_cam" #n "_y: zly rozmiar tablicy");                                        \
    static_assert(sizeof(lut_cam##n##_x[0]) == 2 && sizeof(lut_cam##n##_y[0]) == 2,               \
                  "lut_cam" #n ": oczekiwano uint16_t")
LUT_CHECK(0); LUT_CHECK(1); LUT_CHECK(2); LUT_CHECK(3); LUT_CHECK(4); LUT_CHECK(5);

typedef struct { const uint16_t *x; const uint16_t *y; } lut_t;

// indeks = cam_id z board_id.c
static const lut_t LUTS[] = {
    { lut_cam0_x, lut_cam0_y },
    { lut_cam1_x, lut_cam1_y },
    { lut_cam2_x, lut_cam2_y },
    { lut_cam3_x, lut_cam3_y },
    { lut_cam4_x, lut_cam4_y },
    { lut_cam5_x, lut_cam5_y },
};
#define LUT_COUNT  (sizeof(LUTS) / sizeof(LUTS[0]))

// nullptr = plytka spoza tablicy: bez korekcji, sam squash 320x240 -> model (z ostrzezeniem)
static const lut_t *s_lut = nullptr;
#else
// Kamera pracuje w 96x96 (najmniejszy rozmiar w sterowniku esp32-camera).
#define CAM_WIDTH      96
#define CAM_HEIGHT     96
#define CAM_FRAMESIZE  FRAMESIZE_96X96
#endif

// Jesli model ma inne wejscie niz 96x96 (np. 48x48), wynik (LUT albo klatka 96x96)
// jest dalej skalowany programowo w gray_to_ei(), wiec zmiana modelu = zmiana
// jednej nazwy w REQUIRES w main/CMakeLists.txt. Dataset musi przejsc to samo.

// Piny kamery: ESP32-S3 CAM (OV3660), uklad jak w ESP32-S3-EYE / Freenove S3 CAM
#define CAM_XCLK_HZ    24000000   // bylo 10 MHz

#define CAM_PIN_PWDN   -1
#define CAM_PIN_RESET  -1
#define CAM_PIN_XCLK   15
#define CAM_PIN_SIOD    4
#define CAM_PIN_SIOC    5
#define CAM_PIN_D7     16
#define CAM_PIN_D6     17
#define CAM_PIN_D5     18
#define CAM_PIN_D4     12
#define CAM_PIN_D3     10
#define CAM_PIN_D2      8
#define CAM_PIN_D1      9
#define CAM_PIN_D0     11
#define CAM_PIN_VSYNC   6
#define CAM_PIN_HREF    7
#define CAM_PIN_PCLK   13

// ---------------------------------------------------------------------------
// Arena modelu (tryb EI_PERSISTENT_INTERPRETER)
// ---------------------------------------------------------------------------
#define ARENA_IN_INTERNAL  1              // 1 = probuj RAM wewnetrzny, 0 = zawsze PSRAM (do porownania)
#define ARENA_EXTRA        (128 * 1024)    // zapas na bufory kerneli ESP-NN S3
#define INTERNAL_RESERVE   (80 * 1024)    // tyle RAM wewn. musi zostac dla WiFi/lwIP/HTTP po alokacji areny

#define EI_W  EI_CLASSIFIER_INPUT_WIDTH
#define EI_H  EI_CLASSIFIER_INPUT_HEIGHT

// ---------------------------------------------------------------------------
// Statystyki czasow: srednia i max z kazdych STATS_EVERY klatek
// ---------------------------------------------------------------------------
#define STATS_EVERY    50
#define LOG_PER_FRAME  0    // 0 = bez logow co klatke (kazda linia na UART tez kosztuje czas)
#define HEAP_CHECK     0    // 1 = heap_caps_check_integrity_all() przed/po inferencji (tylko do debugowania,
                            //     przy heap poisoning "comprehensive" kosztuje ~400 ms na klatke)

// main.cpp jest kompilowany z -O0 (obejscie ICE GCC w naglowkach Edge Impulse).
// Petle przetwarzania obrazu nie dotykaja kodu EI, wiec optymalizujemy tylko je.
#define HOT_O2  __attribute__((optimize("O2")))

enum {
    ST_WAIT,    // czekanie w esp_camera_fb_get()
    ST_AGE,     // wiek klatki przy odbiorze (koniec klatki w sterowniku -> fb_get)
    ST_LUT,     // undistort + squash (LUT)
    ST_SCALE,   // skalowanie do wejscia modelu + konwersja na float
    ST_DSP,     // DSP Edge Impulse
    ST_CLS,     // klasyfikacja (FOMO)
    ST_RUN,     // run_classifier() w calosci (DSP + klasyfikacja + reszta: alokacje, postprocessing)
    ST_OUT,     // podglad WiFi + wysylka UDP
    ST_E2E,     // od konca klatki w sterowniku do wyslania pakietu UDP
    ST_LOOP,    // okres petli (1/FPS), z logami i kontrolami sterty
    ST_COUNT
};
static const char *const ST_NAME[ST_COUNT] = {
    "czekanie na klatke", "wiek klatki", "LUT", "skalowanie+float",
    "DSP", "klasyfikacja", "run_classifier calosc", "podglad+UDP", "klatka->UDP", "okres petli",
};
typedef struct { uint64_t sum; uint32_t max; uint32_t n; } stat_t;
static stat_t st[ST_COUNT];

static inline void stat_add(int k, int64_t us)
{
    if (us < 0) us = 0;
    st[k].sum += (uint64_t)us;
    if ((uint64_t)us > st[k].max) st[k].max = (uint32_t)us;
    st[k].n++;
}

static void stats_print_and_reset(void)
{
    ESP_LOGI(TAG, "--- czasy z ostatnich %d klatek [us]: srednia / max ---", STATS_EVERY);
    for (int k = 0; k < ST_COUNT; k++) {
        if (st[k].n == 0) continue;
        ESP_LOGI(TAG, "  %-20s %8lu / %8lu", ST_NAME[k],
                 (unsigned long)(st[k].sum / st[k].n), (unsigned long)st[k].max);
    }
    if (st[ST_LOOP].n && st[ST_LOOP].sum) {
        ESP_LOGI(TAG, "  FPS %.2f", st[ST_LOOP].n * 1e6 / (double)st[ST_LOOP].sum);
    }
    ESP_LOGI(TAG, "  RAM wewn.: wolne %u B, najmniej od startu %u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
    memset(st, 0, sizeof(st));
}

static esp_err_t camera_init(void)
{
    camera_config_t cfg = {};
    cfg.pin_pwdn = CAM_PIN_PWDN;
    cfg.pin_reset = CAM_PIN_RESET;
    cfg.pin_xclk = CAM_PIN_XCLK;
    cfg.pin_sccb_sda = CAM_PIN_SIOD;
    cfg.pin_sccb_scl = CAM_PIN_SIOC;
    cfg.pin_d7 = CAM_PIN_D7;
    cfg.pin_d6 = CAM_PIN_D6;
    cfg.pin_d5 = CAM_PIN_D5;
    cfg.pin_d4 = CAM_PIN_D4;
    cfg.pin_d3 = CAM_PIN_D3;
    cfg.pin_d2 = CAM_PIN_D2;
    cfg.pin_d1 = CAM_PIN_D1;
    cfg.pin_d0 = CAM_PIN_D0;
    cfg.pin_vsync = CAM_PIN_VSYNC;
    cfg.pin_href = CAM_PIN_HREF;
    cfg.pin_pclk = CAM_PIN_PCLK;

    // 20 MHz: kamera daje klatki ok. 2x czesciej -> mniejszy wiek klatki (opoznienie).
    // Jesli w logu czesto pojawia sie EV-VSYNC-OVF / FB-OVF albo klatki sa uszkodzone,
    // zmniejsz CAM_XCLK_HZ do 16 MHz albo 10 MHz. XCLK nie zmienia geometrii -> LUT wazna.
    cfg.xclk_freq_hz = CAM_XCLK_HZ;
    cfg.ledc_timer = LEDC_TIMER_0;
    cfg.ledc_channel = LEDC_CHANNEL_0;

    cfg.pixel_format = PIXFORMAT_GRAYSCALE;
    cfg.frame_size = CAM_FRAMESIZE;
    cfg.fb_count = 2;                       // kamera robi kolejna klatke, gdy liczymy poprzednia
#if USE_LUT
    cfg.fb_location = CAMERA_FB_IN_PSRAM;   // 2 x 76.8 kB nie zmiesci sie w wewn. RAM obok WiFi
#else
    cfg.fb_location = CAMERA_FB_IN_DRAM;    // 2 x 9 kB, szybciej niz PSRAM
#endif
    cfg.grab_mode = CAMERA_GRAB_LATEST;     // zawsze najswiezsza klatka
    return esp_camera_init(&cfg);
}

// bufor wejsciowy dla EI (float, 0xRRGGBB na piksel; dla grayscale R=G=B)
// (w PSRAM: 96x96x4 B = 36 kB, szkoda na to wewnetrznego RAM-u, ktorego brakuje WiFi)
static float *ei_buf = nullptr;

// kopia surowych bajtow grayscale (po skalowaniu), do podgladu przez WiFi
static uint8_t gray_raw[EI_W * EI_H];

#if USE_LUT
// wynik LUT 96x96 (9 kB w wewn. RAM; framebuffery przeniesione do PSRAM zwolnily 18 kB)
static uint8_t lut_out[LUT_OUT * LUT_OUT];

// Undistort + squash przez LUT, jeden kanal (grayscale).
// Arytmetyka 1:1 z apply_lut() w calib_lut.py:
//   x0 = sx >> 7, fx = sx & 127 (tak samo y), x1 = min(x0+1, W-1), y1 = min(y0+1, H-1)
//   out = ((p00*(128-fx) + p10*fx)*(128-fy) + (p01*(128-fx) + p11*fx)*fy) >> 14
// (obciecie w dol, bez zaokraglania - tak samo jak w Pythonie)
HOT_O2 static void lut_apply_gray(const lut_t *lut, const uint8_t *src, uint8_t *dst)
{
    const uint16_t *__restrict lx = lut->x;
    const uint16_t *__restrict ly = lut->y;
    for (int i = 0; i < LUT_OUT * LUT_OUT; i++) {
        const uint32_t sx = lx[i];
        const uint32_t sy = ly[i];
        if (sx == LUT_INVALID || sy == LUT_INVALID) {
            dst[i] = LUT_FILL;
            continue;
        }
        const uint32_t x0 = sx >> LUT_Q, fx = sx & LUT_FMASK;
        const uint32_t y0 = sy >> LUT_Q, fy = sy & LUT_FMASK;
        const uint32_t dx = (x0 + 1 < CAM_WIDTH)  ? 1 : 0;            // zabezpieczenie krawedzi
        const uint32_t dy = (y0 + 1 < CAM_HEIGHT) ? CAM_WIDTH : 0;

        const uint8_t *p = src + y0 * CAM_WIDTH + x0;
        const uint32_t top = p[0]  * ((1u << LUT_Q) - fx) + p[dx]      * fx;   // p00, p10
        const uint32_t bot = p[dy] * ((1u << LUT_Q) - fx) + p[dy + dx] * fx;   // p01, p11
        dst[i] = (uint8_t)((top * ((1u << LUT_Q) - fy) + bot * fy) >> (2 * LUT_Q));
    }
}
#endif

HOT_O2 static inline void store_pixel(int idx, uint8_t g)
{
    gray_raw[idx] = g;
    ei_buf[idx] = (float)(((uint32_t)g << 16) | ((uint32_t)g << 8) | g);
}

// Skaluje obraz grayscale (sw x sh) do rozmiaru modelu (EI_W x EI_H)
// i zapisuje go w ei_buf. Zmniejszanie: usrednianie blokow (area average).
// Powiekszanie: najblizszy sasiad (blok ma wtedy min. 1 piksel).
HOT_O2 static void gray_to_ei(const uint8_t *src, int sw, int sh)
{
    if (sw == EI_W && sh == EI_H) {
        for (int i = 0; i < EI_W * EI_H; i++) {
            store_pixel(i, src[i]);
        }
        return;
    }

    for (int y = 0; y < EI_H; y++) {
        int y0 = y * sh / EI_H;
        int y1 = (y + 1) * sh / EI_H;
        if (y1 <= y0) y1 = y0 + 1;

        for (int x = 0; x < EI_W; x++) {
            int x0 = x * sw / EI_W;
            int x1 = (x + 1) * sw / EI_W;
            if (x1 <= x0) x1 = x0 + 1;

            uint32_t sum = 0;
            for (int yy = y0; yy < y1; yy++) {
                const uint8_t *row = src + yy * sw;
                for (int xx = x0; xx < x1; xx++) {
                    sum += row[xx];
                }
            }
            store_pixel(y * EI_W + x, (uint8_t)(sum / (uint32_t)((y1 - y0) * (x1 - x0))));
        }
    }
}

static int ei_get_data(size_t offset, size_t length, float *out_ptr)
{
    memcpy(out_ptr, ei_buf + offset, length * sizeof(float));
    return 0;
}

#ifdef EI_PERSISTENT_INTERPRETER
static uint8_t    *g_arena = nullptr;
static size_t      g_arena_size = 0;
static const char *g_arena_where = "brak";

// Wywolac w app_main PRZED startem WiFi: wtedy w RAM wewn. jest najwiecej miejsca.
static void arena_prealloc(void)
{
    size_t size = ((size_t)EI_CLASSIFIER_TFLITE_LARGEST_ARENA_SIZE + ARENA_EXTRA + 15) & ~(size_t)15;
    size_t free0   = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#if ARENA_IN_INTERNAL
    if (largest >= size && free0 >= size + INTERNAL_RESERVE) {
        g_arena = (uint8_t *)heap_caps_aligned_alloc(16, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (g_arena) g_arena_where = "RAM wewnetrzny";
    }
#endif
    if (!g_arena) {
        g_arena = (uint8_t *)heap_caps_aligned_alloc(16, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (g_arena) g_arena_where = "PSRAM";
    }
    g_arena_size = g_arena ? size : 0;
    ESP_LOGI(TAG, "arena %u B -> %s (RAM wewn. przed: wolne %u B, najwiekszy blok %u B; po: wolne %u B)",
             (unsigned)size, g_arena_where, (unsigned)free0, (unsigned)largest,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

// Wolane przez SDK (tflite_micro.h) raz, przy budowie interpretera.
void *ei_user_arena(size_t *size)
{
    if (!g_arena || *size > g_arena_size) {
        ESP_LOGE(TAG, "ei_user_arena: potrzeba %u B, jest %u B", (unsigned)*size, (unsigned)g_arena_size);
        return nullptr;
    }
    *size = g_arena_size;      // interpreter dostaje cala arene (z ARENA_EXTRA)
    return g_arena;
}
#endif

#if EI_CLASSIFIER_OBJECT_DETECTION
// nazwa klasy z FOMO -> indeks w ei_classifier_inferencing_categories[] (do pakietu UDP)
static uint8_t label_to_id(const char *label)
{
    for (uint8_t k = 0; k < EI_CLASSIFIER_LABEL_COUNT; k++) {
        if (strcmp(ei_classifier_inferencing_categories[k], label) == 0) {
            return k;
        }
    }
    return 255;   // nieznana klasa
}
#endif

// Na czas zapisu OTA petla FOMO stoi: mniej ruchu na Wi-Fi (podglad, UDP) i w PSRAM/flash,
// szybsze wgrywanie. Po sukcesie i tak jest restart, po bledzie petla rusza dalej.
static volatile bool s_ota_busy = false;
static void ota_on_begin(void) { s_ota_busy = true; }
static void ota_on_fail(void)  { s_ota_busy = false; }

// Cala petla inferencji na core 1 (kamera i app_main siedza na core 0).
static void inference_task(void *arg)
{
    // punkt odniesienia: ile najmniej wolnej pamieci bylo do tej pory
    size_t int_min0 = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    size_t ps_min0  = heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM);
    bool first = true;
    int64_t t_prev_req = 0;     // poczatek poprzedniej iteracji (okres petli)
    uint32_t frame_no = 0;

    while (1) {
        if (s_ota_busy) {
            vTaskDelay(pdMS_TO_TICKS(100));
            t_prev_req = 0;                            // nie psuj statystyki okresu
            continue;
        }

        int64_t t_req = esp_timer_get_time();
        if (t_prev_req) stat_add(ST_LOOP, t_req - t_prev_req);
        t_prev_req = t_req;

        camera_fb_t *fb = esp_camera_fb_get();
        int64_t t_capture_us = esp_timer_get_time();   // moment odebrania klatki (do statystyk)
        if (!fb) {
            ESP_LOGE(TAG, "fb_get failed");
            vTaskDelay(pdMS_TO_TICKS(500));
            t_prev_req = 0;                            // nie psuj statystyki okresu
            continue;
        }
        stat_add(ST_WAIT, t_capture_us - t_req);

        // Znacznik czasu ze sterownika kamery (esp_timer) - z pomiarow wynika, ze stawiany
        // na poczatku klatki. Idzie do pakietu UDP jako czas zrobienia zdjecia.
        // Jesli wartosc jest bez sensu (inny zegar w tej wersji sterownika), bierzemy
        // moment odebrania klatki.
        int64_t t_frame_us = (int64_t)fb->timestamp.tv_sec * 1000000LL + (int64_t)fb->timestamp.tv_usec;
        if (t_frame_us > 0 && t_frame_us <= t_capture_us) {
            stat_add(ST_AGE, t_capture_us - t_frame_us);
        } else {
            t_frame_us = t_capture_us;
        }

        if (fb->width != CAM_WIDTH || fb->height != CAM_HEIGHT) {
            ESP_LOGE(TAG, "nieoczekiwany rozmiar klatki: %dx%d (oczekiwano %dx%d)",
                     (int)fb->width, (int)fb->height, CAM_WIDTH, CAM_HEIGHT);
            esp_camera_fb_return(fb);
            vTaskDelay(pdMS_TO_TICKS(500));
            t_prev_req = 0;
            continue;
        }

        // --- przygotowanie wejscia modelu ---
        int64_t t0 = esp_timer_get_time();
        int64_t t1 = t0;
#if USE_LUT
        if (s_lut) {
            lut_apply_gray(s_lut, fb->buf, lut_out);
            esp_camera_fb_return(fb);                  // oddaj bufor kamerze jak najwczesniej
            t1 = esp_timer_get_time();
            gray_to_ei(lut_out, LUT_OUT, LUT_OUT);
        } else
#endif
        {
            // bez LUT: USE_LUT 0 (klatka 96x96) albo nieznana plytka (squash 320x240 bez undistort)
            gray_to_ei(fb->buf, fb->width, fb->height);
            esp_camera_fb_return(fb);
        }
        int64_t t2 = esp_timer_get_time();
        int64_t lut_us   = t1 - t0;
        int64_t scale_us = t2 - t1;
#if USE_LUT
        if (s_lut) stat_add(ST_LUT, lut_us);
#endif
        stat_add(ST_SCALE, scale_us);

        signal_t signal;
        signal.total_length = EI_W * EI_H;
        signal.get_data = &ei_get_data;

        ei_impulse_result_t result = { 0 };
#if HEAP_CHECK
        heap_caps_check_integrity_all(true);
#endif
        int64_t t_run0 = esp_timer_get_time();
        EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);
        int64_t t_run1 = esp_timer_get_time();
#if HEAP_CHECK
        heap_caps_check_integrity_all(true);
#endif
        if (res != EI_IMPULSE_OK) {
            ESP_LOGE(TAG, "run_classifier failed: %d", res);
            vTaskDelay(pdMS_TO_TICKS(500));
            t_prev_req = 0;
            continue;
        }
        stat_add(ST_DSP, result.timing.dsp_us);
        stat_add(ST_CLS, result.timing.classification_us);
        stat_add(ST_RUN, t_run1 - t_run0);

        int64_t t3 = esp_timer_get_time();

        // klatka + ramki do przegladarki
        {
            preview_box_t pb[16];
            int npb = 0;
#if EI_CLASSIFIER_OBJECT_DETECTION
            for (size_t i = 0; i < result.bounding_boxes_count && npb < 16; i++) {
                const ei_impulse_result_bounding_box_t &bb = result.bounding_boxes[i];
                if (bb.value == 0) continue;
                pb[npb++] = { bb.label, bb.value, bb.x, bb.y, bb.width, bb.height };
            }
#endif
            wifi_preview_update(gray_raw, pb, npb);
        }

        // wyniki do komputera po UDP (pakiet idzie co klatke, takze bez detekcji)
        {
            udp_det_t dets[UDP_MAX_DETS];
            uint8_t ndet = 0;
#if EI_CLASSIFIER_OBJECT_DETECTION
            for (size_t i = 0; i < result.bounding_boxes_count && ndet < UDP_MAX_DETS; i++) {
                const ei_impulse_result_bounding_box_t &bb = result.bounding_boxes[i];
                if (bb.value == 0) continue;
                udp_det_t &d = dets[ndet++];
                d.class_id = label_to_id(bb.label);
                d.x    = (uint16_t)bb.x;
                d.y    = (uint16_t)bb.y;
                d.w    = (uint16_t)bb.width;
                d.h    = (uint16_t)bb.height;
                d.conf = bb.value;
            }
#endif
            // infer_ms = caly czas przetwarzania klatki na wezle:
            // LUT + skalowanie + DSP + klasyfikacja (wczesniej tylko DSP + klasyfikacja)
            uint16_t infer_ms = (uint16_t)((lut_us + scale_us
                                            + result.timing.dsp_us
                                            + result.timing.classification_us) / 1000);
            // czas zrobienia zdjecia (znacznik sterownika), a nie odebrania klatki:
            // PC moze dopasowac detekcje do pozycji robota z tej chwili
            udp_sender_send(dets, ndet, t_frame_us, infer_ms, EI_W, EI_H);
        }

        int64_t t4 = esp_timer_get_time();
        stat_add(ST_OUT, t4 - t3);
        stat_add(ST_E2E, t4 - t_frame_us);

        if (first) {
            first = false;
            // Kamera + model + Wi-Fi dzialaja -> potwierdz wersje (anuluje rollback po OTA)
            ota_mark_app_valid();
            ESP_LOGI(TAG, "pamiec zajeta przez 1. inferencje: internal %u B, psram %u B",
                     (unsigned)(int_min0 - heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)),
                     (unsigned)(ps_min0  - heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM)));
        }

#if LOG_PER_FRAME
        ESP_LOGI(TAG, "czasy [us]: czekanie %lld, LUT %lld, skalowanie %lld, DSP %lld, klasyfikacja %lld",
                 (long long)(t_capture_us - t_req), (long long)lut_us, (long long)scale_us,
                 (long long)result.timing.dsp_us, (long long)result.timing.classification_us);

#if EI_CLASSIFIER_OBJECT_DETECTION
        // FOMO / detekcja obiektow
        if (result.bounding_boxes_count == 0) {
            ESP_LOGI(TAG, "brak detekcji");
        }
        for (size_t i = 0; i < result.bounding_boxes_count; i++) {
            ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
            if (bb.value == 0) continue;
            ESP_LOGI(TAG, "%s (%.2f) x=%lu y=%lu w=%lu h=%lu",
                     bb.label, bb.value,
                     (unsigned long)bb.x, (unsigned long)bb.y,
                     (unsigned long)bb.width, (unsigned long)bb.height);
        }
#else
        // zwykly klasyfikator
        for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
            ESP_LOGI(TAG, "%s: %.2f", result.classification[i].label, result.classification[i].value);
        }
#endif
#endif // LOG_PER_FRAME

        if (++frame_no % STATS_EVERY == 0) {
            stats_print_and_reset();
        }

        // 1 tick: oddaje czas zadaniu IDLE1, zeby nie wyzwolic watchdoga
        vTaskDelay(1);
    }
}

extern "C" void app_main(void)
{
    // Swiezo wgrana przez OTA wersja ma OTA_CONFIRM_S na pierwsza udana inferencje
    // (ota_mark_app_valid() w inference_task), inaczej plytka sama wraca do poprzedniej.
    // Po wgraniu przez USB nic nie robi.
    ota_rollback_guard(OTA_CONFIRM_S);

    // Kim jestem: MAC -> cam_id / IP / hostname (log "board: plytka camN ...")
    s_board = board_get();
#if USE_LUT
    if (s_board->cam_id < LUT_COUNT) {
        s_lut = &LUTS[s_board->cam_id];
        ESP_LOGI(TAG, "LUT: lut_cam%u", (unsigned)s_board->cam_id);
    } else {
        ESP_LOGE(TAG, "brak LUT dla tej plytki -> obraz BEZ korekcji dystorsji (sam squash 320x240 -> %dx%d)",
                 EI_W, EI_H);
    }
#endif

    // Blad kamery / pamieci NIE konczy app_main: Wi-Fi i OTA startuja i tak,
    // zeby dalo sie wgrac poprawiony firmware bez rozkrecania obudowy.
    bool node_ok = true;
    esp_err_t err = camera_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "camera init failed: 0x%x", err);
        node_ok = false;
    }
    ei_buf = (float *)heap_caps_malloc(EI_W * EI_H * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!ei_buf) {
        ESP_LOGE(TAG, "brak PSRAM na bufor wejsciowy");
        node_ok = false;
    }
#if USE_LUT
    ESP_LOGI(TAG, "camera ready: %dx%d -> LUT %dx%d -> model %dx%d (%u LUT, %u B we flash)",
             CAM_WIDTH, CAM_HEIGHT, LUT_OUT, LUT_OUT, EI_W, EI_H, (unsigned)LUT_COUNT,
             (unsigned)(LUT_COUNT * 2 * LUT_OUT * LUT_OUT * sizeof(uint16_t)));
#else
    ESP_LOGI(TAG, "camera ready: %dx%d -> model %dx%d (bez LUT)", CAM_WIDTH, CAM_HEIGHT, EI_W, EI_H);
#endif
#ifdef EI_CLASSIFIER_TFLITE_LARGEST_ARENA_SIZE
    ESP_LOGI(TAG, "arena modelu: %d B", (int)EI_CLASSIFIER_TFLITE_LARGEST_ARENA_SIZE);
#endif

#ifdef EI_PERSISTENT_INTERPRETER
    // Arena przed WiFi: tylko wtedy jest szansa na 185 kB ciaglego RAM wewnetrznego.
    // arena_prealloc() sam zostawia INTERNAL_RESERVE dla WiFi albo bierze PSRAM.
    arena_prealloc();
#endif

    // WiFi + serwer HTTP (potrzebuja pamieci wewnetrznej).
    wifi_preview_start(EI_W, EI_H);   // IP pojawi sie w logu

    // gniazdo UDP dopiero po starcie WiFi (stos lwIP musi byc juz zainicjalizowany);
    // zanim plytka dostanie IP, pakiety sa po prostu liczone jako dropped
    // CAM_ID z tablicy BOARDS[] (nieznana plytka -> 255, PC odrozni ja od cam0..cam5)
    if (udp_sender_init(UDP_TARGET_IP, UDP_TARGET_PORT, s_board->cam_id) != ESP_OK) {
        ESP_LOGE(TAG, "udp_sender_init nie powiodl sie");
    }
    // OTA na serwerze podgladu (port 80, jak w firmware podgladu -> wgraj_ota.py bez zmian).
    // Gdyby serwer podgladu nie wystartowal, osobny maly serwer tylko z OTA.
    {
        ota_http_cfg_t ota = {};
        ota.token      = OTA_TOKEN;
        ota.board_name = s_board->name;
        ota.on_begin   = ota_on_begin;
        ota.on_fail    = ota_on_fail;
        httpd_handle_t srv = wifi_preview_server();
        if (srv) ota_http_register(srv, &ota);
        else     ota_http_start(80, &ota);
    }

    ESP_LOGI(TAG, "RAM wewn. po starcie WiFi: wolne %u B, najmniej od startu %u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));

    if (!node_ok) {
        // bez potwierdzenia: swiezo wgrana wersja po OTA_CONFIRM_S wroci do poprzedniej
        ESP_LOGE(TAG, "kamera/pamiec nie dziala - bez inferencji, dziala tylko podglad strony i OTA");
        return;
    }
    if (xTaskCreatePinnedToCore(inference_task, "inference", 16384, nullptr, 5, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "nie udalo sie utworzyc zadania inferencji");
    }
}