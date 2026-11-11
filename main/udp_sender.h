#pragma once
/*
 * udp_sender - wysylanie wynikow detekcji FOMO po UDP do komputera.
 *
 * Modul NIE zalezy od Edge Impulse SDK (tak jak wifi_preview) -
 * konwersja ei_impulse_result_t -> udp_det_t odbywa sie w main.cpp.
 *
 * Format pakietu (little-endian, bez paddingu), wersja 1:
 *
 *   NAGLOWEK (26 B)
 *     char[4]  magic        "FOMO"
 *     uint8    version      1
 *     uint8    cam_id       numer kamery/wezla (0..255)
 *     uint8    num_det      liczba detekcji w pakiecie
 *     uint8    flags        zarezerwowane (0)
 *     uint32   seq          numer kolejny pakietu (rosnie co klatke)
 *     uint64   t_capture_us esp_timer_get_time() w chwili pobrania klatki
 *     uint16   infer_ms     czas DSP + inferencji [ms]
 *     uint16   img_w        szerokosc wejscia modelu (np. 96)
 *     uint16   img_h        wysokosc wejscia modelu (np. 96)
 *
 *   DETEKCJA (14 B) x num_det
 *     uint8    class_id     indeks w ei_classifier_inferencing_categories[]
 *     uint8    reserved
 *     uint16   x, y, w, h   bounding box w pikselach wejscia modelu
 *     float32  conf         pewnosc 0..1
 *
 * Pakiet jest wysylany dla KAZDEJ klatki, takze bez detekcji (num_det = 0) -
 * dziala wtedy jako heartbeat, a PC widzi FPS i zgubione pakiety (luki w seq).
 */

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UDP_PROTO_VERSION   1
#define UDP_MAX_DETS        32      /* 26 + 32*14 = 474 B, daleko ponizej MTU */

typedef struct {
    uint8_t  class_id;
    uint16_t x, y, w, h;    /* lewy gorny rog + rozmiar, piksele wejscia modelu */
    float    conf;          /* 0..1 */
} udp_det_t;

/*
 * Tworzy gniazdo UDP. Mozna wolac przed polaczeniem z Wi-Fi - do czasu
 * uzyskania IP sendto() bedzie zwracac blad, a pakiety beda liczone jako dropped.
 * dest_ip: IP komputera, np. "192.168.1.100" (albo "255.255.255.255" = broadcast).
 */
esp_err_t udp_sender_init(const char *dest_ip, uint16_t dest_port, uint8_t cam_id);

/* Wysyla jeden pakiet z wynikami klatki. Nie blokuje (MSG_DONTWAIT). */
esp_err_t udp_sender_send(const udp_det_t *dets, uint8_t num_det,
                          int64_t t_capture_us, uint16_t infer_ms,
                          uint16_t img_w, uint16_t img_h);

void udp_sender_get_stats(uint32_t *sent, uint32_t *dropped);

#ifdef __cplusplus
}
#endif
