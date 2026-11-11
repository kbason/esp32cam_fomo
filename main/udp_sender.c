#include "udp_sender.h"

#include <string.h>
#include <errno.h>
#include "lwip/sockets.h"
#include "esp_log.h"

static const char *TAG = "udp_sender";

/* ---- format "na drucie" - musi sie zgadzac z HDR/DET w fomo_udp_receiver.py ---- */
typedef struct __attribute__((packed)) {
    char     magic[4];
    uint8_t  version;
    uint8_t  cam_id;
    uint8_t  num_det;
    uint8_t  flags;
    uint32_t seq;
    uint64_t t_capture_us;
    uint16_t infer_ms;
    uint16_t img_w;
    uint16_t img_h;
} wire_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t  class_id;
    uint8_t  reserved;
    uint16_t x, y, w, h;
    float    conf;
} wire_det_t;

_Static_assert(sizeof(wire_hdr_t) == 26, "wire_hdr_t musi miec 26 B");
_Static_assert(sizeof(wire_det_t) == 14, "wire_det_t musi miec 14 B");

#define PKT_MAX_LEN (sizeof(wire_hdr_t) + UDP_MAX_DETS * sizeof(wire_det_t))

static int                s_sock = -1;
static struct sockaddr_in s_dest;
static uint8_t            s_cam_id;
static uint32_t           s_seq;
static uint32_t           s_sent;
static uint32_t           s_dropped;

esp_err_t udp_sender_init(const char *dest_ip, uint16_t dest_port, uint8_t cam_id)
{
    if (s_sock >= 0) {
        return ESP_OK;  /* juz zainicjalizowany */
    }

    memset(&s_dest, 0, sizeof(s_dest));
    s_dest.sin_family = AF_INET;
    s_dest.sin_port   = htons(dest_port);
    if (inet_pton(AF_INET, dest_ip, &s_dest.sin_addr) != 1) {
        ESP_LOGE(TAG, "Niepoprawny adres IP: %s", dest_ip);
        return ESP_ERR_INVALID_ARG;
    }

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock < 0) {
        ESP_LOGE(TAG, "socket() nie powiodl sie, errno=%d", errno);
        return ESP_FAIL;
    }

    /* Pozwol na broadcast, gdyby dest_ip = 255.255.255.255 / x.x.x.255 */
    int bc = 1;
    setsockopt(s_sock, SOL_SOCKET, SO_BROADCAST, &bc, sizeof(bc));

    s_cam_id  = cam_id;
    s_seq     = 0;
    s_sent    = 0;
    s_dropped = 0;

    ESP_LOGI(TAG, "UDP -> %s:%u, cam_id=%u", dest_ip, dest_port, cam_id);
    return ESP_OK;
}

esp_err_t udp_sender_send(const udp_det_t *dets, uint8_t num_det,
                          int64_t t_capture_us, uint16_t infer_ms,
                          uint16_t img_w, uint16_t img_h)
{
    if (s_sock < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    if (num_det > UDP_MAX_DETS) {
        num_det = UDP_MAX_DETS;
    }

    uint8_t buf[PKT_MAX_LEN];

    wire_hdr_t hdr = {
        .magic        = {'F', 'O', 'M', 'O'},
        .version      = UDP_PROTO_VERSION,
        .cam_id       = s_cam_id,
        .num_det      = num_det,
        .flags        = 0,
        .seq          = s_seq++,   /* rosnie takze przy dropie -> PC widzi luke */
        .t_capture_us = (uint64_t)t_capture_us,
        .infer_ms     = infer_ms,
        .img_w        = img_w,
        .img_h        = img_h,
    };
    memcpy(buf, &hdr, sizeof(hdr));

    for (uint8_t i = 0; i < num_det; i++) {
        wire_det_t d = {
            .class_id = dets[i].class_id,
            .reserved = 0,
            .x        = dets[i].x,
            .y        = dets[i].y,
            .w        = dets[i].w,
            .h        = dets[i].h,
            .conf     = dets[i].conf,
        };
        memcpy(buf + sizeof(hdr) + i * sizeof(d), &d, sizeof(d));
    }

    size_t len = sizeof(hdr) + (size_t)num_det * sizeof(wire_det_t);
    int r = sendto(s_sock, buf, len, MSG_DONTWAIT,
                   (struct sockaddr *)&s_dest, sizeof(s_dest));
    if (r < 0) {
        s_dropped++;
        /* nie zasmiecaj logu: pierwszy blad i potem co 50. */
        if (s_dropped == 1 || s_dropped % 50 == 0) {
            ESP_LOGW(TAG, "sendto() errno=%d (dropped=%lu)", errno,
                     (unsigned long)s_dropped);
        }
        return ESP_FAIL;
    }

    s_sent++;
    return ESP_OK;
}

void udp_sender_get_stats(uint32_t *sent, uint32_t *dropped)
{
    if (sent)    *sent    = s_sent;
    if (dropped) *dropped = s_dropped;
}
