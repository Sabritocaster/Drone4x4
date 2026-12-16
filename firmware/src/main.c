// Drone4x4 - 16 kanal mikrofon dizisi -> USB akisi (ESP32-S3)
//
// ESP32 sadece veri toplar; yon bulma hesabi bilgisayarda (host/) yapilir.
// Veri kartin native "USB" portundan (USB-Serial-JTAG, CDC) ikili paketlerle akar:
//
//   PCM paketi (little-endian), her 10 ms'de bir:
//     char  magic[4] = "D4PK"
//     u32   seq          paket sayaci
//     u32   fs           ornekleme hizi (Hz)
//     u16   nframes      paketteki kare sayisi
//     u8    nch          kanal sayisi (16)
//     u8    shift        uygulanan kazanc (2^shift)
//     u16   resyncs      WS hizalama kaybi sayaci (0 kalmali)
//     u16   drops        dusen tampon/paket sayaci (0 kalmali)
//     i16   pcm[nframes * nch]   kanal-aralikli
//
//   Ham paket ('R' komutuna cevap, hata ayiklama icin):
//     char magic[4] = "D4RW"; u32 seq; u32 fs; u16 nwords; u8 ws_bit; u8 0; u32 0;
//     u16 words[nwords]   (bit0..7 = SD0..7, bit8 = WS; her BCLK'de bir kelime)
//
// Komutlar (bilgisayardan tek bayt): 'R' ham tampon iste, '0'..'8' kazanc (shift) ayarla.

#include <stdio.h>
#include <string.h>
#include "capture.h"
#include "config.h"
#include "decode.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "drone4x4";

typedef struct __attribute__((packed)) {
    char magic[4];
    uint32_t seq;
    uint32_t fs;
    uint16_t n;        // nframes (PCM) veya nwords (ham)
    uint8_t nch;       // PCM: kanal sayisi; ham: ws_bit
    uint8_t shift;
    uint16_t resyncs;
    uint16_t drops;
} pkt_hdr_t;

_Static_assert(sizeof(pkt_hdr_t) == 20, "paket basligi 20 bayt olmali");

#define PCM_BYTES (D4_PKT_FRAMES * D4_NCH * 2)
#define PKT_BYTES (sizeof(pkt_hdr_t) + (PCM_BYTES > D4_DMA_BYTES ? PCM_BYTES : D4_DMA_BYTES))
#define POOL_N 8

static QueueHandle_t q_free, q_tx;
static d4_decoder_t dec;
static volatile uint8_t req_raw;
static volatile uint8_t req_shift = D4_DEFAULT_SHIFT;
static volatile uint32_t tx_drops, pool_drops;

static int16_t scratch[(D4_DMA_FRAMES + 1) * D4_NCH];
static int32_t peak[D4_NCH];

static void capture_task(void *arg)
{
    uint8_t *pkt = NULL;
    uint32_t seq = 0, fill = 0;
    int64_t last_data_us = esp_timer_get_time();
    xQueueReceive(q_free, &pkt, portMAX_DELAY);

    ESP_ERROR_CHECK(d4_capture_start(xTaskGetCurrentTaskHandle()));

    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));

        size_t nwords;
        const uint16_t *w;
        while ((w = d4_capture_peek(&nwords)) != NULL) {
            last_data_us = esp_timer_get_time();

            if (req_raw) {
                uint8_t *rp;
                if (xQueueReceive(q_free, &rp, 0) == pdTRUE) {
                    pkt_hdr_t h = { .magic = { 'D', '4', 'R', 'W' }, .seq = seq++, .fs = D4_FS_HZ,
                                    .n = (uint16_t)nwords, .nch = dec.ws_bit };
                    memcpy(rp, &h, sizeof(h));
                    memcpy(rp + sizeof(h), w, nwords * 2);
                    xQueueSend(q_tx, &rp, 0);
                    req_raw = 0;
                }
            }
            if (dec.shift != req_shift) dec.shift = req_shift;

            size_t nf = d4_decode(&dec, w, nwords, scratch, D4_DMA_FRAMES + 1);
            d4_capture_release();

            for (size_t i = 0; i < nf * D4_NCH; i++) {
                int32_t a = scratch[i] < 0 ? -scratch[i] : scratch[i];
                if (a > peak[i % D4_NCH]) peak[i % D4_NCH] = a;
            }

            size_t done = 0;
            while (done < nf) {
                size_t take = D4_PKT_FRAMES - fill;
                if (take > nf - done) take = nf - done;
                memcpy(pkt + sizeof(pkt_hdr_t) + fill * D4_NCH * 2,
                       &scratch[done * D4_NCH], take * D4_NCH * 2);
                fill += (uint32_t)take;
                done += take;
                if (fill == D4_PKT_FRAMES) {
                    uint32_t drops = d4_capture_overruns() + tx_drops + pool_drops;
                    pkt_hdr_t h = { .magic = { 'D', '4', 'P', 'K' }, .seq = seq++, .fs = D4_FS_HZ,
                                    .n = D4_PKT_FRAMES, .nch = D4_NCH, .shift = dec.shift,
                                    .resyncs = (uint16_t)(dec.resyncs > 0xFFFF ? 0xFFFF : dec.resyncs),
                                    .drops = (uint16_t)(drops > 0xFFFF ? 0xFFFF : drops) };
                    memcpy(pkt, &h, sizeof(h));
                    uint8_t *next;
                    if (xQueueReceive(q_free, &next, 0) == pdTRUE) {
                        xQueueSend(q_tx, &pkt, 0);
                        pkt = next;
                    } else {
                        pool_drops++;      // gonderici yetisemiyor: bu paketi at
                    }
                    fill = 0;
                }
            }
        }

        // 500 ms veri yoksa: yakalamayi durtukle ve durumu raporla.
        if (esp_timer_get_time() - last_data_us > 500000) {
            ESP_LOGE(TAG, "LCD_CAM'den veri gelmiyor - yeniden baslatiliyor");
            d4_capture_dump_regs();
            d4_capture_kick();
            last_data_us = esp_timer_get_time();
        }
    }
}

static void tx_task(void *arg)
{
    for (;;) {
        uint8_t cmd;
        while (usb_serial_jtag_read_bytes(&cmd, 1, 0) == 1) {
            if (cmd == 'R') req_raw = 1;
            else if (cmd >= '0' && cmd <= '8') req_shift = cmd - '0';
        }

        uint8_t *pkt;
        if (xQueueReceive(q_tx, &pkt, pdMS_TO_TICKS(20)) != pdTRUE) continue;
        const pkt_hdr_t *h = (const pkt_hdr_t *)pkt;
        size_t len = sizeof(pkt_hdr_t) + (h->magic[2] == 'R' ? h->n * 2u : (size_t)h->n * h->nch * 2u);

        if (usb_serial_jtag_is_connected()) {
            size_t off = 0;
            while (off < len) {
                size_t chunk = len - off > 2048 ? 2048 : len - off;
                int wr = usb_serial_jtag_write_bytes(pkt + off, chunk, pdMS_TO_TICKS(50));
                if (wr <= 0) {             // bilgisayar okumuyor: paketin kalanini birak
                    tx_drops++;
                    break;
                }
                off += (size_t)wr;
            }
        }
        xQueueSend(q_free, &pkt, 0);
    }
}

static void stats_task(void *arg)
{
    uint32_t last_frames = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        uint32_t f = dec.frames;
        ESP_LOGI(TAG, "%u kare/s | resync=%u overrun=%u pool_drop=%u tx_drop=%u | usb=%d shift=%u",
                 (unsigned)((f - last_frames) / 2), (unsigned)dec.resyncs,
                 (unsigned)d4_capture_overruns(), (unsigned)pool_drops, (unsigned)tx_drops,
                 (int)usb_serial_jtag_is_connected(), (unsigned)dec.shift);
        last_frames = f;
        char line[160];
        int n = 0;
        for (int c = 0; c < D4_NCH; c++) {
            n += snprintf(line + n, sizeof(line) - (size_t)n, "%d ", (int)peak[c]);
            peak[c] = 0;
        }
        // Her kanalin 2 sn'lik tepe degeri: 0 ise o mikrofon/hat calismiyor demektir.
        ESP_LOGI(TAG, "tepe: %s", line);
    }
}

void app_main(void)
{
    usb_serial_jtag_driver_config_t ucfg = { .tx_buffer_size = 16384, .rx_buffer_size = 256 };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&ucfg));

    d4_decoder_init(&dec, 8, D4_DEFAULT_SHIFT);

    q_free = xQueueCreate(POOL_N, sizeof(uint8_t *));
    q_tx = xQueueCreate(POOL_N, sizeof(uint8_t *));
    for (int i = 0; i < POOL_N; i++) {
        uint8_t *p = malloc(PKT_BYTES);
        assert(p);
        xQueueSend(q_free, &p, 0);
    }

    xTaskCreatePinnedToCore(tx_task, "tx", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(capture_task, "capture", 4096, NULL, 20, NULL, 1);
    xTaskCreatePinnedToCore(stats_task, "stats", 4096, NULL, 2, NULL, 0);
    ESP_LOGI(TAG, "Drone4x4 hazir: %d kanal, %d Hz", D4_NCH, D4_FS_HZ);
}
