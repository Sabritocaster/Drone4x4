// Drone4x4 - paralel yakalanmis I2S bit akisini 16 kanal PCM'e cevirir.
// Donanimdan bagimsizdir (ESP-IDF basligi icermez); PC'de de derlenip test edilir
// (bkz. firmware/test_host).
//
// Giris: her BCLK yukselen kenarinda alinmis 16 bitlik kelimeler.
//   bit 0..7  : SD0..SD7 (her hat 2 mikrofon tasir: WS=0 -> sol, WS=1 -> sag)
//   bit ws_bit: WS (frame hizalamasi icin birlikte orneklenir)
// Bir ses karesi = 64 kelime. WS'in 1->0 dustugu ilk kelime ofset 0'dir;
// I2S geregi MSB bir BCLK gecikmelidir: sol veri ofset 1..24, sag veri 33..56.
//
// Cikis: kare basina 16 adet int16. Kanal = 2*hat + (0: sol/LR=GND, 1: sag/LR=3V3).
#pragma once
#include <stddef.h>
#include <stdint.h>

#define D4_NCH 16
#define D4_FRAME_WORDS 64

typedef struct {
    uint8_t ws_bit;    // WS'in kelime icindeki bit numarasi (normalde 8)
    uint8_t shift;     // 24 bit -> 16 bit: out = sat16(x24 >> (8 - shift)), 0..8
    uint8_t synced;
    uint8_t prev_ws;
    uint32_t resyncs;  // hizalama kaybi sayaci (0 kalmali)
    uint32_t frames;   // cozulmus toplam kare
    uint16_t carry[D4_FRAME_WORDS];
    uint32_t carry_n;
} d4_decoder_t;

void d4_decoder_init(d4_decoder_t *d, int ws_bit, int shift);

// n kelime besler; cozulmus kareleri out'a yazar (max_frames * 16 int16 kapasite).
// Yazilan kare sayisini dondurur. Kare sinirina denk gelmeyen kelimeler icerde tutulur.
size_t d4_decode(d4_decoder_t *d, const uint16_t *w, size_t n,
                 int16_t *out, size_t max_frames);
