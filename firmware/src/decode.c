#include "decode.h"
#include <string.h>

// lut_lo[b]: b'nin 0..3. bitlerini 4 ayri bayt seridine dagitir; lut_hi: 4..7. bitler.
// Boylece 8 hattin bitleri tek kaydirma+OR ile paralel toplanir.
static uint32_t lut_lo[256], lut_hi[256];
static int lut_ready;

static void lut_init(void)
{
    for (int b = 0; b < 256; b++) {
        uint32_t lo = 0, hi = 0;
        for (int i = 0; i < 4; i++) {
            lo |= (uint32_t)((b >> i) & 1) << (8 * i);
            hi |= (uint32_t)((b >> (i + 4)) & 1) << (8 * i);
        }
        lut_lo[b] = lo;
        lut_hi[b] = hi;
    }
    lut_ready = 1;
}

void d4_decoder_init(d4_decoder_t *d, int ws_bit, int shift)
{
    if (!lut_ready) lut_init();
    memset(d, 0, sizeof(*d));
    d->ws_bit = (uint8_t)ws_bit;
    d->shift = (uint8_t)(shift < 0 ? 0 : shift > 8 ? 8 : shift);
    d->prev_ws = 0;
}

static inline int16_t sat16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static void decode_frame(const uint16_t *f, int16_t *out, int shift)
{
    for (int h = 0; h < 2; h++) {
        const uint16_t *p = f + h * 32 + 1;   // MSB, WS kenarindan 1 BCLK sonra
        uint32_t lo[3], hi[3];
        for (int part = 0; part < 3; part++) {
            uint32_t l = 0, u = 0;
            for (int j = 0; j < 8; j++) {
                unsigned b = p[part * 8 + j] & 0xFF;
                l = (l << 1) | lut_lo[b];
                u = (u << 1) | lut_hi[b];
            }
            lo[part] = l;
            hi[part] = u;
        }
        for (int i = 0; i < 8; i++) {
            const uint32_t *src = (i < 4) ? lo : hi;
            int sh = 8 * (i & 3);
            uint32_t v = (((src[0] >> sh) & 0xFF) << 16) |
                         (((src[1] >> sh) & 0xFF) << 8) |
                         ((src[2] >> sh) & 0xFF);
            int32_t s = (int32_t)(v << 8) >> 8;          // 24 bit isaret genisletme
            out[2 * i + h] = sat16(s >> (8 - shift));
        }
    }
}

size_t d4_decode(d4_decoder_t *d, const uint16_t *w, size_t n,
                 int16_t *out, size_t max_frames)
{
    size_t i = 0, nf = 0;
    const int wb = d->ws_bit;

    for (;;) {
        if (!d->synced) {
            // WS 1->0 gecisini ara: bu kelime karenin 0. ofsetidir.
            while (i < n) {
                uint8_t ws = (w[i] >> wb) & 1;
                if (d->prev_ws == 1 && ws == 0) {
                    d->synced = 1;
                    d->carry_n = 0;
                    break;
                }
                d->prev_ws = ws;
                i++;
            }
            if (!d->synced) return nf;
        }

        const uint16_t *f;
        if (d->carry_n == 0 && n - i >= D4_FRAME_WORDS) {
            f = &w[i];
            i += D4_FRAME_WORDS;
        } else {
            size_t take = D4_FRAME_WORDS - d->carry_n;
            if (take > n - i) take = n - i;
            memcpy(&d->carry[d->carry_n], &w[i], take * sizeof(uint16_t));
            d->carry_n += (uint32_t)take;
            i += take;
            if (d->carry_n < D4_FRAME_WORDS) return nf;
            f = d->carry;
            d->carry_n = 0;
        }

        // Hizalama dogrulamasi: WS ilk yarida 0, ikinci yarida 1 olmali.
        if (((f[0] >> wb) & 1) != 0 || ((f[31] >> wb) & 1) != 0 ||
            ((f[32] >> wb) & 1) != 1 || ((f[63] >> wb) & 1) != 1) {
            d->resyncs++;
            d->synced = 0;
            d->prev_ws = (f[63] >> wb) & 1;
            continue;
        }
        d->prev_ws = 1;

        if (nf < max_frames) {
            decode_frame(f, out + nf * D4_NCH, d->shift);
            nf++;
            d->frames++;
        }
    }
}
