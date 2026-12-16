// decode.c icin PC test kosumu: stdin'den 16 bit kelimeleri okur, degisken boyutlu
// parcalar halinde cozucuye verir, cozulmus int16 kareleri stdout'a yazar.
// Kullanim: harness <shift> <chunk_words>
#include <stdio.h>
#include <stdlib.h>
#include "../src/decode.h"

int main(int argc, char **argv)
{
    int shift = argc > 1 ? atoi(argv[1]) : 0;
    int chunk = argc > 2 ? atoi(argv[2]) : 1920;
    d4_decoder_t d;
    d4_decoder_init(&d, 8, shift);
    uint16_t *w = malloc(sizeof(uint16_t) * (size_t)chunk);
    int16_t *out = malloc(sizeof(int16_t) * D4_NCH * (size_t)(chunk / 64 + 2));
    size_t n;
    while ((n = fread(w, 2, (size_t)chunk, stdin)) > 0) {
        size_t nf = d4_decode(&d, w, n, out, (size_t)(chunk / 64 + 2));
        fwrite(out, 2, nf * D4_NCH, stdout);
    }
    fprintf(stderr, "frames=%u resyncs=%u\n", (unsigned)d.frames, (unsigned)d.resyncs);
    return 0;
}
