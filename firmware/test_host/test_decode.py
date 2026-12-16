#!/usr/bin/env python3
"""firmware/src/decode.c dogrulamasi (PC'de calisir, donanim gerekmez).

16 kanal rastgele 24 bit ornek uretir, bunlari mikrofonlarin I2S hatlarinda
gorulecegi bicimde (8 SD hatti + WS, MSB 1 BCLK gecikmeli, bos bitlerde rastgele
gurultu) kelime akisina cevirir, C cozucuyu calistirir ve sonucu karsilastirir.

Calistir:  python3 firmware/test_host/test_decode.py
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def make_words(x24, rng, lead=37):
    """x24: (nframes, 16) int32 [-2^23, 2^23). Donus: uint16 kelime akisi."""
    nf = x24.shape[0]
    words = np.zeros((nf, 64), dtype=np.uint16)
    # bos bit konumlari (ofset 0, 25..31, 32, 57..63): hat yuzer -> rastgele
    words[:, :] = rng.integers(0, 256, size=(nf, 64), dtype=np.uint16)
    for half in range(2):
        for line in range(8):
            v = x24[:, 2 * line + half].astype(np.int64) & 0xFFFFFF
            for b in range(24):
                bit = ((v >> (23 - b)) & 1).astype(np.uint16)
                col = half * 32 + 1 + b
                words[:, col] = (words[:, col] & ~np.uint16(1 << line)) | (bit << line)
    words[:, 32:] |= 1 << 8           # WS = 1: sag kanal yarisi
    stream = words.reshape(-1)
    # akis kare ortasindan baslasin: cozucu WS kenarini kendisi bulmali
    head = rng.integers(0, 256, size=lead, dtype=np.uint16) | np.uint16(1 << 8)
    return np.concatenate([head, stream])


def main():
    exe = os.path.join(tempfile.mkdtemp(), "harness")
    subprocess.check_call(["cc", "-O2", "-Wall", "-Wextra", "-o", exe,
                           os.path.join(HERE, "harness.c"),
                           os.path.join(HERE, "..", "src", "decode.c")])
    rng = np.random.default_rng(1)
    ok = True
    for shift, chunk, lead in [(0, 1920, 37), (2, 1920, 0), (8, 777, 5), (2, 64, 63), (0, 1, 11)]:
        nf = 500
        x = rng.integers(-2**23, 2**23, size=(nf, 16), dtype=np.int64)
        x[::7] //= 4096                      # kucuk genlikli kareler de olsun
        x[3] = -2**23
        x[4] = 2**23 - 1
        words = make_words(x, rng, lead)
        r = subprocess.run([exe, str(shift), str(chunk)], input=words.astype("<u2").tobytes(),
                           capture_output=True, check=True)
        got = np.frombuffer(r.stdout, dtype="<i2").reshape(-1, 16)
        want = np.clip(x >> (8 - shift), -32768, 32767)
        # lead > 0 ise ilk kare de yakalanir (bastaki WS=1 dolgusu sayesinde);
        # lead == 0 ise ilk WS dususu gorulmedigi icin ilk kare atlanir.
        skip = 0 if lead > 0 else 1
        want = want[skip:]
        good = got.shape == want.shape and np.array_equal(got, want)
        ok &= good
        print(f"shift={shift} chunk={chunk:5d} lead={lead:2d}: {got.shape[0]} kare "
              f"{'OK' if good else 'HATA'} | {r.stderr.decode().strip()}")

    # Hizalama kaybi: akisin ortasindan 5 kelime sil -> cozucu yeniden kilitlenmeli
    x = rng.integers(-2**20, 2**20, size=(400, 16), dtype=np.int64)
    words = make_words(x, rng, 9)
    cut = 9 + 64 * 200 + 20
    broken = np.concatenate([words[:cut], words[cut + 5:]])
    r = subprocess.run([exe, "0", "1920"], input=broken.astype("<u2").tobytes(),
                       capture_output=True, check=True)
    got = np.frombuffer(r.stdout, dtype="<i2").reshape(-1, 16)
    want = np.clip(x >> 8, -32768, 32767)
    tail_ok = np.array_equal(got[-150:], want[-150:]) and np.array_equal(got[:200], want[:200])
    lost = 400 - got.shape[0]
    print(f"hizalama kaybi testi: {lost} kare kayip, bas/son eslesme {'OK' if tail_ok else 'HATA'} "
          f"| {r.stderr.decode().strip()}")
    ok &= tail_ok and 1 <= lost <= 3

    print("SONUC:", "GECTI" if ok else "KALDI")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
