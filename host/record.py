#!/usr/bin/env python3
"""16 kanal ham ses kaydi (veri seti toplamak / sonradan analiz icin).

    python3 host/record.py ucus1.npz --seconds 30 [--wav]

.npz icerigi: x (N,16) float32 [-1,1), fs. live.py --file ile oynatilabilir.
--wav verilirse ayrica 16 kanalli 16 bit WAV yazar (Audacity ile acilir).
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from drone4x4.protocol import SerialSource             # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--wav", action="store_true")
    args = ap.parse_args()

    src = SerialSource(args.port)
    print(f"Kayit: {src.info}, {args.seconds:.0f} s ...")
    chunks, n, t0 = [], 0, time.time()
    need = int(args.seconds * src.fs)
    while n < need:
        x = src.read()
        if x is None:
            time.sleep(0.01)
            continue
        chunks.append(x)
        n += len(x)
    x = np.concatenate(chunks)[:need]
    st = src.stats
    src.close()
    np.savez_compressed(args.out, x=x, fs=src.fs)
    print(f"{args.out}: {x.shape[0]} kare ({time.time() - t0:.1f} s), kayip paket={st['lost']}, resync={st['resyncs']}")
    if args.wav:
        from scipy.io import wavfile
        g = 0.9 / max(1e-9, np.abs(x).max())
        path = os.path.splitext(args.out)[0] + ".wav"
        wavfile.write(path, src.fs, (x * g * 32767).astype(np.int16))
        print(f"{path}: 16 kanal WAV (kazanc x{g:.0f})")


if __name__ == "__main__":
    main()
