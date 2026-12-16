#!/usr/bin/env python3
"""Drone4x4 ilk calistirma / ariza tespit araci.

Karti (veya breadboard prototipini) ilk kez calistirdiginizda bunu kosun:

    python3 host/check_stream.py [--port ...] [--seconds 5]

Kontrol ettikleri:
  1. Paket akisi: hiz (kare/s), kayip paket, WS hizalama kaybi (resync), dusen tampon
  2. Her kanal: seviye (dBFS), DC, kirpilma -> olu / kopuk / takili mikrofonu bulur
  3. Ham bit akisi ('R' komutu): WS periyodu 64 BCLK mi, sol/sag yarida hangi SD
     hatlari veri tasiyor, veri bitleri I2S hizasinda mi (MSB 1 BCLK gecikmeli)
  4. Alkis testi (--clap): ani bir seste kanallar arasi gecikmelerin geometriyle
     tutarli oldugunu gosterir (yanlis kablolanmis kanali ortaya cikarir)
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from drone4x4.geometry import ArrayGeometry            # noqa: E402
from drone4x4.protocol import SerialSource             # noqa: E402


def analyze_raw(words, ws_bit=8):
    """Ham kelime tamponunu inceler; bulgulari metin satirlari olarak dondurur."""
    out = []
    ws = (words >> ws_bit) & 1
    edges = np.flatnonzero(np.diff(ws.astype(np.int8)) == -1) + 1        # WS 1->0: kare basi
    if len(edges) < 3:
        swapped = (words >> (ws_bit - 8)) & 1 if ws_bit >= 8 else ws
        hint = " (WS dusuk baytta gorunuyor: bayt sirasi ters)" if np.any(np.diff(swapped) != 0) else ""
        return [f"HATA: WS kenari bulunamadi{hint}. BCLK/WS uretimi veya pin eslemesi hatali."], False
    per = np.diff(edges)
    ok = bool(np.all(per == 64))
    out.append(f"WS periyodu: {np.unique(per).tolist()} BCLK (beklenen 64) -> {'OK' if ok else 'HATA'}")
    if np.any(words >> 9):
        out.append("UYARI: 9-15. bitler sifir degil (kullanilmayan girisler yuzuyor olabilir)")
    frames = np.stack([words[e:e + 64] for e in edges[:-1] if e + 64 <= len(words)])   # (K,64)
    for line_i in range(8):
        b = (frames >> line_i) & 1                                        # (K,64)
        act = b.std(axis=0) > 0                                           # bit konumu degisiyor mu
        desc = []
        for half, name in ((0, "sol"), (1, "sag")):
            seg = b[:, half * 32:(half + 1) * 32]
            vals = np.zeros(len(seg), dtype=np.int64)
            for k in range(24):
                vals = (vals << 1) | seg[:, 1 + k]
            vals = np.where(vals >= 2**23, vals - 2**24, vals)
            # isaret uzantisi: kucuk genlikli seste MSB ile sonraki bitler ayni olmali
            sign_ok = np.mean(seg[:, 1] == seg[:, 2])
            live = act[half * 32 + 1: half * 32 + 25].sum()
            if live == 0:
                desc.append(f"{name}: VERI YOK")
            else:
                desc.append(f"{name}: {live:2d}/24 bit canli, rms {vals.std():9.0f}, isaret tutarliligi {sign_ok:.2f}"
                            + ("" if sign_ok > 0.9 else "  <-- bit kaymasi olabilir"))
        out.append(f"SD{line_i}: " + " | ".join(desc))
        ok &= all("VERI YOK" not in d and "kaymasi" not in d for d in desc)
    return out, ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--clap", action="store_true", help="alkis testi: sure boyunca kartin onunde el cirpin")
    ap.add_argument("--geometry")
    args = ap.parse_args()

    geom = ArrayGeometry(args.geometry)
    src = SerialSource(args.port)
    print(f"Baglandi: {src.info}")
    t0 = time.time()
    chunks = []
    while time.time() - t0 < args.seconds:
        x = src.read()
        if x is not None:
            chunks.append(x)
        time.sleep(0.02)
    x = np.concatenate(chunks)
    st = src.stats
    rate = len(x) / args.seconds
    ok = True

    print(f"\n[1] Akis: {rate:.0f} kare/s (beklenen {src.fs}), paket={st['packets']} kayip={st['lost']} "
          f"resync={st['resyncs']} drop={st['drops']} atlanan_bayt={src.parser.skipped} kazanc=2^{st['shift']}")
    if abs(rate - src.fs) > 0.03 * src.fs or st["lost"] or st["resyncs"] > 2:
        ok = False
        print("    HATA: akis hizi/sureklilik sorunlu (USB kablosu, port veya firmware).")

    print("\n[2] Kanallar:")
    rms = 20 * np.log10(x.std(axis=0) + 1e-12)
    med = np.median(rms)
    for c in range(geom.n):
        note = ""
        if rms[c] < -110:
            note = "OLU (hep sifir): mikrofon, lehim veya SD hatti"
        elif abs(rms[c] - med) > 6:
            note = f"seviye digerlerinden {rms[c] - med:+.0f} dB farkli (port tikali / hasarli?)"
        if note:
            ok = False
        print(f"    kanal {c:2d} {geom.mic_names[c]:>3}: {rms[c]:6.1f} dBFS  DC {x[:, c].mean():+.5f}  {note}")
    if st["clipped"]:
        print(f"    UYARI: {st['clipped']} pakette kirpilma var; kazanci dusurun (porta '1' veya '0' gonderin).")

    print("\n[3] Ham bit akisi:")
    raw = src.request_raw()
    if raw is None:
        ok = False
        print("    HATA: ham tampon alinamadi.")
    else:
        lines, raw_ok = analyze_raw(raw["words"], raw["ws_bit"])
        ok &= raw_ok
        for ln in lines:
            print("    " + ln)

    if args.clap:
        print("\n[4] Alkis testi:")
        env = np.abs(x).sum(axis=1)
        i = int(np.argmax(env))
        seg = x[max(0, i - 256): i + 768]
        ref = seg[:, 0]
        max_lag = int(np.ceil(geom.aperture * 1.5 / 343.0 * src.fs)) + 1
        for c in range(geom.n):
            cc = np.correlate(seg[:, c], ref, "full")
            lag = int(np.argmax(cc)) - (len(ref) - 1)
            flag = "" if abs(lag) <= max_lag else "  <-- geometriyle bagdasmiyor"
            print(f"    kanal {c:2d} {geom.mic_names[c]:>3}: gecikme {lag:+d} ornek{flag}")
        print(f"    (kart boyunca en fazla +-{max_lag} ornek beklenir)")

    print("\nSONUC:", "HER SEY NORMAL" if ok else "SORUN VAR - yukaridaki satirlara bakin")
    src.close()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
