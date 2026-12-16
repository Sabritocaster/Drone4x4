#!/usr/bin/env python3
"""Drone4x4 canli yon bulma ekrani.

    python3 host/live.py --sim              # donanimsiz deneme (sanal drone)
    python3 host/live.py                    # ESP32-S3 USB portunu kendisi bulur
    python3 host/live.py --port /dev/cu.usbmodem101 --mount front
    python3 host/live.py --file kayit.npz   # record.py ile alinmis kaydi oynat
    python3 host/live.py --sim --headless   # sadece metin ciktisi

Sol: gokyuzu haritasi (u,v yon kosinusleri; merkez = kartin tam karsisi).
Sag ust: en guclu yone hizalanmis sinyalin spektrumu ve bulunan harmonikler.
Sag alt: kanal seviyeleri (olu/kopuk mikrofonu hemen gosterir).
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from drone4x4.dsp import Analyzer                      # noqa: E402
from drone4x4.geometry import ArrayGeometry            # noqa: E402


def open_source(args, geom):
    if args.sim:
        from drone4x4.sim import SimSource
        return SimSource(geom, snr_db=args.sim_snr)
    if args.file:
        from drone4x4.protocol import FileSource
        return FileSource(args.file)
    from drone4x4.protocol import SerialSource
    return SerialSource(args.port)


class Engine:
    """Kaynaktan ornek toplar, her adimda son 'win' saniyeyi analiz eder."""

    def __init__(self, src, geom, args):
        self.src = src
        self.fs = src.fs
        self.an = Analyzer(geom, fs=self.fs, mount=args.mount, fmin=args.fmin, fmax=args.fmax)
        self.nwin = int(args.win * self.fs)
        self.buf = np.zeros((0, geom.n), np.float32)
        self.result = None

    def step(self):
        x = self.src.read()
        if x is None:
            return False
        self.buf = np.concatenate([self.buf, x])[-self.nwin:]
        if len(self.buf) < self.nwin:
            return False
        self.result = self.an.process(self.buf)
        return True


def line(r, src):
    state = "DRONE" if r["active"] else ("aday " if r["detected"] else "  -  ")
    extra = ""
    st = getattr(src, "stats", None)
    if st:
        extra = f" | kayip={st['lost']} resync={st['resyncs']} drop={st['drops']}"
    return (f"{state} az={r['az']:6.1f} el={r['el']:5.1f} | uyum={r['coherence']:.2f} "
            f"skor={r['score']:4.1f} dB f0={r['f0']:.0f} Hz{extra}")


def run_headless(eng, src, seconds):
    t0 = time.time()
    while seconds is None or time.time() - t0 < seconds:
        try:
            if eng.step():
                print(line(eng.result, src), flush=True)
            else:
                time.sleep(0.01)
        except EOFError:
            break


def run_gui(eng, src, geom, args):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    an = eng.an
    fig = plt.figure(figsize=(13, 7))
    fig.canvas.manager.set_window_title("Drone4x4")
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1], height_ratios=[1.4, 1])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_spec = fig.add_subplot(gs[0, 1])
    ax_rms = fig.add_subplot(gs[1, 1])

    im = ax_map.imshow(np.zeros(an.bf.mask.shape), extent=(-1, 1, -1, 1), origin="lower",
                       cmap="magma", vmin=0, vmax=0.6, interpolation="bilinear")
    th = np.linspace(0, 2 * np.pi, 200)
    for el in (0, 30, 60):
        r = np.cos(np.radians(el))
        ax_map.plot(r * np.cos(th), r * np.sin(th), color="w", lw=0.5, alpha=0.5)
        ax_map.text(0, r, f"{el}\N{DEGREE SIGN}", color="w", fontsize=8, ha="center", va="bottom")
    peak, = ax_map.plot([], [], "o", mfc="none", mec="cyan", ms=16, mew=2)
    trail, = ax_map.plot([], [], "-", color="cyan", lw=1, alpha=0.7)
    truth, = ax_map.plot([], [], "x", color="lime", ms=10, mew=2)
    ax_map.set_xlabel("u  (kartin +x yonu)")
    ax_map.set_ylabel("v  (kartin +y yonu)")
    ax_map.set_aspect("equal")
    title = ax_map.set_title("")
    fig.colorbar(im, ax=ax_map, fraction=0.04, label="uyum (0..1)")

    f = an.bf.freqs
    fsel = f <= args.fmax * 1.1
    sp, = ax_spec.plot(f[fsel], np.zeros(fsel.sum()), lw=0.8)
    harm = ax_spec.vlines([], -200, 50, color="r", lw=0.6, alpha=0.6)
    ax_spec.set_xlim(0, args.fmax * 1.1)
    ax_spec.set_ylim(-130, -40)
    ax_spec.set_xlabel("Hz")
    ax_spec.set_ylabel("dBFS")
    ax_spec.set_title("hedef yonundeki spektrum")
    ax_spec.grid(alpha=0.3)

    bars = ax_rms.bar(range(geom.n), np.zeros(geom.n))
    ax_rms.set_xticks(range(geom.n))
    ax_rms.set_xticklabels(geom.mic_names, rotation=90, fontsize=7)
    ax_rms.set_ylim(-110, 0)
    ax_rms.set_ylabel("RMS dBFS")
    ax_rms.set_title("kanal seviyeleri")
    hist = []

    def update(_):
        try:
            fresh = False
            while eng.step():
                fresh = True
        except EOFError:
            return
        if not fresh or eng.result is None:
            return
        r = eng.result
        im.set_data(r["map"])
        im.set_clim(0, max(0.3, float(np.nanmax(r["map"]))))
        peak.set_data([r["u"]], [r["v"]])
        peak.set_markeredgecolor("cyan" if r["active"] else "gray")
        if r["active"] and r["track"]:
            hist.append(r["track"])
        del hist[:-40]
        trail.set_data([h[0] for h in hist], [h[1] for h in hist])
        if hasattr(src, "truth"):
            truth.set_data(*[[c] for c in src.truth(src.sent / src.fs)])
        title.set_text(line(r, src))
        title.set_color("crimson" if r["active"] else "black")
        db = 10 * np.log10(r["spec"][fsel] * (2.0 / an.bf.win.sum()) ** 2 + 1e-20)   # sinus tepe genligi dBFS
        sp.set_ydata(db)
        ax_spec.set_ylim(np.median(db) - 15, db.max() + 10)
        if r["f0"] > 0:
            hs = np.arange(1, int(args.fmax / r["f0"]) + 1) * r["f0"]
            harm.set_segments([[(h, -200), (h, 50)] for h in hs] if r["detected"] else [])
        for b, v in zip(bars, 20 * np.log10(r["rms"] + 1e-9)):
            b.set_height(v + 110)
            b.set_y(-110)
            b.set_color("tab:red" if v < -100 else "tab:blue")

    anim = FuncAnimation(fig, update, interval=60, cache_frame_data=False)   # noqa: F841
    fig.tight_layout()
    if args.snapshot:
        t0 = time.time()
        while time.time() - t0 < 4.0:
            update(None)
            time.sleep(0.05)
        fig.savefig(args.snapshot, dpi=110)
        return
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="seri port (bos: otomatik bul)")
    ap.add_argument("--sim", action="store_true", help="donanim yerine sanal drone")
    ap.add_argument("--sim-snr", type=float, default=-3.0, help="benzetimde mikrofon basina SNR (dB)")
    ap.add_argument("--file", help="record.py ile alinmis .npz kaydi")
    ap.add_argument("--mount", choices=["up", "front"], default="up",
                    help="up: kart yatik, gokyuzune bakiyor; front: kart dik")
    ap.add_argument("--win", type=float, default=0.5, help="analiz penceresi (s)")
    ap.add_argument("--fmin", type=float, default=800.0)
    ap.add_argument("--fmax", type=float, default=4000.0)
    ap.add_argument("--geometry", help="array_geometry.json yolu (prototip icin farkli olabilir)")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--seconds", type=float, help="headless modda calisma suresi")
    ap.add_argument("--snapshot", help="arayuzu birkac saniye calistirip PNG kaydet ve cik")
    args = ap.parse_args()

    geom = ArrayGeometry(args.geometry)
    src = open_source(args, geom)
    print(f"Kaynak: {src.info} | dizi: {geom.name} | montaj: {args.mount}")
    eng = Engine(src, geom, args)
    try:
        if args.headless:
            run_headless(eng, src, args.seconds)
        else:
            if args.snapshot:
                import matplotlib
                matplotlib.use("Agg")
            run_gui(eng, src, geom, args)
    except KeyboardInterrupt:
        pass
    finally:
        src.close()


if __name__ == "__main__":
    main()
