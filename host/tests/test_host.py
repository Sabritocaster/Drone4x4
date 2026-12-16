#!/usr/bin/env python3
"""Bilgisayar tarafi testleri (donanim gerekmez).

    python3 host/tests/test_host.py        veya        pytest host/tests
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from drone4x4.dsp import Analyzer, Beamformer, harmonic_score          # noqa: E402
from drone4x4.geometry import ArrayGeometry, azel_to_uv, triangulate, uvw_to_azel   # noqa: E402
from drone4x4.protocol import PacketParser, make_pcm_packet            # noqa: E402
from drone4x4.sim import simulate, uv_to_uvw                           # noqa: E402

GEOM = ArrayGeometry()


def ang_err(uv_a, uv_b):
    a, b = uv_to_uvw(*uv_a), uv_to_uvw(*uv_b)
    return float(np.degrees(np.arccos(np.clip(a @ b, -1, 1))))


def test_geometry():
    assert GEOM.n == 16
    xs = sorted(set(np.round(GEOM.pos[:, 0], 4)))
    assert np.allclose(xs, [-0.06, -0.02, 0.02, 0.06])
    assert len({tuple(p) for p in np.round(GEOM.pos, 4)}) == 16
    # M1 on yuzden bakista sol ust kosede olmali
    i = GEOM.mic_names.index("M1")
    assert np.allclose(GEOM.pos[i], [-0.06, 0.06, 0])


def test_azel_roundtrip():
    for mount in ("up", "front"):
        for az, el in [(30, 40), (200, 70), (-20, 10)] if mount == "up" else [(30, 40), (-50, -20)]:
            u, v = azel_to_uv(az, el, mount)
            az2, el2 = uvw_to_azel(u, v, mount)
            assert abs((az2 - az + 180) % 360 - 180) < 1e-6 and abs(el2 - el) < 1e-6


def test_doa_accuracy():
    """Farkli yonlerde, mikrofon basina -5 dB SNR ile yon hatasi kucuk olmali."""
    bf_an = Analyzer(GEOM)
    rng = np.random.default_rng(3)
    errs = []
    for uv in [(0.0, 0.0), (0.4, 0.2), (-0.5, 0.5), (0.1, -0.7), (-0.75, -0.3), (0.62, 0.62)]:
        x = simulate(GEOM, 0.6, uv, snr_db=-5, rng=rng)
        r = bf_an.process(x)
        errs.append(ang_err(uv, (r["u"], r["v"])))
        assert r["detected"], f"{uv}: drone algilanmadi (skor {r['score']:.1f}, kontrast {r['contrast']:.2f})"
    print("  yon hatalari (derece):", np.round(errs, 2))
    assert np.median(errs) < 4.0 and max(errs) < 8.0, errs


def test_low_snr():
    """Dizi kazanci: -12 dB SNR'da bile yon bulunabilmeli."""
    an = Analyzer(GEOM)
    rng = np.random.default_rng(5)
    errs = [ang_err((0.3, -0.4), (lambda r: (r["u"], r["v"]))(an.process(simulate(GEOM, 1.0, (0.3, -0.4), snr_db=-12, rng=rng))))
            for _ in range(5)]
    print("  -12 dB SNR yon hatalari:", np.round(errs, 2))
    assert np.median(errs) < 5.0


def test_no_false_alarm():
    """Sadece gurultu ve yonlu genis bant girisim: drone karari cikmamali."""
    an = Analyzer(GEOM)
    rng = np.random.default_rng(7)
    fa = 0
    for k in range(20):
        x = simulate(GEOM, 0.6, None, rng=rng, interferer_uv=(0.5, 0.1) if k % 2 else None)
        fa += an.process(x)["detected"]
    print(f"  yanlis alarm: {fa}/20")
    assert fa == 0


def test_interferer():
    """Guclu yonlu girisim varken drone yonu yine bulunmali (tonal agirliklandirma)."""
    an = Analyzer(GEOM)
    rng = np.random.default_rng(11)
    x = simulate(GEOM, 1.0, (-0.4, 0.3), snr_db=0, rng=rng, interferer_uv=(0.6, -0.5))
    r = an.process(x)
    e = ang_err((-0.4, 0.3), (r["u"], r["v"]))
    print(f"  girisimli yon hatasi: {e:.2f} derece")
    assert e < 10.0


def test_harmonic_f0():
    rng = np.random.default_rng(13)
    x = simulate(GEOM, 1.0, (0.2, 0.2), snr_db=5, rng=rng, f0=190.0)
    bf = Beamformer(GEOM)
    X = bf.stft(x)
    f0, score = harmonic_score(bf.beam_spectrum(X, 0.2, 0.2), bf.freqs)
    print(f"  f0 tahmini {f0:.0f} Hz (gercek ~190), skor {score:.1f} dB")
    assert score > 6 and min(abs(f0 - 190 * k) for k in (0.5, 1, 2)) < 12


def test_channel_order_matters():
    """Kanal-mikrofon eslesmesi yanlissa (burada: sutunlar ayna) yon de aynalanir.
    Geometri dosyasinin karttaki baglantiyla ayni olmasi gerektigini gosterir."""
    an = Analyzer(GEOM)
    rng = np.random.default_rng(17)
    x = simulate(GEOM, 0.6, (0.5, 0.3), snr_db=5, rng=rng)
    mirror = [int(np.argmin(np.abs(GEOM.pos - p * [-1, 1, 1]).sum(1))) for p in GEOM.pos]
    good, bad = an.process(x), an.process(x[:, mirror])
    assert abs(good["u"] - 0.5) < 0.08 and abs(bad["u"] + 0.5) < 0.08 and abs(bad["v"] - 0.3) < 0.08


def test_parser():
    rng = np.random.default_rng(19)
    pk = [make_pcm_packet(i, rng.integers(-3000, 3000, (160, 16)), shift=2) for i in range(6)]
    stream = b"\x00\x11garbage" + pk[0] + pk[1] + b"D4PK" + pk[2] + pk[3][:100]   # cop + yarim paket
    stream2 = pk[3][100:] + pk[4] + pk[5]
    p = PacketParser()
    got = []
    data = stream + stream2
    for i in range(0, len(data), 777):                # rastgele parcalarla besle
        got += p.feed(data[i:i + 777])
    seqs = [g["seq"] for g in got]
    assert seqs == [0, 1, 2, 3, 4, 5], seqs
    assert got[0]["x"].shape == (160, 16) and abs(got[0]["x"]).max() < 3000 / 2**17 + 1e-9


def test_triangulate():
    target = np.array([30.0, 40.0, 25.0])
    origins = np.array([[0, 0, 0], [50.0, 0, 0], [0, 60.0, 0]])
    d = target - origins
    x, res = triangulate(origins, d)
    assert np.allclose(x, target, atol=1e-6) and res < 1e-6


if __name__ == "__main__":
    ok = True
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn()
                print(f"GECTI  {name}")
            except AssertionError as e:
                ok = False
                print(f"KALDI  {name}: {e}")
    sys.exit(0 if ok else 1)
