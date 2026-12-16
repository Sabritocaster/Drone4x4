"""Hüzme olusturma (beamforming) ile yon bulma ve harmonik drone dedektoru.

Yontem: frekans bolgesinde yonlendirilmis tepki gucu (SRP, gecikme-topla).
Yarim kure, yon kosinusleri (u, v) izgarasiyla taranir; her yon icin 16 kanal
o yonden gelen duzlem dalgaya gore hizalanip toplanir. Toplam gucun kanal
gucune orani (0..1) "uyum" haritasini verir: tek bir uzak kaynak icin ~1,
yonsuz gurultu icin ~1/16.

Drone'a ozgu agirlik: pervane sesi harmonik (tonal) oldugundan, spektrumda
komsularina gore sivrilen frekans kutulari daha cok agirliklandirilir.
"""
import numpy as np
from scipy.ndimage import median_filter

from . import C_SOUND


class Beamformer:
    def __init__(self, geom, fs=None, nfft=1024, fmin=800.0, fmax=4000.0, ngrid=41,
                 max_sin=0.985, c=C_SOUND):
        self.geom = geom
        self.fs = fs or geom.fs
        self.nfft = nfft
        self.hop = nfft // 2
        self.c = c
        self.win = np.hanning(nfft).astype(np.float32)
        self.freqs = np.fft.rfftfreq(nfft, 1.0 / self.fs)
        self.sel = np.where((self.freqs >= fmin) & (self.freqs <= fmax))[0]

        ax = np.linspace(-1, 1, ngrid)
        self.ax = ax
        U, V = np.meshgrid(ax, ax)                    # V satir, U sutun
        self.mask = (U**2 + V**2) <= max_sin**2
        self.u, self.v = U[self.mask], V[self.mask]
        self.A = self._steer(self.u, self.v, self.freqs[self.sel]).astype(np.complex64)   # (F,G,M)
        # kanal gecikme kalibrasyonu: X_m'i exp(+j2pi f d_m/fs) ile carp
        self.cal = (np.exp(2j * np.pi * np.outer(self.freqs, geom.delay_samples) / self.fs)
                    / geom.gain[None, :]).astype(np.complex64)                            # (Fall,M)

    def _steer(self, u, v, freqs):
        """a[f,g,m] = exp(j 2 pi f (p_m . s_g) / c): s yonunden gelen duzlem dalganin fazi."""
        u, v = np.atleast_1d(u), np.atleast_1d(v)
        w = np.sqrt(np.clip(1 - u**2 - v**2, 0, 1))
        tau = (np.stack([u, v, w], 1) @ self.geom.pos.T) / self.c          # (G,M)
        return np.exp(2j * np.pi * freqs[:, None, None] * tau[None, :, :])

    def stft(self, x):
        """x: (N, M) -> X: (K, F, M) kalibrasyon uygulanmis kisa sureli spektrumlar."""
        n = (len(x) - self.nfft) // self.hop + 1
        if n < 1:
            raise ValueError("blok nfft'den kisa")
        idx = np.arange(self.nfft)[None, :] + self.hop * np.arange(n)[:, None]
        fr = x[idx] * self.win[None, :, None]                              # (K, nfft, M)
        return np.fft.rfft(fr, axis=1).astype(np.complex64) * self.cal[None]

    def weights(self, X, mode="tonal"):
        """Frekans agirliklari (secili bant icin)."""
        S = np.mean(np.abs(X) ** 2, axis=(0, 2))                           # (Fall,)
        if mode == "flat":
            return np.ones(len(self.sel)), S
        floor = median_filter(S, size=31, mode="nearest") + 1e-20
        w = np.clip(S / floor - 1.5, 0, 30)[self.sel]
        if w.sum() < 1e-6:
            w = np.ones(len(self.sel))
        return w, S

    def srp(self, X, mode="tonal"):
        """Uyum haritasi. Donus: (P (G,), harita (ngrid,ngrid) maskeli, S spektrum)."""
        w, S = self.weights(X, mode)
        Xs = X[:, self.sel, :]                                             # (K,F,M)
        Y = np.einsum("fgm,kfm->fgk", self.A.conj(), Xs, optimize=True)
        num = np.sum(np.abs(Y) ** 2, axis=2)                               # (F,G)
        den = self.geom.n * np.sum(np.abs(Xs) ** 2, axis=(0, 2)) + 1e-20   # (F,)
        P = (w[:, None] * num / den[:, None]).sum(0) / w.sum()
        img = np.full(self.mask.shape, np.nan, dtype=np.float32)
        img[self.mask] = P
        return P, img, S

    def peak(self, P):
        """En guclu yon; izgara araligindan ince cozunurluk icin agirlik merkezi."""
        g = int(np.argmax(P))
        d2 = (self.u - self.u[g]) ** 2 + (self.v - self.v[g]) ** 2
        step = self.ax[1] - self.ax[0]
        nb = d2 <= (1.5 * step) ** 2
        wt = np.clip(P[nb] - np.median(P), 0, None) ** 2
        u = float((wt * self.u[nb]).sum() / wt.sum())
        v = float((wt * self.v[nb]).sum() / wt.sum())
        # dizi kazanci olcusu: 1 = yonsuz gurultu, M (=16) = kusursuz tek kaynak
        contrast = float(P[g] * self.geom.n)
        return u, v, float(P[g]), contrast

    def beam_spectrum(self, X, u, v):
        """(u,v) yonune hizalanmis toplam sinyalin guc spektrumu (tum frekanslar)."""
        a = self._steer(u, v, self.freqs)[:, 0, :]                         # (Fall,M)
        y = np.einsum("fm,kfm->kf", a.conj(), X) / self.geom.n
        return np.mean(np.abs(y) ** 2, axis=0)


def harmonic_score(spec, freqs, f0_range=(70.0, 420.0), fmax=4000.0, fmin=150.0):
    """Pervane sesi dedektoru: spektrumda f0'in katlarinda sivrilik arar.

    Donus: (f0 Hz, skor dB). Skor, harmonik kutularinin yerel gurultu tabanina
    gore ortalama cikintisidir; drone yokken ~0-2 dB, varken tipik > 6 dB.
    """
    df = freqs[1] - freqs[0]
    floor = median_filter(spec, size=max(9, int(250 / df) | 1), mode="nearest") + 1e-30
    prom = np.clip(10 * np.log10(spec / floor + 1e-12), 0, 25)
    # her kutu icin +-1 komsu en buyugu: ince frekans kaymalarina tolerans
    prom = np.maximum(prom, np.maximum(np.roll(prom, 1), np.roll(prom, -1)))
    best_f0, best = 0.0, 0.0
    for f0 in np.arange(f0_range[0], f0_range[1], 1.0):
        h = np.arange(1, int(fmax / f0) + 1) * f0
        h = h[h >= fmin]
        if len(h) < 4:
            continue
        s = prom[np.round(h / df).astype(int)].mean()
        # alt harmonik (f0/2) yanilgisini onlemek icin yuksek f0 hafif odullendirilir
        s_adj = s * (1 + 0.15 * np.log2(f0 / f0_range[0]))
        if s_adj > best:
            best, best_f0, raw = s_adj, f0, s
    return float(best_f0), float(raw if best > 0 else 0.0)


class Tracker:
    """Basit yon takibi: M/N tespit mantigi + ustel yumusatma."""

    def __init__(self, alpha=0.4, need=3, window=5, gate=0.35):
        self.alpha, self.need, self.window, self.gate = alpha, need, window, gate
        self.hist = []
        self.uv = None

    def update(self, u, v, detected):
        self.hist = (self.hist + [bool(detected)])[-self.window:]
        active = sum(self.hist) >= self.need
        if detected:
            if self.uv is None or np.hypot(u - self.uv[0], v - self.uv[1]) > self.gate:
                self.uv = (u, v)                       # yeni hedef / buyuk sicrama
            else:
                a = self.alpha
                self.uv = (self.uv[0] + a * (u - self.uv[0]), self.uv[1] + a * (v - self.uv[1]))
        if not active and not any(self.hist):
            self.uv = None
        return active, self.uv


class Analyzer:
    """Bir ses blogundan yon + drone karari ureten ust seviye sinif."""

    def __init__(self, geom, fs=None, mount="up", score_thr=5.0, contrast_thr=2.4, **bf_kw):
        self.bf = Beamformer(geom, fs, **bf_kw)
        self.mount = mount
        self.score_thr, self.contrast_thr = score_thr, contrast_thr
        self.tracker = Tracker()

    def process(self, x):
        from .geometry import uvw_to_azel
        bf = self.bf
        X = bf.stft(x)
        P, img, S = bf.srp(X)
        u, v, pk, contrast = bf.peak(P)
        spec = bf.beam_spectrum(X, u, v)
        f0, score = harmonic_score(spec, bf.freqs, fmax=bf.freqs[bf.sel[-1]])
        detected = score >= self.score_thr and contrast >= self.contrast_thr
        active, uv = self.tracker.update(u, v, detected)
        az, el = uvw_to_azel(*(uv if uv else (u, v)), mount=self.mount)
        return dict(u=u, v=v, az=float(az), el=float(el), coherence=pk, contrast=contrast,
                    f0=f0, score=score, detected=detected, active=active, track=uv,
                    map=img, spec=spec, rms=np.sqrt(np.mean(x**2, axis=0)))
