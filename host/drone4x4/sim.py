"""Donanim olmadan deneme icin benzetim: sentetik drone sesi + dizi yayilimi."""
import numpy as np

from . import C_SOUND


def drone_signal(n, fs, rng, f0=None, rotors=4):
    """Kabaca quadcopter benzeri ses: her rotor icin kanat gecis frekansi (f0)
    ve katlari + genis bantli hava gurultusu. Birim RMS doner."""
    t = np.arange(n) / fs
    base = f0 or rng.uniform(150, 230)
    x = np.zeros(n)
    for _ in range(rotors):
        fr = base * (1 + rng.uniform(-0.03, 0.03))
        wander = 1 + 0.004 * np.sin(2 * np.pi * rng.uniform(0.3, 1.5) * t + rng.uniform(0, 6.28))
        ph = 2 * np.pi * np.cumsum(fr * wander) / fs
        for h in range(1, int(0.45 * fs / fr)):
            x += rng.uniform(0.5, 1.0) / h**0.8 * np.sin(h * ph + rng.uniform(0, 6.28))
    noise = rng.standard_normal(n)
    noise = np.diff(noise, prepend=0.0)               # yuksek frekans agirlikli
    x = x / x.std() + 0.25 * noise / noise.std()
    return x / x.std()


def propagate(sig, pos, uvw, fs, c=C_SOUND):
    """Uzak alan: sinyali her mikrofona kesirli gecikmeyle dagitir. Donus (N, M)."""
    n = len(sig)
    nfft = int(2 ** np.ceil(np.log2(n + 256)))
    f = np.fft.rfftfreq(nfft, 1 / fs)
    tau = pos @ (np.asarray(uvw) / np.linalg.norm(uvw)) / c          # erken varis suresi
    X = np.fft.rfft(sig, nfft)
    return np.fft.irfft(X[:, None] * np.exp(2j * np.pi * f[:, None] * tau[None, :]), nfft, axis=0)[:n]


def uv_to_uvw(u, v):
    return np.array([u, v, np.sqrt(max(0.0, 1 - u * u - v * v))])


def simulate(geom, dur, uv, snr_db=0.0, fs=None, rng=None, interferer_uv=None, f0=None):
    """Sabit (u,v) yonunde drone + her mikrofonda bagimsiz gurultu.

    snr_db: tek mikrofondaki drone/gurultu guc orani. Donus: (N, M) float32.
    """
    rng = rng or np.random.default_rng()
    fs = fs or geom.fs
    n = int(dur * fs)
    x = np.zeros((n, geom.n))
    if uv is not None:
        x += 10 ** (snr_db / 20) * propagate(drone_signal(n, fs, rng, f0), geom.pos, uv_to_uvw(*uv), fs)
    if interferer_uv is not None:                       # yonlu genis bant girisim (ruzgar, arac...)
        x += propagate(rng.standard_normal(n), geom.pos, uv_to_uvw(*interferer_uv), fs)
    x += rng.standard_normal((n, geom.n))
    return (x * 0.002).astype(np.float32)               # ~ -54 dBFS gurultu tabani


class SimSource:
    """Canli arayuz icin: gokyuzunde daire cizen sanal drone (gercek zamanli)."""

    def __init__(self, geom, snr_db=0.0, period=40.0, seed=0, block=0.128):
        import time
        self.geom, self.snr, self.period = geom, snr_db, period
        self.fs = geom.fs
        self.rng = np.random.default_rng(seed)
        self.n = int(block * self.fs)
        self.t0 = time.time()
        self.sent = 0
        # surekli (kesintisiz) drone sinyali: uzun bir dongu uretip parca parca kullan
        self.sig = drone_signal(self.fs * 20, self.fs, self.rng)
        self.info = "benzetim"

    def truth(self, t):
        ph = 2 * np.pi * t / self.period
        r = 0.55 + 0.25 * np.sin(0.37 * ph)
        return r * np.cos(ph), r * np.sin(ph)

    def read(self):
        """Gercek zamana gore birikmis bloklari dondurur (yoksa None)."""
        import time
        due = int((time.time() - self.t0) * self.fs) - self.sent
        if due < self.n:
            return None
        out = []
        for _ in range(min(due // self.n, 8)):
            i = self.sent % (len(self.sig) - self.n - 256)
            u, v = self.truth(self.sent / self.fs)
            x = 10 ** (self.snr / 20) * propagate(self.sig[i:i + self.n], self.geom.pos, uv_to_uvw(u, v), self.fs)
            x += self.rng.standard_normal(x.shape)
            out.append((x * 0.002).astype(np.float32))
            self.sent += self.n
        return np.concatenate(out)

    def close(self):
        pass
