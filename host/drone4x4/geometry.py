"""Dizi geometrisi: kanal -> mikrofon konumu.

Tek kaynak hardware/array_geometry.json dosyasidir (PCB ureteci yazar), boylece
yazilimdaki kanal sirasi karttaki baglantiyla her zaman ayni kalir.

Dizi ekseni: kartin ON yuzune bakarken x saga, y yukari, z karttan disari
(sesin geldigi taraf). Birim metre.
"""
import json
import os

import numpy as np

DEFAULT_JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "..", "..", "hardware", "array_geometry.json")


class ArrayGeometry:
    def __init__(self, path=None):
        with open(path or DEFAULT_JSON) as f:
            d = json.load(f)
        ch = sorted(d["channels"], key=lambda c: c["ch"])
        assert [c["ch"] for c in ch] == list(range(len(ch))), "kanal numaralari eksik"
        self.name = d["name"]
        self.fs = d["fs"]
        self.pos = np.array([[c["x"], c["y"], c["z"]] for c in ch])          # (M, 3)
        self.mic_names = [c["mic"] for c in ch]
        # Kanal bazli ek gecikme duzeltmesi (ornek cinsinden). Sol/sag kanal
        # mikrofonlari farkli anda ornekliyorsa (bazi INMP441 modulleri) buraya yazilir.
        self.delay_samples = np.array([c.get("delay_samples", 0.0) for c in ch])
        self.gain = np.array([c.get("gain", 1.0) for c in ch])

    @property
    def n(self):
        return len(self.pos)

    @property
    def aperture(self):
        return float(np.ptp(self.pos[:, 0]))


def uvw_to_azel(u, v, mount="up"):
    """Yon kosinusleri (dizi ekseninde) -> azimut/yukselis (derece).

    mount="up"   : kart yere yatik, on yuz gokyuzune bakiyor. Kartin +y kenari
                   referans yon (ornegin kuzey). az: +y'den saat yonunde, el: ufuktan yukari.
    mount="front": kart dik, on yuz ufka bakiyor. az: bakis yonunden saga pozitif,
                   el: yukari pozitif.
    """
    w = np.sqrt(np.clip(1.0 - u * u - v * v, 0.0, 1.0))
    if mount == "up":
        return np.degrees(np.arctan2(u, v)) % 360.0, np.degrees(np.arcsin(w))
    return np.degrees(np.arctan2(u, w)), np.degrees(np.arcsin(np.clip(v, -1, 1)))


def azel_to_uv(az, el, mount="up"):
    az, el = np.radians(az), np.radians(el)
    if mount == "up":
        return np.cos(el) * np.sin(az), np.cos(el) * np.cos(az)
    return np.cos(el) * np.sin(az), np.sin(el)


def triangulate(origins, directions):
    """Birden fazla dizinin yon isinlarindan 3B konum (en kucuk kareler).

    origins: (N,3) dizi konumlari, directions: (N,3) dunya eksenindeki birim yon
    vektorleri. Donus: (konum, isinlara ortalama uzaklik).
    """
    origins = np.asarray(origins, float)
    d = np.asarray(directions, float)
    d = d / np.linalg.norm(d, axis=1, keepdims=True)
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for p, k in zip(origins, d):
        P = np.eye(3) - np.outer(k, k)
        A += P
        b += P @ p
    x = np.linalg.solve(A, b)
    res = np.mean([np.linalg.norm((np.eye(3) - np.outer(k, k)) @ (x - p)) for p, k in zip(origins, d)])
    return x, float(res)
