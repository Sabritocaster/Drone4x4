"""ESP32 <-> bilgisayar paket protokolu ve seri port kaynagi (bkz. firmware/src/main.c)."""
import struct
import threading
import time
from collections import deque

import numpy as np

HDR = struct.Struct("<4sIIHBBHH")      # magic, seq, fs, n, nch, shift, resyncs, drops
MAGIC_PCM, MAGIC_RAW = b"D4PK", b"D4RW"


class PacketParser:
    """Bayt akisindan paket ayiklar; bozuk/eksik veride bir sonraki basliga atlar."""

    def __init__(self):
        self.buf = bytearray()
        self.skipped = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i_p, i_r = self.buf.find(MAGIC_PCM), self.buf.find(MAGIC_RAW)
            cand = [i for i in (i_p, i_r) if i >= 0]
            if not cand:
                keep = min(len(self.buf), 3)
                self.skipped += len(self.buf) - keep
                del self.buf[:len(self.buf) - keep]
                return out
            i = min(cand)
            if i:
                self.skipped += i
                del self.buf[:i]
            if len(self.buf) < HDR.size:
                return out
            magic, seq, fs, n, nch, shift, resyncs, drops = HDR.unpack_from(self.buf)
            is_pcm = magic == MAGIC_PCM
            plen = n * nch * 2 if is_pcm else n * 2
            if (is_pcm and not (0 < n <= 4096 and 0 < nch <= 32 and shift <= 8)) or plen > 200000:
                del self.buf[:4]                       # sahte baslik
                self.skipped += 4
                continue
            if len(self.buf) < HDR.size + plen:
                return out
            payload = bytes(self.buf[HDR.size:HDR.size + plen])
            del self.buf[:HDR.size + plen]
            if is_pcm:
                pcm = np.frombuffer(payload, "<i2").reshape(n, nch)
                # 24 bit tam olcege gore normalize: int16 / 2^(15+shift)
                x = pcm.astype(np.float32) / float(1 << (15 + shift))
                out.append(dict(type="pcm", seq=seq, fs=fs, shift=shift, resyncs=resyncs,
                                drops=drops, x=x, clipped=int(np.abs(pcm).max() >= 32767)))
            else:
                out.append(dict(type="raw", seq=seq, fs=fs, ws_bit=nch,
                                words=np.frombuffer(payload, "<u2").copy()))


def make_pcm_packet(seq, pcm_i16, fs=16000, shift=2, resyncs=0, drops=0):
    """Test/benzetim icin firmware ile ayni bicimde paket uretir."""
    n, nch = pcm_i16.shape
    return HDR.pack(MAGIC_PCM, seq, fs, n, nch, shift, resyncs, drops) + pcm_i16.astype("<i2").tobytes()


def find_port():
    """Espressif USB-Serial-JTAG (VID 303A) portunu bulur."""
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == 0x303A:
            return p.device
    for p in ports:
        if "usbmodem" in p.device:
            return p.device
    raise RuntimeError("ESP32-S3 USB portu bulunamadi. Kartin 'USB' yazan (native) portunu takin "
                       "veya --port ile belirtin. Mevcut: " + ", ".join(p.device for p in ports))


class SerialSource:
    """Arka planda seri portu okur; read() birikmis ornekleri (N,16) dondurur."""

    def __init__(self, port=None):
        import serial
        self.port = port or find_port()
        self.ser = serial.Serial(self.port, 2000000, timeout=0.05)
        self.parser = PacketParser()
        self.q = deque()
        self.raw = deque(maxlen=4)
        self.lock = threading.Lock()
        self.fs = None
        self.stats = dict(packets=0, lost=0, resyncs=0, drops=0, clipped=0, shift=None)
        self._last_seq = None
        self._run = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        t0 = time.time()
        while self.fs is None and time.time() - t0 < 3.0:
            time.sleep(0.02)
        if self.fs is None:
            raise RuntimeError(f"{self.port}: 3 sn icinde veri paketi gelmedi (firmware yuklu mu, dogru port mu?)")
        self.info = f"{self.port} @ {self.fs} Hz"

    def _loop(self):
        while self._run:
            try:
                data = self.ser.read(8192)
            except Exception:
                break
            if not data:
                continue
            for p in self.parser.feed(data):
                if p["type"] == "raw":
                    self.raw.append(p)
                    continue
                st = self.stats
                if self._last_seq is not None:
                    gap = (p["seq"] - self._last_seq - 1) & 0xFFFFFFFF
                    if 0 < gap < 1000:
                        st["lost"] += gap
                self._last_seq = p["seq"]
                st["packets"] += 1
                st["resyncs"], st["drops"], st["shift"] = p["resyncs"], p["drops"], p["shift"]
                st["clipped"] += p["clipped"]
                self.fs = p["fs"]
                with self.lock:
                    self.q.append(p["x"])

    def read(self):
        with self.lock:
            if not self.q:
                return None
            x = np.concatenate(list(self.q))
            self.q.clear()
        return x

    def command(self, c):
        self.ser.write(c.encode())

    def request_raw(self, timeout=2.0):
        self.raw.clear()
        self.command("R")
        t0 = time.time()
        while not self.raw and time.time() - t0 < timeout:
            time.sleep(0.01)
        return self.raw.pop() if self.raw else None

    def close(self):
        self._run = False
        self.th.join(timeout=1)
        self.ser.close()


class FileSource:
    """Kayitli .npz dosyasini (record.py ciktisi) gercek zamanli gibi oynatir."""

    def __init__(self, path, realtime=True, block=0.128):
        d = np.load(path)
        self.x, self.fs = d["x"].astype(np.float32), int(d["fs"])
        self.n = int(block * self.fs)
        self.i = 0
        self.realtime = realtime
        self.t0 = time.time()
        self.info = path

    def read(self):
        if self.i >= len(self.x):
            raise EOFError
        if self.realtime and (time.time() - self.t0) * self.fs < self.i + self.n:
            return None
        out = self.x[self.i:self.i + self.n]
        self.i += self.n
        return out

    def close(self):
        pass
