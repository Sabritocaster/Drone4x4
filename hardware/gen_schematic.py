#!/usr/bin/env python3
"""Drone4x4 devre semasi cizimi (PDF + PNG).

Baglanti bilgisi elle yazilmaz; gen_pcb.py'nin urettigi netlist.json ve
array_geometry.json dosyalarindan okunur. Boylece sema, PCB ve yazilim ayni
kaynaktan gelir.

    python3 hardware/gen_pcb.py && python3 hardware/gen_schematic.py
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib.patches import Rectangle              # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
geo = json.load(open(os.path.join(HERE, "array_geometry.json")))
net = json.load(open(os.path.join(HERE, "netlist.json")))

fig, ax = plt.subplots(figsize=(16.5, 11.7))          # A3 yatay
ax.set_xlim(0, 165)
ax.set_ylim(0, 117)
ax.axis("off")
K = dict(color="k", lw=1.0)


def wire(*pts, **kw):
    ax.plot([p[0] for p in pts], [p[1] for p in pts], **{**K, **kw})


def dot(x, y):
    ax.plot([x], [y], "ko", ms=3)


def label(x, y, s, **kw):
    ax.text(x, y, s, **{**dict(fontsize=7, va="center", ha="left", family="monospace"), **kw})


def resistor(x, y, name, val, vertical=False):
    if vertical:
        ax.add_patch(Rectangle((x - 0.7, y - 2), 1.4, 4, fc="w", ec="k", lw=1))
        label(x + 1.2, y + 0.8, name)
        label(x + 1.2, y - 0.8, val)
    else:
        ax.add_patch(Rectangle((x - 2, y - 0.7), 4, 1.4, fc="w", ec="k", lw=1))
        label(x, y + 1.6, f"{name} {val}", ha="center")


def cap(x, y, name, val):
    wire((x - 1.2, y + 0.3), (x + 1.2, y + 0.3), lw=1.6)
    wire((x - 1.2, y - 0.3), (x + 1.2, y - 0.3), lw=1.6)
    label(x + 1.6, y, f"{name} {val}")


def gnd(x, y):
    wire((x, y), (x, y - 1))
    for i, w in enumerate((1.2, 0.8, 0.4)):
        wire((x - w, y - 1 - 0.4 * i), (x + w, y - 1 - 0.4 * i))


def vdd(x, y):
    wire((x, y), (x, y + 1))
    wire((x - 1, y + 1), (x + 1, y + 1), lw=1.6)
    label(x, y + 2, "+3V3", ha="center")


ax.text(2, 114, "Drone4x4 - 16 mikrofonlu akustik dizi - devre semasi (v1.0)", fontsize=15, weight="bold")
ax.text(2, 110.5, "ESP32-S3-DevKitC-1 + 16 x ICS-43434 (I2S, alttan portlu MEMS). Her SD hatti 2 mikrofon tasir "
                  "(LR=GND: sol yari-kare, LR=3V3: sag yari-kare).", fontsize=8.5)

# ---------------- ESP32-S3-DevKitC-1 ----------------
ex, ey, ew, eh = 6, 22, 26, 82
ax.add_patch(Rectangle((ex, ey), ew, eh, fc="#eef3fb", ec="k", lw=1.4))
ax.text(ex + ew / 2, ey + eh - 3, "ESP32-S3-DevKitC-1", ha="center", fontsize=10, weight="bold")
ax.text(ex + ew / 2, ey + eh - 6, "(J1 / J2 soketlerine takilir)", ha="center", fontsize=7)
ax.text(ex + ew / 2, ey + 4, "USB (native): 16 kanal ses -> Mac\nUART/COM: log + yukleme", ha="center", fontsize=7)

pins = {}
rows = [("3V3", "J1-1,2", "+3V3")]
for s in geo["sd_gpio"]:
    rows.append((f"IO{s['gpio']}", f"J1-{s['j1_pin']}", f"SD{s['sd']}"))
rows += [(f"IO{geo['ws_gpio']}", "J1-15", "WS_MCU"), (f"IO{geo['bclk_gpio']}", "J1-16", "BCLK_MCU"),
         ("GND", "J1-22, J2-1,21,22", "GND")]
y = ey + eh - 12
for name, pin, n in rows:
    label(ex + ew - 1, y, name, ha="right", fontsize=8)
    label(ex + ew + 0.5, y + 1.1, pin, fontsize=5.5, color="#555")
    pins[n] = (ex + ew, y)
    y -= 5.6

bus_x = 60
# 3V3 + 10 uF
px, py = pins["+3V3"]
wire((px, py), (bus_x + 80, py))
label(bus_x + 81, py, "+3V3 -> tum mikrofonlar (pin 5 VDD), her birinde 100 nF", fontsize=7.5)
dot(44, py)
wire((44, py), (44, py - 1.2))
cap(44, py - 1.5, "C17", "10uF")
gnd(44, py - 1.8)

# SD hatlari + pull-down
refs = {f"SD{k}": [p for p in net[f"SD{k}"] if p.startswith("R")][0].split(".")[0] for k in range(8)}
by_sd = {}
for c in geo["channels"]:
    by_sd.setdefault(c["sd"], {})[c["lr"]] = c
for k in range(8):
    px, py = pins[f"SD{k}"]
    wire((px, py), (bus_x + 80, py))
    rx = 40 + 2.2 * k
    dot(rx, py)
    L, R = by_sd[k]["L"], by_sd[k]["R"]
    label(bus_x + 81, py, f"SD{k} -> {L['ref']}.6 ({L['mic']}, LR=GND, kanal {L['ch']})  +  "
                          f"{R['ref']}.6 ({R['mic']}, LR=3V3, kanal {R['ch']})", fontsize=7.5)
    label(rx + 0.3, py + 1.2, refs[f"SD{k}"], fontsize=5.5)
label(62, pins["SD7"][1] - 2.4, "R3..R10: her SD hattindan GND'ye 100k pull-down", fontsize=7)

# WS / BCLK seri direncler
for n, r, dst in (("WS_MCU", "R2", "WS"), ("BCLK_MCU", "R1", "BCLK")):
    px, py = pins[n]
    wire((px, py), (48, py))
    resistor(50, py, r, "47R")
    wire((52, py), (bus_x + 80, py))
    pin = "pin 1 WS" if dst == "WS" else "pin 4 SCK"
    extra = "FS = 16 kHz" if dst == "WS" else "64 x FS = 1.024 MHz"
    label(bus_x + 81, py, f"{dst} -> tum mikrofonlar ({pin}); {extra}", fontsize=7.5)
px, py = pins["GND"]
wire((px, py), (40, py))
gnd(40, py)

# ---------------- bir SD ciftinin ayrintisi ----------------
bx, by = 44, 4
ax.add_patch(Rectangle((bx - 2, by - 2), 119, 23, fc="#fafafa", ec="#888", lw=0.8, ls="--"))
ax.text(bx, by + 18.5, "Bir SD ciftinin ayrintisi (8 kez tekrarlanir; ornek: SD0)", fontsize=9, weight="bold")


def mic(x, y, ref, name, lr_high):
    ax.add_patch(Rectangle((x, y), 22, 13, fc="#fff8e6", ec="k", lw=1.2))
    ax.text(x + 11, y + 11, f"{ref}  ICS-43434  ({name})", ha="center", fontsize=6.2, weight="bold")
    for i, (num, nm) in enumerate((("1", "WS"), ("4", "SCK"), ("6", "SD"))):
        yy = y + 8 - 3 * i
        label(x + 0.6, yy, f"{num} {nm}")
        wire((x - 4, yy), (x, yy))
        label(x - 4.5, yy, {"WS": "WS", "SCK": "BCLK", "SD": "SD0"}[nm], ha="right")
    for i, (num, nm) in enumerate((("5", "VDD"), ("2", "LR"), ("3", "GND"))):
        yy = y + 8 - 3 * i
        label(x + 21.4, yy, f"{nm} {num}", ha="right")
        wire((x + 22, yy), (x + 27, yy))
    wire((x + 27, y + 8), (x + 27, y + 9))
    vdd(x + 27, y + 9)
    dot(x + 27, y + 8)
    wire((x + 27, y + 8), (x + 33, y + 8), (x + 33, y + 6))
    cap(x + 33, y + 5.7, "C", "100nF")
    wire((x + 33, y + 5.4), (x + 33, y + 2), (x + 27, y + 2))
    dot(x + 27, y + 2)
    gnd(x + 27, y + 2)
    if lr_high:
        wire((x + 27, y + 5), (x + 29.5, y + 5), (x + 29.5, y + 8))
        dot(x + 29.5, y + 8)
        label(x + 23, y + 6.2, "LR=3V3", fontsize=6, color="b")
    else:
        wire((x + 27, y + 5), (x + 27, y + 2))
        label(x + 23, y + 6.2, "LR=GND", fontsize=6, color="b")


L, R = by_sd[0]["L"], by_sd[0]["R"]
mic(bx + 12, by + 1, L["ref"], f"{L['mic']}: sol kanal", False)
mic(bx + 72, by + 1, R["ref"], f"{R['mic']}: sag kanal", True)

# ---------------- kanal tablosu ----------------
tx, ty = 2, 16
ax.text(tx, ty + 2, "Kanal tablosu", fontsize=9, weight="bold")
label(tx, ty, "SD  GPIO  J1   sol(LR=GND)  sag(LR=3V3)", fontsize=6.5, weight="bold")
for k in range(8):
    s = geo["sd_gpio"][k]
    L, R = by_sd[k]["L"], by_sd[k]["R"]
    label(tx, ty - 1.7 * (k + 1), f"{k}   IO{s['gpio']:<3}  {s['j1_pin']:<3}  k{L['ch']:<2} {L['mic']:<3} {L['ref']:<3}   "
                                  f"k{R['ch']:<2} {R['mic']:<3} {R['ref']}", fontsize=6.5)

for ext in ("pdf", "png"):
    fig.savefig(os.path.join(HERE, f"schematic.{ext}"), dpi=170, bbox_inches="tight")
print("schematic.pdf / schematic.png yazildi")
