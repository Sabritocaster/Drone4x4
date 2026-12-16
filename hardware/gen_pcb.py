#!/usr/bin/env python3
"""Drone4x4 mikrofon dizisi PCB ureteci.

Bu betik kartin TEK kaynagidir: yerlesim, baglanti listesi (netlist), yollar,
bakir dolgu (GND), DRC kontrolu ve uretim dosyalari (Gerber, Excellon delik,
BOM, Pick&Place) buradan uretilir. KiCad gerektirmez.

    python3 hardware/gen_pcb.py            # hardware/production/ altina yazar

Koordinat sistemi: kartin ON yuzune (sesin girdigi, bilesensiz yuz) bakarken
x saga, y asagi, orijin kart merkezi, birim mm. Tum SMD parcalar ARKA yuzdedir
(B.Cu); mikrofonlar alttan portludur, ses PCB'deki 0.5 mm delikten girer.

Katman plani (2 kat, 1.6 mm FR4):
  B.Cu (arka): parcalar, kisa cikis yollari, dikey ana hatlar, GND dolgu
  F.Cu (on)  : satir boyunca yatay veri/saat/besleme hatlari, GND dolgu
"""
import csv
import json
import math
import os
import sys
import zipfile

from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath
from shapely import affinity
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box
from shapely.ops import unary_union
from shapely.strtree import STRtree

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "production")
NAME = "drone4x4"

# ----------------------------------------------------------------------------
# Tasarim parametreleri
# ----------------------------------------------------------------------------
BOARD = 150.0            # kare kart kenari
CORNER_R = 4.0
PITCH = 40.0             # mikrofonlar arasi mesafe
GRID = [-1.5 * PITCH, -0.5 * PITCH, 0.5 * PITCH, 1.5 * PITCH]   # -60 -20 20 60
MOUNT = 69.0             # M3 montaj delikleri (+-69, +-69)

W_SIG = 0.25             # sinyal yolu
W_PWR = 0.30             # 3V3 yolu
VIA_D, VIA_DRILL = 0.60, 0.30
CLR = 0.20               # farkli netler arasi en az aciklik (DRC)
POUR_CLR = 0.30          # GND dolgunun diger netlere acikligi
EDGE_CLR = 0.50          # bakir - kart kenari
MASK_EXP = 0.05

HDR_PAD, HDR_DRILL = 1.70, 1.00
HDR_N = 22
HDR_X0 = -26.67          # pin 1 x (on yuzden bakista solda; anten ucu)
J1_Y = -12.70            # DevKitC sol sirasi (3V3 ... GND)
J2_Y = 12.70             # DevKitC sag sirasi, klon kartlar (sira araligi 25.40 mm)
J2B_Y = 10.16            # DevKitC sag sirasi, orijinal Espressif (22.86 mm)

# DevKitC-1 pin adlari (pin 1 anten tarafinda)
J1_NAMES = ["3V3", "3V3", "RST", "IO4", "IO5", "IO6", "IO7", "IO15", "IO16", "IO17", "IO18",
            "IO8", "IO3", "IO46", "IO9", "IO10", "IO11", "IO12", "IO13", "IO14", "5V", "GND"]
J2_NAMES = ["GND", "TX", "RX", "IO1", "IO2", "IO42", "IO41", "IO40", "IO39", "IO38", "IO37",
            "IO36", "IO35", "IO0", "IO45", "IO48", "IO47", "IO21", "IO20", "IO19", "GND", "GND"]

# SD hatti k -> (satir, taraf, J1 pin no). Satir 0 ustte (on yuzden bakista).
SD_MAP = [(0, "L", 6), (1, "L", 7), (2, "L", 8), (3, "L", 9),
          (3, "R", 10), (2, "R", 11), (1, "R", 12), (0, "R", 17)]
PIN_WS, PIN_BCLK = 15, 16
TRUNK_X = {"+3V3": -25.40, "WS": 7.62, "BCLK": 12.70}     # B.Cu dikey ana hatlar

# Mikrofon hucresi icindeki yerel ofsetler (ayak izi orijinine gore, on yuz bakisi)
PORT_DY = -0.71          # ses deligi govde merkezinden 0.71 mm yukarida
Y_VDD, Y_BCLK, Y_WS, Y_SD = -2.40, 0.542, 1.364, 3.50    # F.Cu yatay hat ofsetleri

# LCSC / RobotistanPro parca kodlari
PARTS = {
    "MIC":   dict(value="ICS-43434", footprint="LGA-6_3.5x2.65mm", lcsc="C5656610",
                  desc="I2S MEMS mikrofon, alttan portlu (TDK InvenSense)"),
    "C100N": dict(value="100nF", footprint="C0402", lcsc="C1525",
                  desc="MLCC 100nF 16V X7R 0402"),
    "C10U":  dict(value="10uF", footprint="C0805", lcsc="C15850",
                  desc="MLCC 10uF 25V X5R 0805"),
    "R100K": dict(value="100k", footprint="R0402", lcsc="C25741",
                  desc="Direnc 100k 1% 0402 (SD pull-down)"),
    "R47":   dict(value="47R", footprint="R0402", lcsc="C25118",
                  desc="Direnc 47R 1% 0402 (BCLK/WS seri sonlandirma)"),
}

# ----------------------------------------------------------------------------
# Model
# ----------------------------------------------------------------------------
pads = []      # dict(ref,num,net,layers,geom,mask,paste,flash)
tracks = []    # dict(net,layer,pts,w,geom)
vias = []      # dict(net,x,y,geom)
npth = []      # (x,y,d)
pth = []       # (x,y,d)
comps = []     # dict(ref,part,x,y,rot,side)
silk = {"F": [], "B": []}
keepouts = []  # (geom) her iki katmanda bakir yasak
mask_extra = {"F": [], "B": []}
nc_id = [0]


def circle(x, y, d, res=24):
    return Point(x, y).buffer(d / 2.0, resolution=res)


def rect(x, y, w, h):
    return box(x - w / 2, y - h / 2, x + w / 2, y + h / 2)


def add_smd(ref, num, net, x, y, w, h, paste=True):
    g = rect(x, y, w, h)
    pads.append(dict(ref=ref, num=num, net=net, layers="B", geom=g,
                     mask=g.buffer(MASK_EXP, join_style=2),
                     paste=[g] if paste is True else (paste or []),
                     flash=("R", x, y, w, h)))


def add_th(ref, num, net, x, y, d=HDR_PAD, drill=HDR_DRILL):
    if net is None:
        nc_id[0] += 1
        net = f"NC{nc_id[0]}"
    g = circle(x, y, d)
    pads.append(dict(ref=ref, num=num, net=net, layers="FB", geom=g,
                     mask=circle(x, y, d + 2 * MASK_EXP), paste=[],
                     flash=("C", x, y, d), th=True))
    pth.append((x, y, drill))


def add_track(net, layer, pts, w=W_SIG):
    pts = [(float(a), float(b)) for a, b in pts]
    tracks.append(dict(net=net, layer=layer, pts=pts, w=w,
                       geom=LineString(pts).buffer(w / 2.0, resolution=8)))


def add_via(net, x, y):
    for v in vias:
        if abs(v["x"] - x) < 1e-6 and abs(v["y"] - y) < 1e-6:
            assert v["net"] == net, (v, net)
            return
    vias.append(dict(net=net, x=x, y=y, geom=circle(x, y, VIA_D)))
    pth.append((x, y, VIA_DRILL))


_FONT = FontProperties(family="DejaVu Sans", weight="bold")


def text_geom(s, h, cx, cy, mirror=False, rot=0.0):
    """Metni dolu cokgenlere cevirir (h: buyuk harf yuksekligi mm, merkez cx,cy)."""
    g = None
    for p in TextPath((0, 0), s, size=10, prop=_FONT).to_polygons():
        if len(p) < 4:
            continue
        poly = Polygon(p).buffer(0)
        g = poly if g is None else g.symmetric_difference(poly)
    k = h / 7.29
    g = affinity.scale(g, k, -k, origin=(0, 0))
    if mirror:
        g = affinity.scale(g, -1, 1, origin=(0, 0))
    x0, y0, x1, y1 = g.bounds
    g = affinity.translate(g, -(x0 + x1) / 2, -(y0 + y1) / 2)
    if rot:
        g = affinity.rotate(g, rot, origin=(0, 0))
    return affinity.translate(g, cx, cy)


def silk_line(side, pts, w=0.15):
    silk[side].append(LineString(pts).buffer(w / 2, resolution=4))


def silk_text(side, s, h, x, y, rot=0.0):
    silk[side].append(text_geom(s, h, x, y, mirror=(side == "B"), rot=rot))


# ----------------------------------------------------------------------------
# Yerlesim + yollar
# ----------------------------------------------------------------------------
def hdr_x(n):
    return HDR_X0 + 2.54 * (n - 1)


mics = []   # dict(name, ref, row, col, x, y, sd, lr, ch)


def place_mic(row, col, sd_k, is_right):
    """ICS-43434, arka yuz. Ses deligi tam (GRID[col], GRID[row]) noktasinda."""
    idx = row * 4 + col + 1
    ref = f"U{idx}"
    px, py = GRID[col], GRID[row]
    ox, oy = px, py - PORT_DY            # govde merkezi
    sd = f"SD{sd_k}"

    # KiCad Sensor_Audio:InvenSense_ICS-43434-6_3.5x2.65mm ayak izinin alt yuze
    # cevrilmis hali (y isareti degisir). Pin: 1 WS, 2 LR, 3 GND, 4 SCK, 5 VDD, 6 SD
    pw, ph = 0.60, 0.522
    shrink = lambda x, y: [rect(x, y, pw - 0.1, ph - 0.1)]
    lr_net = "+3V3" if is_right else "GND"
    add_smd(ref, "1", "WS", ox - 0.9, oy + 1.364, pw, ph, paste=shrink(ox - 0.9, oy + 1.364))
    add_smd(ref, "2", lr_net, ox - 0.9, oy + 0.542, pw, ph, paste=shrink(ox - 0.9, oy + 0.542))
    add_smd(ref, "4", "BCLK", ox + 0.9, oy + 0.542, pw, ph, paste=shrink(ox + 0.9, oy + 0.542))
    add_smd(ref, "5", "+3V3", ox + 0.9, oy + 1.364, pw, ph, paste=shrink(ox + 0.9, oy + 1.364))
    add_smd(ref, "6", sd, ox, oy + 1.364, pw, ph, paste=shrink(ox, oy + 1.364))
    # Pin 3: ses deligini cevreleyen GND halkasi (lehim akustik sizdirmazlik saglar)
    ring = circle(px, py, 2 * 0.8125, 32).difference(circle(px, py, 2 * 0.5125, 32))
    cross = box(px - 1, py - 0.05, px + 1, py + 0.05).union(box(px - 0.05, py - 1, px + 0.05, py + 1))
    ring_paste = circle(px, py, 2 * 0.811, 32).difference(circle(px, py, 2 * 0.5603, 32)).difference(cross)
    pads.append(dict(ref=ref, num="3", net="GND", layers="B", geom=ring,
                     mask=ring.buffer(MASK_EXP), paste=[ring_paste], flash=None))
    npth.append((px, py, 0.5))
    mask_extra["F"].append(circle(px, py, 0.7))
    mask_extra["B"].append(circle(px, py, 0.6))
    comps.append(dict(ref=ref, part="MIC", x=ox, y=oy, rot=0, side="B"))

    # --- arka yuz cikislari ---
    add_track("WS", "B", [(ox - 0.9, oy + 1.364), (ox - 2.2, oy + 1.364)])
    add_via("WS", ox - 2.2, oy + Y_WS)
    add_track("BCLK", "B", [(ox + 0.9, oy + 0.542), (ox + 2.2, oy + 0.542)])
    add_via("BCLK", ox + 2.2, oy + Y_BCLK)
    add_track(sd, "B", [(ox, oy + 1.364), (ox, oy + Y_SD)])
    add_via(sd, ox, oy + Y_SD)
    # 3V3: pin -> kondansator -> yukari via (F.Cu besleme hattina)
    add_track("+3V3", "B", [(ox + 0.9, oy + 1.364), (ox + 3.0, oy + 1.364), (ox + 3.0, oy + 1.72)], W_PWR)
    add_track("+3V3", "B", [(ox + 3.0, oy + 1.364), (ox + 3.0, oy + Y_VDD)], W_PWR)
    add_via("+3V3", ox + 3.0, oy + Y_VDD)
    # LR secimi: sol kanal -> GND halkasina, sag kanal -> 3V3'e
    if is_right:
        add_track("+3V3", "B", [(ox - 0.9, oy + 0.542), (ox - 1.7, oy + 0.542), (ox - 1.7, oy + Y_VDD)])
        add_via("+3V3", ox - 1.7, oy + Y_VDD)
    else:
        add_track("GND", "B", [(ox - 0.9, oy + 0.542), (ox - 0.55, oy - 0.15)])
    # GND halkasini on yuz dolgusuna baglayan via
    add_via("GND", ox + 1.9, oy - 0.9)
    add_track("GND", "B", [(ox + 1.9, oy - 0.9), (ox + 0.7, oy - 0.75)])

    # 100 nF ayirma kondansatoru (dikey 0402)
    cref = f"C{idx}"
    add_smd(cref, "1", "+3V3", ox + 3.0, oy + 1.72, 0.62, 0.56)
    add_smd(cref, "2", "GND", ox + 3.0, oy + 2.68, 0.62, 0.56)
    comps.append(dict(ref=cref, part="C100N", x=ox + 3.0, y=oy + 2.2, rot=90, side="B"))

    # arka serigrafi: govde cercevesi + pin 1 isareti + referans
    a, b = 1.425, 1.85
    silk_line("B", [(ox - a, oy - b), (ox + a, oy - b), (ox + a, oy + b), (ox - a, oy + b), (ox - a, oy - b)], 0.12)
    silk["B"].append(Polygon([(ox - a, oy + b), (ox - a - 0.45, oy + b), (ox - a, oy + b + 0.45)]))
    silk_text("B", ref, 0.9, ox - 4.3, oy - 0.7)
    # on serigrafi: port cevresi + mikrofon numarasi
    silk["F"].append(circle(px, py, 3.0, 32).difference(circle(px, py, 2.7, 32)))
    silk_text("F", f"M{idx}", 1.3, px, py - 3.4)

    mics.append(dict(name=f"M{idx}", ref=ref, row=row, col=col, x=px, y=py,
                     sd=sd_k, lr="R" if is_right else "L", ch=2 * sd_k + (1 if is_right else 0)))


def r0402(ref, part, net_a, net_b, x, y, orient):
    """0402 direnc; (x,y) A pedinin merkezi, B pedi orient yonunde 1.02 mm otede."""
    if orient == "h":
        add_smd(ref, "1", net_a, x, y, 0.54, 0.64)
        add_smd(ref, "2", net_b, x + 1.02, y, 0.54, 0.64)
        comps.append(dict(ref=ref, part=part, x=x + 0.51, y=y, rot=0, side="B"))
    else:   # dikey, B pedi yukarida (-y)
        add_smd(ref, "1", net_a, x, y, 0.64, 0.54)
        add_smd(ref, "2", net_b, x, y - 1.02, 0.64, 0.54)
        comps.append(dict(ref=ref, part=part, x=x, y=y - 0.51, rot=90, side="B"))


def build():
    # ---- mikrofonlar: her satirda dis sutun = sol kanal (LR=GND), ic sutun = sag ----
    sd_of = {(r, s): k for k, (r, s, _) in enumerate(SD_MAP)}
    for row in range(4):
        for col in range(4):
            side = "L" if col < 2 else "R"
            place_mic(row, col, sd_of[(row, side)], is_right=(col in (1, 2)))

    # ---- on yuz yatay hatlar ----
    for row in range(4):
        oy = GRID[row] - PORT_DY
        for net, dy, w in (("+3V3", Y_VDD, W_PWR), ("BCLK", Y_BCLK, W_SIG), ("WS", Y_WS, W_SIG)):
            xs = [v["x"] for v in vias if v["net"] == net and abs(v["y"] - (oy + dy)) < 1e-6]
            xs.append(TRUNK_X[net])
            add_track(net, "F", [(min(xs), oy + dy), (max(xs), oy + dy)], w)
            add_via(net, TRUNK_X[net], oy + dy)

    # ---- arka yuz dikey ana hatlar ----
    oy0, oy3 = GRID[0] - PORT_DY, GRID[3] - PORT_DY
    add_track("+3V3", "B", [(TRUNK_X["+3V3"], oy0 + Y_VDD), (TRUNK_X["+3V3"], oy3 + Y_VDD)], W_PWR)
    add_track("BCLK", "B", [(TRUNK_X["BCLK"], oy0 + Y_BCLK), (TRUNK_X["BCLK"], oy3 + Y_BCLK)])
    add_track("WS", "B", [(TRUNK_X["WS"], oy0 + Y_WS), (TRUNK_X["WS"], oy3 + Y_WS)])

    # ---- DevKitC soketleri ----
    j1 = {1: "+3V3", 2: "+3V3", PIN_WS: "WS_MCU", PIN_BCLK: "BCLK_MCU", 22: "GND"}
    for k, (_, _, pin) in enumerate(SD_MAP):
        j1[pin] = f"SD{k}"
    for n in range(1, HDR_N + 1):
        add_th("J1", str(n), j1.get(n), hdr_x(n), J1_Y)
        gnd = "GND" if n in (1, 21, 22) else None
        add_th("J2", str(n), gnd, hdr_x(n), J2_Y)
        add_th("J2B", str(n), gnd, hdr_x(n), J2B_Y)

    # 3V3: iki pin + ana hat + 10 uF
    add_track("+3V3", "B", [(hdr_x(1), J1_Y), (hdr_x(1), -14.6), (hdr_x(2), -14.6), (hdr_x(2), J1_Y)], 0.4)
    add_smd("C17", "1", "+3V3", -25.40, -30.0, 1.0, 1.45)
    add_smd("C17", "2", "GND", -23.50, -30.0, 1.0, 1.45)
    comps.append(dict(ref="C17", part="C10U", x=-24.45, y=-30.0, rot=0, side="B"))
    add_via("GND", -22.3, -30.0)
    add_track("GND", "B", [(-23.5, -30.0), (-22.3, -30.0)], 0.4)

    # BCLK / WS seri direncleri (kaynak sonlandirma)
    for ref, pin, mcu, net in (("R1", PIN_BCLK, "BCLK_MCU", "BCLK"), ("R2", PIN_WS, "WS_MCU", "WS")):
        x = hdr_x(pin)
        r0402(ref, "R47", mcu, net, x, -14.44, "v")
        add_track(mcu, "B", [(x, J1_Y), (x, -14.44)])
        add_track(net, "B", [(x, -15.46), (TRUNK_X[net], -15.46)])

    # ---- SD hatlari: F.Cu'da cift boyunca yatay, B.Cu'da soket pinine dikey ----
    rn = 3
    for k, (row, side, pin) in enumerate(SD_MAP):
        net = f"SD{k}"
        y = GRID[row] - PORT_DY + Y_SD
        xp = hdr_x(pin)
        below = row >= 2
        xv = xp + 1.27 if below else xp      # alttan gelenler J2 pinlerinin arasindan gecer
        x_out = GRID[0] if side == "L" else GRID[3]
        add_track(net, "F", [(x_out, y), (xv, y)])
        add_via(net, xv, y)
        ref = f"R{rn}"
        rn += 1
        if below:
            add_track(net, "B", [(xv, y), (xv, 8.2), (xp, 6.93), (xp, J1_Y)])
            ry = 0.0
            r0402(ref, "R100K", net, "GND", xp, ry, "h")
            add_track("GND", "B", [(xp + 1.02, ry), (xp + 1.27, ry + 1.1)])
            add_via("GND", xp + 1.27, ry + 1.1)
        else:
            add_track(net, "B", [(xv, y), (xp, J1_Y)])
            ry = -30.0 if row == 0 else -14.6
            r0402(ref, "R100K", net, "GND", xp, ry, "h")
            add_track("GND", "B", [(xp + 1.02, ry), (xp + 1.95, ry)])
            add_via("GND", xp + 1.95, ry)

    # ---- montaj delikleri, fiducial'lar ----
    for sx in (-1, 1):
        for sy in (-1, 1):
            npth.append((sx * MOUNT, sy * MOUNT, 3.2))
            keepouts.append(circle(sx * MOUNT, sy * MOUNT, 7.0))
            for s in "FB":
                mask_extra[s].append(circle(sx * MOUNT, sy * MOUNT, 3.4))
    for i, (fx, fy) in enumerate([(-60, -70), (60, -70), (-60, 70)]):
        g = circle(fx, fy, 1.0)
        pads.append(dict(ref=f"FID{i+1}", num="1", net=f"FID{i+1}", layers="B", geom=g,
                         mask=circle(fx, fy, 2.0), paste=[], flash=("C", fx, fy, 1.0)))
        keepouts.append(circle(fx, fy, 2.4))

    # ---- serigrafi ----
    silk_text("F", "DRONE4x4  16-MIC ACOUSTIC ARRAY  v1.0", 2.2, 0, -69.5)
    silk_text("F", "FRONT - SOUND SIDE   pitch 40 mm   ICS-43434 x16", 1.6, 0, 70.0)
    silk_line("F", [(36, 6), (48, 6)], 0.3)
    silk_line("F", [(46.5, 5), (48, 6), (46.5, 7)], 0.3)
    silk_line("F", [(36, 6), (36, -6)], 0.3)
    silk_line("F", [(35, -4.5), (36, -6), (37, -4.5)], 0.3)
    silk_text("F", "X", 1.8, 50.5, 6)
    silk_text("F", "Y", 1.8, 36, -8.5)

    silk_text("B", "ESP32-S3-DevKitC-1", 1.8, 14.5, 3.0)
    silk_text("B", "J1", 1.2, 20.5, -9.6)
    silk_text("B", "1", 1.2, hdr_x(1) - 2.2, J1_Y)
    silk_text("B", "ANT", 1.4, -33.0, 0.0, rot=90)
    silk_text("B", "USB", 1.4, 33.0, 0.0, rot=90)
    silk_text("B", "ORIG 22.86", 1.0, 34.6, J2B_Y - 0.3)
    silk_text("B", "CLONE 25.40", 1.0, 35.0, J2_Y + 0.6)
    silk_text("B", "3V3", 1.0, -29.6, J1_Y - 2.2)
    silk_text("B", "GND", 1.0, 29.8, J1_Y - 2.2)
    silk_text("B", "DRONE4x4 v1.0  BACK - COMPONENT SIDE", 1.8, 0, 44.0)
    silk_text("B", "BCLK=IO10 WS=IO9  SD0-7=IO6,7,15,16,17,18,8,11", 1.2, 0, 48.0)


# ----------------------------------------------------------------------------
# GND dolgu, dikis via'lari, DRC
# ----------------------------------------------------------------------------
def board_outline():
    h = BOARD / 2 - CORNER_R
    return box(-h, -h, h, h).buffer(CORNER_R, resolution=16)


def on_layer(layer):
    """Katmandaki bakir ogeler: (net, geom, aciklama)."""
    items = []
    for p in pads:
        if layer in p["layers"]:
            items.append((p["net"], p["geom"], f'{p["ref"]}.{p["num"]}'))
    for t in tracks:
        if t["layer"] == layer:
            items.append((t["net"], t["geom"], f'track {t["net"]} {t["pts"][0]}'))
    for v in vias:
        items.append((v["net"], v["geom"], f'via {v["net"]} ({v["x"]:.2f},{v["y"]:.2f})'))
    return items


def pour_base(layer):
    area = board_outline().buffer(-EDGE_CLR)
    blockers = [g.buffer(POUR_CLR, resolution=8) for net, g, _ in on_layer(layer) if net != "GND"]
    blockers += [circle(x, y, d + 0.8) for x, y, d in npth]
    blockers += keepouts
    p = area.difference(unary_union(blockers))
    return p.buffer(-0.13, resolution=4).buffer(0.13, resolution=4)     # ince serit temizligi


def polys_of(g):
    if g.is_empty:
        return []
    if isinstance(g, Polygon):
        return [g]
    return [q for q in getattr(g, "geoms", []) if isinstance(q, Polygon) and q.area > 1e-6]


def make_pours():
    base = {L: pour_base(L) for L in "FB"}

    # dikis via'lari: her iki dolgunun da icinde kalan 10 mm izgara noktalari
    holes = [Point(x, y) for x, y, _ in pth + npth]
    n = 0
    for ix in range(-7, 8):
        for iy in range(-7, 8):
            x, y = ix * 10.0 + 5.0, iy * 10.0 + 5.0
            if abs(x) > 70 or abs(y) > 70:
                continue
            c = circle(x, y, VIA_D + 0.8)
            if all(base[L].contains(c) for L in "FB") and min(h.distance(Point(x, y)) for h in holes) > 1.5:
                add_via("GND", x, y)
                n += 1

    pours = {}
    for L in "FB":
        p = base[L]
        # delikli GND pedleri icin isi kopruleri (elle lehimlemeyi kolaylastirir)
        for pad in pads:
            if pad.get("th") and pad["net"] == "GND":
                c = pad["geom"].centroid
                gap = circle(c.x, c.y, HDR_PAD + 0.9)
                spokes = box(c.x - 1.6, c.y - 0.25, c.x + 1.6, c.y + 0.25).union(
                    box(c.x - 0.25, c.y - 1.6, c.x + 0.25, c.y + 1.6))
                p = p.difference(gap).union(spokes.intersection(base[L]))
        pours[L] = polys_of(p)
    return pours, n


class UF:
    def __init__(self, n):
        self.p = list(range(n))

    def find(self, a):
        while self.p[a] != a:
            self.p[a] = self.p[self.p[a]]
            a = self.p[a]
        return a

    def union(self, a, b):
        self.p[self.find(a)] = self.find(b)


def all_items(pours):
    """(net, geom, katmanlar, aciklama) - via ve delikli pedler iki katmanda tek oge."""
    items = []
    for p in pads:
        items.append((p["net"], p["geom"], p["layers"], f'{p["ref"]}.{p["num"]}'))
    for t in tracks:
        items.append((t["net"], t["geom"], t["layer"], f'{t["layer"]} yol {t["net"]} {t["pts"][0]}->{t["pts"][-1]}'))
    for v in vias:
        items.append((v["net"], v["geom"], "FB", f'via {v["net"]} ({v["x"]:.2f},{v["y"]:.2f})'))
    for L in "FB":
        for i, g in enumerate(pours[L]):
            items.append(("GND", g, L, f"{L} dolgu #{i}"))
    return items


def prune_pours(pours):
    """GND agina bagli olmayan dolgu adalarini at (olu bakir)."""
    while True:
        items = all_items(pours)
        gnd = [i for i, it in enumerate(items) if it[0] == "GND"]
        uf = UF(len(items))
        for L in "FB":
            idx = [i for i in gnd if L in items[i][2]]
            tree = STRtree([items[i][1] for i in idx])
            for a, i in enumerate(idx):
                for b in tree.query(items[i][1]):
                    if b > a and items[i][1].intersects(items[idx[b]][1]):
                        uf.union(i, idx[b])
        # ana bilesen: J1-22 GND pinini iceren
        root = next(uf.find(i) for i in gnd if items[i][3] == "J1.22")
        dead = {(it[2], it[1].wkb) for i, it in enumerate(items)
                if it[0] == "GND" and "dolgu" in it[3] and uf.find(i) != root}
        if not dead:
            return
        for L in "FB":
            pours[L] = [g for g in pours[L] if (L, g.wkb) not in dead]


def drc(pours):
    errors = []
    items = all_items(pours)
    outline = board_outline()
    inner = outline.buffer(-0.3)

    # 1) farkli netler arasi aciklik + kisa devre
    for L in "FB":
        idx = [i for i, it in enumerate(items) if L in it[2]]
        geoms = [items[i][1] for i in idx]
        tree = STRtree(geoms)
        for a, i in enumerate(idx):
            for b in tree.query(geoms[a].buffer(CLR)):
                if b <= a:
                    continue
                j = idx[b]
                if items[i][0] == items[j][0]:
                    continue
                d = geoms[a].distance(geoms[b])
                if d < CLR - 1e-6:
                    errors.append(f"[{L}] aciklik {d:.3f} mm: {items[i][3]} ({items[i][0]}) <-> {items[j][3]} ({items[j][0]})")
        for i in idx:
            if not inner.contains(items[i][1]):
                errors.append(f"[{L}] kart kenarina yakin: {items[i][3]}")

    # 2) baglanti: her net tek parca olmali
    uf = UF(len(items))
    for L in "FB":
        idx = [i for i, it in enumerate(items) if L in it[2]]
        geoms = [items[i][1] for i in idx]
        tree = STRtree(geoms)
        for a, i in enumerate(idx):
            for b in tree.query(geoms[a]):
                j = idx[b]
                if b > a and items[i][0] == items[j][0] and geoms[a].intersects(geoms[b]):
                    uf.union(i, j)
    nets = {}
    for i, it in enumerate(items):
        nets.setdefault(it[0], set()).add(uf.find(i))
    for net, roots in sorted(nets.items()):
        if len(roots) > 1 and not net.startswith(("NC", "FID")):
            parts = {}
            for i, it in enumerate(items):
                if it[0] == net:
                    parts.setdefault(uf.find(i), []).append(it[3])
            small = sorted(parts.values(), key=len)[:-1]
            errors.append(f"net {net} {len(roots)} parcaya bolunmus; kopuk: {[p[:3] for p in small][:4]}")

    # 3) delikler: delik-delik ve delik-yabanci bakir
    hs = [(x, y, d, "pth") for x, y, d in pth] + [(x, y, d, "npth") for x, y, d in npth]
    for a in range(len(hs)):
        for b in range(a + 1, len(hs)):
            d = math.hypot(hs[a][0] - hs[b][0], hs[a][1] - hs[b][1]) - (hs[a][2] + hs[b][2]) / 2
            if d < 0.25:
                errors.append(f"delikler cok yakin ({d:.2f} mm): {hs[a]} {hs[b]}")
    for x, y, d in npth:
        hole = circle(x, y, d)
        for L in "FB":
            for net, g, lay, desc in items:
                if L in lay and "halka" not in desc and g.distance(hole) < 0.2 and not (net == "GND" and d < 1):
                    errors.append(f"[{L}] NPTH ({x},{y}) bakira yakin: {desc}")
    return errors, nets


# ----------------------------------------------------------------------------
# Gerber / Excellon yazici
# ----------------------------------------------------------------------------
def gx(x):
    return int(round((x + BOARD / 2) * 1e6))


def gy(y):
    return int(round((BOARD / 2 - y) * 1e6))


def dehole(poly):
    """Delikli cokgeni deliksiz parcalara boler (Gerber bolgeleri delik tasiyamaz)."""
    out, stack = [], [poly]
    while stack:
        p = stack.pop()
        if not p.interiors:
            out.append(p)
            continue
        cx = p.interiors[0].centroid.x
        x0, y0, x1, y1 = p.bounds
        for half in (box(x0 - 1, y0 - 1, cx, y1 + 1), box(cx, y0 - 1, x1 + 1, y1 + 1)):
            stack.extend(polys_of(p.intersection(half)))
    return out


class Gerber:
    def __init__(self, function, extra=()):
        self.head = ["%TF.GenerationSoftware,Drone4x4,gen_pcb.py,1.0*%",
                     f"%TF.FileFunction,{function}*%", *extra,
                     "%FSLAX46Y46*%", "%MOMM*%", "%LPD*%", "G01*"]
        self.aps, self.body, self.cur = {}, [], None

    def _ap(self, key):
        if key not in self.aps:
            self.aps[key] = 10 + len(self.aps)
        d = self.aps[key]
        if d != self.cur:
            self.body.append(f"D{d}*")
            self.cur = d

    def flash(self, f):
        if f[0] == "C":
            self._ap(("C", round(f[3], 4)))
        else:
            self._ap(("R", round(f[3], 4), round(f[4], 4)))
        self.body.append(f"X{gx(f[1])}Y{gy(f[2])}D03*")

    def draw(self, pts, w):
        self._ap(("C", round(w, 4)))
        self.body.append(f"X{gx(pts[0][0])}Y{gy(pts[0][1])}D02*")
        for x, y in pts[1:]:
            self.body.append(f"X{gx(x)}Y{gy(y)}D01*")

    def region(self, geom):
        for poly in polys_of(geom):
            for piece in dehole(poly):
                piece = piece.buffer(0.001, join_style=2).simplify(0.002)
                for q in polys_of(piece):
                    c = list(q.exterior.coords)
                    self.body.append("G36*")
                    self.body.append(f"X{gx(c[0][0])}Y{gy(c[0][1])}D02*")
                    self.body += [f"X{gx(x)}Y{gy(y)}D01*" for x, y in c[1:]]
                    self.body.append("G37*")

    def write(self, path):
        defs = []
        for key, d in self.aps.items():
            if key[0] == "C":
                defs.append(f"%ADD{d}C,{key[1]:.4f}*%")
            else:
                defs.append(f"%ADD{d}R,{key[1]:.4f}X{key[2]:.4f}*%")
        with open(path, "w") as f:
            f.write("\n".join(self.head + defs + self.body + ["M02*"]) + "\n")


def write_gerbers(pours):
    files = []

    def save(g, ext):
        path = os.path.join(OUT, f"{NAME}{ext}")
        g.write(path)
        files.append(path)

    for L, ext, fn in (("F", "-F_Cu.gtl", "Copper,L1,Top"), ("B", "-B_Cu.gbl", "Copper,L2,Bot")):
        g = Gerber(fn, ["%TF.FilePolarity,Positive*%"])
        for p in pours[L]:
            g.region(p)
        for t in tracks:
            if t["layer"] == L:
                g.draw(t["pts"], t["w"])
        for p in pads:
            if L in p["layers"]:
                g.flash(p["flash"]) if p["flash"] else g.region(p["geom"])
        for v in vias:
            g.flash(("C", v["x"], v["y"], VIA_D))
        save(g, ext)

    for L, ext, fn in (("F", "-F_Mask.gts", "Soldermask,Top"), ("B", "-B_Mask.gbs", "Soldermask,Bot")):
        g = Gerber(fn, ["%TF.FilePolarity,Negative*%"])
        for p in pads:
            if L in p["layers"]:
                g.region(p["mask"])
        for m in mask_extra[L]:
            g.region(m)
        save(g, ext)

    for L, ext, fn in (("F", "-F_Paste.gtp", "Paste,Top"), ("B", "-B_Paste.gbp", "Paste,Bot")):
        g = Gerber(fn, ["%TF.FilePolarity,Positive*%"])
        for p in pads:
            if L in p["layers"] and L == "B":
                for q in p["paste"]:
                    g.region(q)
        save(g, ext)

    for L, ext, fn in (("F", "-F_SilkS.gto", "Legend,Top"), ("B", "-B_SilkS.gbo", "Legend,Bot")):
        g = Gerber(fn, ["%TF.FilePolarity,Positive*%"])
        openings = unary_union([p["mask"] for p in pads if L in p["layers"]] + mask_extra[L]).buffer(0.1)
        for s in silk[L]:
            g.region(s.difference(openings))
        save(g, ext)

    g = Gerber("Profile,NP")
    g.draw(list(board_outline().exterior.coords), 0.1)
    save(g, "-Edge_Cuts.gm1")

    for kind, holes, ext in (("PTH", pth, "-PTH.drl"), ("NPTH", npth, "-NPTH.drl")):
        sizes = sorted({d for _, _, d in holes})
        lines = ["M48", f"; Drone4x4 {kind} delikleri", "FMAT,2", "METRIC,TZ"]
        lines += [f"T{i+1}C{d:.3f}" for i, d in enumerate(sizes)]
        lines += ["%", "G90", "G05"]
        for i, d in enumerate(sizes):
            lines.append(f"T{i+1}")
            lines += [f"X{x + BOARD/2:.3f}Y{BOARD/2 - y:.3f}" for x, y, dd in holes if dd == d]
        lines += ["T0", "M30"]
        path = os.path.join(OUT, f"{NAME}{ext}")
        with open(path, "w") as f:
            f.write("\n".join(lines) + "\n")
        files.append(path)

    zpath = os.path.join(OUT, f"{NAME}_gerber.zip")
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for p in files:
            z.write(p, os.path.basename(p))
    return files, zpath


# ----------------------------------------------------------------------------
# BOM, Pick&Place, geometri, onizleme
# ----------------------------------------------------------------------------
def natural(ref):
    head = ref.rstrip("0123456789")
    return head, int(ref[len(head):] or 0)


def write_bom_cpl():
    groups = {}
    for c in comps:
        groups.setdefault(c["part"], []).append(c["ref"])
    rows = []
    for part, refs in groups.items():
        p = PARTS[part]
        refs = sorted(refs, key=natural)
        rows.append([",".join(refs), p["value"], p["desc"], p["footprint"], len(refs), p["lcsc"], "SMD - dizilecek"])
    rows.append(["J1,J2", "1x22 disi header 2.54mm", "ESP32-S3-DevKitC-1 soketi (J2 yerine J2B: orijinal kart)",
                 "PinSocket_1x22_P2.54mm", 2, "", "THT - elle lehimlenecek, dizgiye dahil degil"])
    head = ["Designator", "Value", "Description", "Footprint", "Quantity", "LCSC Part #", "Note"]
    with open(os.path.join(OUT, f"{NAME}_BOM.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    try:
        import openpyxl
        wb = openpyxl.Workbook()
        ws = wb.active
        ws.title = "BOM"
        ws.append(head)
        for r in rows:
            ws.append(r)
        wb.save(os.path.join(OUT, f"{NAME}_BOM.xlsx"))
    except ImportError:
        pass

    with open(os.path.join(OUT, f"{NAME}_PickAndPlace.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation", "Footprint", "Value"])
        for c in sorted(comps, key=lambda c: natural(c["ref"])):
            p = PARTS[c["part"]]
            w.writerow([c["ref"], f'{c["x"] + BOARD/2:.3f}mm', f'{BOARD/2 - c["y"]:.3f}mm',
                        "Bottom", c["rot"], p["footprint"], p["value"]])
    return rows


def write_geometry():
    """Host yazilimi icin dizi geometrisi. Dizi ekseni: on yuze bakarken x saga,
    y yukari, z karttan disari (sesin geldigi yon)."""
    ch = sorted(mics, key=lambda m: m["ch"])
    data = {
        "name": "Drone4x4 v1.0",
        "fs": 16000,
        "pitch_m": PITCH / 1000,
        "frame": "on yuze bakista x saga, y yukari, z karttan disari (bakis yonu); birim metre",
        "channels": [dict(ch=m["ch"], mic=m["name"], ref=m["ref"], sd=m["sd"], lr=m["lr"],
                          x=round(m["x"] / 1000, 5), y=round(-m["y"] / 1000, 5), z=0.0) for m in ch],
        "sd_gpio": [dict(sd=k, j1_pin=pin, gpio=int(J1_NAMES[pin - 1][2:])) for k, (_, _, pin) in enumerate(SD_MAP)],
        "bclk_gpio": int(J1_NAMES[PIN_BCLK - 1][2:]),
        "ws_gpio": int(J1_NAMES[PIN_WS - 1][2:]),
    }
    path = os.path.join(HERE, "array_geometry.json")
    with open(path, "w") as f:
        json.dump(data, f, indent=1)
    return data


def write_netlist(nets):
    table = {}
    for p in pads:
        if not p["net"].startswith(("NC", "FID")):
            table.setdefault(p["net"], []).append(f'{p["ref"]}.{p["num"]}')
    with open(os.path.join(HERE, "netlist.json"), "w") as f:
        json.dump({k: sorted(v, key=lambda s: (natural(s.split(".")[0]), s)) for k, v in sorted(table.items())}, f, indent=1)
    return table


def preview(pours):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import PathPatch
    from matplotlib.path import Path

    def patch(geom, **kw):
        out = []
        for poly in polys_of(geom):
            verts, codes = [], []
            for ring in [poly.exterior, *poly.interiors]:
                c = list(ring.coords)
                verts += c
                codes += [Path.MOVETO] + [Path.LINETO] * (len(c) - 2) + [Path.CLOSEPOLY]
            out.append(PathPatch(Path(verts, codes), **kw))
        return out

    def draw(ax, L, mirror):
        ax.add_patch(patch(board_outline(), fc="#0b3d1e", ec="k", lw=0.5)[0])
        col = "#c8a046" if L == "F" else "#4a90d9"
        for g in pours[L]:
            for p in patch(g, fc=col, ec="none", alpha=0.35):
                ax.add_patch(p)
        for net, g, _ in on_layer(L):
            for p in patch(g, fc=col, ec="none"):
                ax.add_patch(p)
        for s in silk[L]:
            for p in patch(s, fc="white", ec="none"):
                ax.add_patch(p)
        for x, y, d in pth + npth:
            ax.add_patch(plt.Circle((x, y), d / 2, fc="k", ec="none"))
        ax.set_xlim((76, -76) if mirror else (-76, 76))
        ax.set_ylim(76, -76)
        ax.set_aspect("equal")
        ax.axis("off")

    fig, axs = plt.subplots(1, 2, figsize=(24, 12))
    draw(axs[0], "F", False)
    axs[0].set_title("ON YUZ (F.Cu) - ses bu yuzden girer", fontsize=14)
    draw(axs[1], "B", True)
    axs[1].set_title("ARKA YUZ (B.Cu) - arkadan bakis, tum parcalar burada", fontsize=14)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "pcb_preview.png"), dpi=200)

    # mikrofon hucresi yakin plan (arkadan bakis)
    fig, ax = plt.subplots(figsize=(10, 8))
    draw(ax, "B", True)
    ax.set_xlim(-12, -28)
    ax.set_ylim(-14, -24)
    ax.axis("on")
    ax.set_title("U6 (sag kanal, LR=3V3) hucresi - arkadan bakis, mm")
    fig.savefig(os.path.join(HERE, "pcb_cell_detail.png"), dpi=200)
    plt.close("all")


def main():
    os.makedirs(OUT, exist_ok=True)
    build()
    pours, n_stitch = make_pours()
    prune_pours(pours)
    errors, nets = drc(pours)
    files, zpath = write_gerbers(pours)
    rows = write_bom_cpl()
    write_geometry()
    table = write_netlist(nets)
    preview(pours)

    print(f"Kart: {BOARD:.0f} x {BOARD:.0f} mm, 2 kat")
    print(f"Parca: {len(comps)} SMD (arka yuz) | ped: {len(pads)} | yol: {len(tracks)} | "
          f"via: {len(vias)} ({n_stitch} GND dikis) | delik: {len(pth)} PTH + {len(npth)} NPTH")
    print(f"GND dolgu: on {sum(g.area for g in pours['F'])/100:.0f} cm2 ({len(pours['F'])} parca), "
          f"arka {sum(g.area for g in pours['B'])/100:.0f} cm2 ({len(pours['B'])} parca)")
    print("Netler:", ", ".join(f"{k}({len(v)})" for k, v in sorted(table.items())))
    print(f"Gerber zip: {zpath} ({os.path.getsize(zpath)/1024:.0f} kB)")
    if errors:
        print(f"\nDRC: {len(errors)} HATA")
        for e in errors[:60]:
            print("  ", e)
        sys.exit(1)
    print("DRC: temiz (aciklik >= %.2f mm, tum netler bagli, kisa devre yok)" % CLR)


if __name__ == "__main__":
    main()
