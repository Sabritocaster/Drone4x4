#!/usr/bin/env python3
"""Drone4x4 - INMP441 tasiyici kart, TEK YUZLU surum (yerel baskici / toner transfer icin).

Kaplamali delik (via) yok, tek bakir yuz (ARKA), kalin yollar (>= 0.6 mm) ve genis bosluklar
(>= 0.5 mm). Mikrofon konumlari ve kanallar 2 katli kartla ayni (array_geometry.json degismez);
ESP32 pinleri yonlendirici tarafindan secilir ve firmware/src/board_1s.h'a yazilir
(firmware -DD4_BOARD_1S ile derlenir).

    python3 hardware/gen_pcb_inmp441_1s.py        # hardware/production_inmp441_1s/ altina yazar

Tasarim fikri (koprü sayisini azaltmak icin):
  * WS ve BCLK, 16 modulun WS/SCK pinlerinden sirayla gecen iki paralel hat ("yilan") olarak
    cizilir. Modul yonleri, L/R pinleri yilanin icinde ikiser ikiser ayni cebe dusecek sekilde
    secildi; her cep tek bir ON YUZ koprusuyle GND'ye veya 3V3'e baglanir (7 kopru).
  * Yilanin iki yaninda birer GND hatti gider; her modulun GND pini bunlara kisa yolla baglanir.
  * 3V3 bakir dolgudur (bos alanin tamami). SD/WS/BCLK hatlari izgara yonlendiriciyle cizilir;
    yonlendirici gerektiginde on yuz koprusu kullanir. D4_* ortam degiskenleri yalnizca
    parametre taramasi icindir; varsayilanlar en az kopru veren ayarlardir.
  * ESP32 soketi arka (bakir) yuzde kalir: dişi header 1-2 mm havada tutulup bakir yuzden
    lehimlenir; bunun icin header pedleri soketin disina tasan oval pedlerdir.

Koordinatlar gen_pcb.py ile ayni: ON yuze bakarken x saga, y asagi, orijin kart merkezi, mm.
"""
import csv
import heapq
import json
import math
import os
import sys
import zipfile

import numpy as np
import shapely
from shapely import affinity
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box
from shapely.ops import substring, unary_union

import gen_pcb as g

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("D4_OUT", os.path.join(HERE, "production_inmp441_1s"))
NAME = "drone4x4_inmp441_1s"

# ----------------------------------------------------------------------------
# Kurallar (elde/toner transferle basilabilir)
# ----------------------------------------------------------------------------
BOARD = 150.0
EDGE_CLR = 0.8
W_SIG = 0.6              # sinyal yolu
W_GND = 0.8              # GND yolu
W_RAIL = 0.6             # WS/BCLK yilan hatlari
CLR = 0.5                # farkli netler arasi en az bosluk (DRC)
POUR_CLR = 0.6           # 3V3 dolgunun diger netlere boslugu
POUR_MIN = 0.5           # dolgunun en ince yeri
SEP = 1.7                # yilan <-> diger yollar (arasindan dolgu gecebilsin)
PAD_MOD, DRILL = 2.0, 1.0
PAD_TH = 2.2             # direnc / kopru pedi
MOUNT, MOUNT_D, MOUNT_KEEP = 69.0, 3.2, 2.7
RAIL_OFF = 2.0           # yilan merkez cizgisi -> W/B hatti
G_OFF = 3.7              # yilan merkez cizgisi -> GND hatlari (iki yanda)
JMP_LEN = 7.62
POUR = os.environ.get("D4_POUR", "+3V3")          # dolgu neti; digeri yol olarak cizilir
TREE = "GND" if POUR == "+3V3" else "+3V3"

GRID = [-60.0, -20.0, 20.0, 60.0]
A, P = 3.81, 2.54
SD_MAP = [(0, "L"), (1, "L"), (2, "L"), (3, "L"), (3, "R"), (2, "R"), (1, "R"), (0, "R")]
J1_Y, J2_Y, HDR_X0 = 8.50, 33.90, -26.67
SD_PIN = [6, 7, 8, 9, 10, 11, 12, 17]
PIN_WS, PIN_BCLK = 15, 16
# Bu kartta SD/WS/BCLK icin pinler yonlendirici tarafindan serbest GPIO'lardan secilir
# (firmware GPIO matrisi kullandigindan her giris pini olur; secim config.h'a yazilir).
J1_GPIO = {4: 4, 5: 5, 6: 6, 7: 7, 8: 15, 9: 16, 10: 17, 11: 18, 12: 8,
           15: 9, 16: 10, 17: 11, 18: 12, 19: 13, 20: 14}
J2_GPIO = {4: 1, 5: 2, 6: 42, 7: 41, 8: 40, 9: 39}
J2_HOLES = (4, 5, 6, 7, 8, 9, 21, 22)          # J2 iki parca header: 4-9 ve 21-22 (21/22 = GND)

# Yilan: modullerin WS/BCLK hattindaki sirasi (satir, sutun) ve her modulun L-pin sirasinin
# yilan yonundeki dogrultusu. Cift sirali moduller "geri" (L/R arkada), tekler "ileri".
ORDER = [(2, 1), (3, 0), (2, 0), (1, 0), (0, 0), (1, 1), (0, 1), (0, 2),
         (1, 2), (0, 3), (1, 3), (2, 3), (3, 3), (2, 2), (3, 2), (3, 1)]
HEAD = ["S", "W", "N", "N", "E", "N", "E", "E", "S", "E", "S", "S", "S", "S", "S", "W"]
# moduller arasi yilan ara noktalari (modul i'nin pin sirasindan sonra)
WP = {
    0: [(-23.81, 26.0), (-50.0, 63.81)],
    1: [(-66.5, 63.81), (-66.5, 34.0), (-56.19, 27.0)],
    2: [(-56.19, 10.0), (-63.81, 3.0)],
    3: [(-63.81, -46.0), (-67.5, -50.0), (-67.5, -56.19)],
    4: [(-40.0, -56.19), (-40.0, -8.0), (-23.81, -8.0)],
    5: [(-23.81, -44.0), (-30.0, -48.0), (-30.0, -56.19)],
    6: [(-5.0, -56.19), (5.0, -63.81)],
    7: [(28.0, -63.81), (28.0, -42.0), (16.19, -36.0)],
    8: [(16.19, -11.0), (40.0, -11.0), (40.0, -63.81)],
    9: [(66.5, -63.81), (66.5, -36.0), (56.19, -29.0)],
    10: [(56.19, -9.0), (63.81, -2.0)],
    11: [(63.81, 34.0), (56.19, 41.0)],
    12: [(56.19, 66.5), (40.0, 66.5), (40.0, 14.5), (23.81, 14.5)],
    13: [(23.81, 27.0), (16.19, 34.0)],
    14: [(16.19, 66.5), (-5.0, 66.5), (-10.0, 63.81)],
}
HV = {"N": (0, -1), "S": (0, 1), "E": (1, 0), "W": (-1, 0)}

# ----------------------------------------------------------------------------
# Model
# ----------------------------------------------------------------------------
pads = []       # dict(ref, num, net, x, y, geom, drill, shape)
tracks = []     # dict(net, pts, w, geom, kind)
jumpers = []    # dict(ref, net, a, b)
holes = []      # (x, y, d) bakirsiz delikler (header'in kullanilmayan pinleri)
npth = []       # montaj delikleri
front_keep = [] # on yuzde kopru/direnc konulamayacak alanlar (modul govdeleri)
silk_f = []     # montaj cizimi icin (bakira basilmaz)
mods = []
notes = []


def circle(x, y, d, res=24):
    return Point(x, y).buffer(d / 2.0, resolution=res)


def oval(x, y, w, h):
    if h >= w:
        return LineString([(x, y - (h - w) / 2), (x, y + (h - w) / 2)]).buffer(w / 2, resolution=12)
    return LineString([(x - (w - h) / 2, y), (x + (w - h) / 2, y)]).buffer(h / 2, resolution=12)


def add_pad(ref, num, net, x, y, d=PAD_MOD, drill=DRILL, geom=None):
    if net is None:
        net = f"NC_{ref}_{num}"
    pads.append(dict(ref=ref, num=str(num), net=net, x=x, y=y, drill=drill,
                     geom=geom if geom is not None else circle(x, y, d), d=d))
    return pads[-1]


def add_track(net, pts, w, kind="yol"):
    pts = [(float(a), float(b)) for a, b in pts]
    tracks.append(dict(net=net, pts=pts, w=w, kind=kind,
                       geom=LineString(pts).buffer(w / 2, resolution=8, cap_style=1)))


_jid = [0]


def add_jumper(net, a, b, ref=None):
    _jid[0] += 1
    ref = ref or f"K{_jid[0]}"
    jumpers.append(dict(ref=ref, net=net, a=a, b=b))
    add_pad(ref, "1", net, *a, d=PAD_TH)
    add_pad(ref, "2", net, *b, d=PAD_TH)
    return ref


def hdr_x(n):
    return HDR_X0 + 2.54 * (n - 1)


def left(h):
    return (h[1], -h[0])


def right(h):
    return (-h[1], h[0])


# ----------------------------------------------------------------------------
# Yerlesim
# ----------------------------------------------------------------------------
def place_modules():
    for i, ((r, c), hn) in enumerate(zip(ORDER, HEAD)):
        h = HV[hn]
        back = i % 2 == 0
        n = left(h) if back else right(h)
        cx, cy = GRID[c], GRID[r]
        L = (cx - A * n[0], cy - A * n[1])
        R = (cx + A * n[0], cy + A * n[1])
        rear = lambda p: (p[0] - P * h[0], p[1] - P * h[1])
        front = lambda p: (p[0] + P * h[0], p[1] + P * h[1])
        lr_end, sck_end = (rear, front) if back else (front, rear)
        side = "L" if c < 2 else "R"
        sd = next(k for k, (rr, ss) in enumerate(SD_MAP) if rr == r and ss == side)
        is_right = c in (1, 2)
        idx = r * 4 + c + 1
        ref = f"M{idx}"
        nets = {"LR": "+3V3" if is_right else "GND", "WS": "WS", "SCK": "BCLK",
                "GND": "GND", "VDD": "+3V3", "SD": f"SD{sd}"}
        pos = {"LR": lr_end(L), "WS": L, "SCK": sck_end(L), "GND": lr_end(R), "VDD": R, "SD": sck_end(R)}
        num = {"LR": 1, "WS": 2, "SCK": 3, "GND": 4, "VDD": 5, "SD": 6}
        pp = {}
        for k in pos:
            pp[k] = add_pad(ref, num[k], nets[k], *pos[k])
            pp[k]["pin"] = k
        # ORIJINAL yonde (on yuzden) L sutunu solda, LR ustte: donme acisi
        ang = math.degrees(math.atan2(n[1], n[0]))          # R'nin yonu; orijinalde +x (0 derece)
        mods.append(dict(i=i, ref=ref, r=r, c=c, h=h, back=back, n=n, x=cx, y=cy, L=L, R=R,
                         pads=pp, sd=sd, lr="R" if is_right else "L", ch=2 * sd + (1 if is_right else 0),
                         rot=ang))
        # on yuzde sadece header plastik seritleri engel (modul govdesi 2.5 mm yukarida)
        for Sx, Sy in (L, R):
            front_keep.append(LineString([(Sx - P * h[0], Sy - P * h[1]), (Sx + P * h[0], Sy + P * h[1])])
                              .buffer(1.27 + 0.6, cap_style=3))


def place_headers():
    for n in range(1, 23):
        x = hdr_x(n)
        net = {1: "+3V3", 2: "+3V3", 22: "GND"}.get(n, "FREE" if n in J1_GPIO else None)
        if net is None:
            holes.append((x, J1_Y, DRILL))
        else:
            p = add_pad("J1", n, net, x, J1_Y, drill=DRILL, geom=oval(x, J1_Y - 0.95, 1.8, 3.8))
            p["gpio"] = J1_GPIO.get(n)
    for n in J2_HOLES:
        x = hdr_x(n)
        net = "GND" if n in (21, 22) else "FREE"
        p = add_pad("J2", n, net, x, J2_Y, drill=DRILL, geom=oval(x, J2_Y + 0.95, 1.8, 3.8))
        p["gpio"] = J2_GPIO.get(n)


# ----------------------------------------------------------------------------
# Yilan (WS / BCLK)
# ----------------------------------------------------------------------------
snake = {}


def build_snake():
    cl = []
    for m in mods:
        h, L = m["h"], m["L"]
        a = (L[0] - P * h[0], L[1] - P * h[1])
        b = (L[0] + P * h[0], L[1] + P * h[1])
        if m["i"] == 0:
            cl += [L, b]
        elif m["i"] == 15:
            cl += [a, L]
        else:
            cl += [a, b]
        cl += WP.get(m["i"], [])
    line = LineString(cl)
    assert line.is_simple, "yilan kendini kesiyor"
    # shapely offset: +d matematiksel sol = bizim (y asagi) sag -> B; -d -> W
    w_rail = line.offset_curve(-RAIL_OFF, join_style=2, mitre_limit=4.0)
    b_rail = line.offset_curve(RAIL_OFF, join_style=2, mitre_limit=4.0)
    for m in mods:
        for net, rail, key in (("WS", w_rail, "WS"), ("BCLK", b_rail, "SCK")):
            pd = m["pads"][key]
            d = rail.distance(Point(pd["x"], pd["y"]))
            assert abs(d - RAIL_OFF) < 0.05, (m["ref"], key, d)
            q = rail.interpolate(rail.project(Point(pd["x"], pd["y"])))
            add_track(net, [(pd["x"], pd["y"]), (q.x, q.y)], W_RAIL, "yilan")
    add_track("WS", list(w_rail.coords), W_RAIL, "yilan")
    add_track("BCLK", list(b_rail.coords), W_RAIL, "yilan")
    snake.update(line=line, w=w_rail, b=b_rail)

    # L/R ceplari: (1,2), (3,4), ... (13,14); cep icindeki iki L/R pedi merkez cizgisiyle birlesir
    for a in range(1, 15, 2):
        ma, mb = mods[a], mods[a + 1]
        pa, pb = ma["pads"]["LR"], mb["pads"]["LR"]
        net = pa["net"]
        assert net == pb["net"]
        s0, s1 = line.project(Point(pa["x"], pa["y"])), line.project(Point(pb["x"], pb["y"]))
        link = substring(line, s0, s1)
        add_track(net, list(link.coords), W_SIG, "cep")
        snake.setdefault("pockets", []).append(dict(a=a, net=net, link=link, refs=(ma["ref"], mb["ref"])))


def place_pocket_jumpers():
    """Her cebe bir kopru: ic ped merkez cizgisinde, dis ped 7.62 mm yanda (dolgu/GND tarafinda)."""
    hole_g = [circle(x, y, d) for x, y, d in holes]
    for pk in snake["pockets"]:
        if pk["net"] == "GND" and local_gnd_jumper(pk, hole_g):
            continue
        blockers = unary_union([p["geom"] for p in pads if p["net"] != pk["net"]] +
                               [t["geom"] for t in tracks if t["net"] != pk["net"]] + hole_g)
        need = SEP if pk["net"] == TREE else CLR + 0.2
        cs = list(pk["link"].coords)
        best = None
        for (x0, y0), (x1, y1) in zip(cs, cs[1:]):
            ln = math.hypot(x1 - x0, y1 - y0)
            if ln < 4.0:
                continue
            ux, uy = (x1 - x0) / ln, (y1 - y0) / ln
            for t in np.arange(2.0, ln - 2.0 + 1e-9, 0.5):
                mx, my = x0 + ux * t, y0 + uy * t
                if blockers.distance(circle(mx, my, PAD_TH)) < 0.55:
                    continue
                for sgn in (1, -1):
                    bx, by = mx - uy * sgn * JMP_LEN, my + ux * sgn * JMP_LEN
                    c = circle(bx, by, PAD_TH)
                    dd = blockers.distance(c)
                    if dd < need or abs(bx) > 71 or abs(by) > 71:
                        continue
                    if any(k.intersects(LineString([(mx, my), (bx, by)])) for k in front_keep):
                        continue
                    score = dd - 0.02 * abs(t - ln / 2)
                    if best is None or score > best[0]:
                        best = (score, (mx, my), (bx, by))
        assert best, f"cep koprusu yer bulamadi {pk['refs']}"
        _, a, b = best
        pk["jref"] = add_jumper(pk["net"], a, b)
        jumpers[-1]["fixed"] = True
        pk["outer"] = b


def local_gnd_jumper(pk, hole_g):
    """GND cebi: kopru, cepteki L/R pedinin hemen otesinden ayni modulun GND pinine gider
    (modul govdesinin altinda, header seritlerinin ucunda). Boylece GND yonlendirmesine yeni
    hedef eklenmez."""
    blockers = unary_union([p["geom"] for p in pads if p["net"] != "GND"] +
                           [t["geom"] for t in tracks if t["net"] != "GND"] + hole_g)
    for mi in (pk["a"], pk["a"] + 1):
        m = mods[mi]
        lr, gp = m["pads"]["LR"], m["pads"]["GND"]
        ux, uy = lr["x"] - m["L"][0], lr["y"] - m["L"][1]
        n = math.hypot(ux, uy)
        ux, uy = ux / n, uy / n
        a = (lr["x"] + 2.54 * ux, lr["y"] + 2.54 * uy)
        b = (gp["x"] + 2.54 * ux, gp["y"] + 2.54 * uy)
        if blockers.distance(circle(*a, PAD_TH)) < CLR + 0.05 or blockers.distance(circle(*b, PAD_TH)) < CLR + 0.05:
            continue
        add_track("GND", [(lr["x"], lr["y"]), a], W_SIG, "cep")
        add_track("GND", [(gp["x"], gp["y"]), b], W_GND, "cep")
        pk["jref"] = add_jumper("GND", a, b)
        jumpers[-1]["fixed"] = True
        jumpers[-1]["under"] = m["ref"]
        pk["outer"] = b
        return True
    return False


def place_resistors():
    """R1/R2 yilanin y=14.5 yatay parcasindaki bos cebe iner (ped cebin icinden hatta degir);
    govdeleri on yuzden GND/BCLK hatlarinin ustunden atlar, diger uclari merkez bolgede."""
    for ref, net, x, y in (("R1", "BCLK", 29.0, 13.7), ("R2", "WS", 35.0, 15.3)):
        add_pad(ref, 2, net, x, y, d=PAD_TH)
        add_pad(ref, 1, net + "_MCU", x, y - 12.7, d=PAD_TH)
        front_keep.append(LineString([(x, y), (x, y - 12.7)]).buffer(2.0))


GPIECES = []


def build_grails():
    """Yilanin iki yanina GND hatlari; montaj deligi / baska net pedi olan yerlerde kesilir."""
    line = snake["line"]
    forb = [circle(x, y, d + 2 * (0.5 + W_GND / 2 + 0.2)) for x, y, d in holes]
    forb += [circle(x, y, 2 * (MOUNT_KEEP + W_GND / 2 + 0.3)) for x, y, d in npth]
    forb += [p["geom"].buffer(CLR + W_GND / 2 + 0.2) for p in pads if p["net"] != "GND"]
    forb += [t["geom"].buffer(CLR + W_GND / 2 + 0.2) for t in tracks if t["net"] not in ("GND", "WS", "BCLK")]
    forb = unary_union(forb)
    inner = g.board_outline().buffer(-(EDGE_CLR + W_GND / 2 + 0.2))
    for sgn in (1, -1):
        gl = line.offset_curve(sgn * G_OFF, join_style=2, mitre_limit=4.0)
        pieces = gl.intersection(inner).difference(forb)
        geoms = [pieces] if pieces.geom_type == "LineString" else list(getattr(pieces, "geoms", []))
        for pc in geoms:
            if pc.length < 4.0:
                continue
            add_track("GND", list(pc.coords), W_GND, "grail")
            GPIECES.append(dict(ref="GR", num=str(len(GPIECES)), net="GND", geom=tracks[-1]["geom"]))
    # her modulun GND pini en yakin GND hattina kisa bir yolla baglanir
    for m in mods:
        gp = m["pads"]["GND"]
        pt = Point(gp["x"], gp["y"])
        best = min(GPIECES, key=lambda q: q["geom"].distance(pt))
        if best["geom"].distance(pt) > G_OFF + 1.5:
            continue
        cl = tracks[[t["geom"] for t in tracks].index(best["geom"])]
        ls = LineString(cl["pts"])
        q = ls.interpolate(ls.project(pt))
        stub = LineString([(gp["x"], gp["y"]), (q.x, q.y)])
        if stub.buffer(W_GND / 2).distance(unary_union([t["geom"] for t in tracks if t["net"] in ("WS", "BCLK")])) < CLR:
            continue
        add_track("GND", [(gp["x"], gp["y"]), (q.x, q.y)], W_GND, "grail")
        m["gstub"] = True


def place_mounts():
    for sx in (-1, 1):
        for sy in (-1, 1):
            npth.append((sx * MOUNT, sy * MOUNT, MOUNT_D))


# ----------------------------------------------------------------------------
# Izgara yonlendirici (gerektiginde on yuz koprusu kullanir)
# ----------------------------------------------------------------------------
RES = 0.5
NG = int(BOARD / RES) + 1
XS = -BOARD / 2 + RES * np.arange(NG)
GX, GY = np.meshgrid(XS, XS, indexing="xy")          # GX[j,i] = x_i, GY[j,i] = y_j
FX, FY = GX.ravel(), GY.ravel()
JUMP_COST = {"GND": float(os.environ.get("D4_JG", 300)), "+3V3": float(os.environ.get("D4_JG", 300))}
JUMP_COST_DEF = float(os.environ.get("D4_JS", 50))
SOFT_PEN = float(os.environ.get("D4_SOFT", 2.0))
JUMP_STEPS = [int(round(L / RES)) for L in (7.62, 10.16, 12.70, 15.24)]
SNAKE_NETS = {"WS", "BCLK"}


COPPER_TEXT = []


def item_list():
    items = [(p["net"], p["geom"], f'{p["ref"]}.{p["num"]}') for p in pads]
    items += [("NC_YAZI", t, "bakir yazi") for t in COPPER_TEXT]
    items += [(t["net"], t["geom"], f'yol {t["net"]}') for t in tracks]
    return items


def clearance_for(net_a, net_b, relaxed=False):
    """3V3 dolgusu her yere ulasabilsin diye farkli netler arasinda SEP birakilir;
    header pinlerinin hemen yaninda (relaxed) normal bosluk yeterli."""
    if POUR in (net_a, net_b) or relaxed:
        return CLR
    return SEP


def raster(geom):
    return shapely.contains_xy(geom, FX, FY).reshape(NG, NG) if not geom.is_empty else np.zeros((NG, NG), bool)


def build_masks(net, w, skip_free=False, relaxed=False):
    """Dondurur: (sert serbest [CLR], yumusak serbest [SEP], kopru ucu serbest, on yuz serbest)."""
    f1, j1, ff1 = build_masks_core(net, w, skip_free, True)
    f0, j0, _ = build_masks_core(net, w, skip_free, False)
    return f1, f0, j1 & j0, ff1


def build_masks_core(net, w, skip_free, relaxed):
    margin = 0.3
    by_sp = {}
    for n2, geom, _ in item_list():
        if n2 == net or (skip_free and n2 == "FREE"):
            continue
        sp = clearance_for(net, n2, relaxed)
        by_sp.setdefault(sp, []).append(geom)
    trace_block = []
    pad_block = []
    for sp, gs in by_sp.items():
        u = unary_union(gs)
        trace_block.append(u.buffer(w / 2 + sp + margin, resolution=6))
        pad_block.append(u.buffer(PAD_TH / 2 + (sp if net == POUR else max(sp, SEP)) + margin, resolution=6))
    hole_geom = unary_union([circle(x, y, d) for x, y, d in holes] +
                            [circle(x, y, MOUNT_KEEP * 2) for x, y, d in npth])
    edge = box(-75, -75, 75, 75).buffer(0)
    inner = g.board_outline().buffer(-(EDGE_CLR + w / 2 + margin))
    hs = 0.6 if relaxed else SEP
    block = raster(unary_union(trace_block + [hole_geom.buffer(w / 2 + hs + margin)]))
    inner = g.board_outline().buffer(-(EDGE_CLR + w / 2 + margin + (0 if relaxed else SEP)))
    block |= ~raster(inner)
    jblock = raster(unary_union(pad_block + [hole_geom.buffer(PAD_TH / 2 + 0.8 + margin)]))
    jblock |= ~raster(g.board_outline().buffer(-(EDGE_CLR + PAD_TH / 2 + 1.0)))
    jblock |= raster(unary_union(front_keep)) if front_keep else False
    # kopru telinin on yuzde gececegi yol: modul govdesi / direnc / baska kopru olmamali
    fblock = raster(unary_union(front_keep + [LineString([j["a"], j["b"]]).buffer(1.5) for j in jumpers]))
    return ~block, ~jblock, ~fblock


def to_idx(x, y):
    return int(round((y + BOARD / 2) / RES)) * NG + int(round((x + BOARD / 2) / RES))


def from_idx(k):
    j, i = divmod(k, NG)
    return (XS[i], XS[j])


def route(net, w, sources, targets, allow_jump=True, unblock=None):
    jc = JUMP_COST.get(net, JUMP_COST_DEF)
    """sources/targets: idx kumeleri. Dondurur: [(kind, idx_list)] parcalari ('yol' / 'kopru')."""
    free, soft, jfree, ffree = build_masks(net, w)
    if unblock is not None:
        free2, soft2, _, _ = build_masks(net, w, skip_free=True)
        ub = raster(unblock)
        free = free | (free2 & ub)
        soft = soft | (soft2 & ub)
    pen = np.where(soft, 1.0, SOFT_PEN).ravel()
    free_f, jfree_f, ffree_f = free.ravel().copy(), jfree.ravel(), ffree.ravel()
    INF = float("inf")
    dist = np.full(NG * NG, INF)
    prev = np.full(NG * NG, -1, dtype=np.int64)
    pjump = np.zeros(NG * NG, dtype=bool)
    heap = []
    for s in sources:
        dist[s] = 0.0
        heapq.heappush(heap, (0.0, s))
    tset = set(targets)
    for t in tset:
        free_f[t] = True
    for s in sources:
        free_f[s] = True
    nbr = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
           (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    found = None
    while heap:
        d, k = heapq.heappop(heap)
        if d > dist[k]:
            continue
        if k in tset:
            found = k
            break
        j, i = divmod(k, NG)
        for di, dj, c in nbr:
            ii, jj = i + di, j + dj
            if 0 <= ii < NG and 0 <= jj < NG:
                kk = jj * NG + ii
                if free_f[kk]:
                    nd = d + c * RES * pen[kk]
                    if nd < dist[kk]:
                        dist[kk] = nd
                        prev[kk] = k
                        pjump[kk] = False
                        heapq.heappush(heap, (nd, kk))
        if allow_jump and jfree_f[k] and not pjump[k]:
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                for st in JUMP_STEPS:
                    ii, jj = i + di * st, j + dj * st
                    if not (0 <= ii < NG and 0 <= jj < NG):
                        continue
                    kk = jj * NG + ii
                    if not jfree_f[kk]:
                        continue
                    seg_ok = all(ffree_f[(j + dj * t) * NG + (i + di * t)] for t in range(0, st + 1))
                    if not seg_ok:
                        continue
                    nd = d + jc + st * RES
                    if nd < dist[kk]:
                        dist[kk] = nd
                        prev[kk] = k
                        pjump[kk] = True
                        heapq.heappush(heap, (nd, kk))
    if found is None:
        raise RuntimeError(f"{net}: yol bulunamadi")
    # geri izle
    parts, cur, seg = [], found, [found]
    while prev[cur] != -1:
        p = int(prev[cur])
        if pjump[cur]:
            parts.append(("yol", seg[::-1]))
            parts.append(("kopru", [p, cur]))
            seg = [p]
        else:
            seg.append(p)
        cur = p
    parts.append(("yol", seg[::-1]))
    parts = parts[::-1]
    pm = soft.copy().ravel()
    for kind, ids in parts:
        if kind == "yol":
            pm[ids] = True
    return parts, pm.reshape(NG, NG), found


def pull(pts, free):
    """Ip cekme: gorus hatti serbest oldugu surece ara noktalari atla."""
    def clear(a, b):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (RES * 0.5)) + 1)
        for t in np.linspace(0, 1, n):
            x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            i, j = int(round((x + BOARD / 2) / RES)), int(round((y + BOARD / 2) / RES))
            if not free[j, i]:
                return False
        return True
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not clear(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def own_cells(net, w):
    geoms = [p["geom"] for p in pads if p["net"] == net] + [t["geom"] for t in tracks if t["net"] == net]
    return geoms


def route_net(net, terminals, w, n_src=1):
    """terminals: ped listesi. Ilk n_src ped (zaten bagli kabul edilir) agacin baslangici."""
    tree_pads = list(terminals[:n_src])
    rest = list(terminals[n_src:])
    while rest:
        src_geom = unary_union([p["geom"].buffer(-0.2) for p in tree_pads] +
                               [t["geom"] for t in tracks if t["net"] == net and t["kind"] == "auto"])
        sources = set(np.flatnonzero(raster(src_geom).ravel()).tolist())
        tmap = {}
        for p in rest:
            cand = [q for q in pads if q["net"] == "FREE"] if p == "HDR" else [p]
            for q in cand:
                for k in np.flatnonzero(raster(q["geom"].buffer(-0.2)).ravel()).tolist():
                    tmap[k] = (p, q)
        unb = None
        if "HDR" in rest:
            unb = unary_union([q["geom"] for q in pads if q["net"] == "FREE"]).buffer(w / 2 + CLR + 0.4)
        parts, free, found = route(net, w, sources, set(tmap), unblock=unb)
        hit, hq = tmap[found]
        if hit == "HDR":
            hq["net"] = net
            assigned[net] = hq
        for kind, ids in parts:
            pts = [from_idx(k) for k in ids]
            if kind == "yol":
                if len(pts) < 2:
                    continue
                pts = pull(pts, free)
                add_track(net, pts, w, "auto")
            else:
                add_jumper(net, pts[0], pts[1])
                tree_pads.append(pads[-1])
                tree_pads.append(pads[-2])
        tree_pads.append(hq)
        rest.remove(hit)


assigned = {}


def route_one(net):
    R = {(p["ref"], p["num"]): p for p in pads if p["ref"] in ("R1", "R2")}
    J = {(p["ref"], int(p["num"])): p for p in pads if p["ref"] in ("J1", "J2")}
    if net == "WS_MCU":
        route_net(net, [R[("R2", "1")], "HDR"], W_SIG)
    elif net == "BCLK_MCU":
        route_net(net, [R[("R1", "1")], "HDR"], W_SIG)
    elif net == "GND":
        fixed = {j["ref"] for j in jumpers if j.get("fixed")}
        if TREE == "GND":
            gnd = [J[("J1", 22)], J[("J2", 21)], J[("J2", 22)]] + list(GPIECES) + \
                  [m["pads"]["GND"] for m in mods if not m.get("gstub")] + \
                  [p for p in pads if p["ref"] in fixed and p["net"] == "GND" and p["num"] == "2"]
            route_net("GND", gnd, W_GND, n_src=3)
        else:
            vt = [J[("J1", 1)], J[("J1", 2)]] + [m["pads"]["VDD"] for m in mods] + \
                 [m["pads"]["LR"] for m in (mods[0], mods[-1]) if m["pads"]["LR"]["net"] == "+3V3"] + \
                 [p for p in pads if p["ref"] in fixed and p["net"] == "+3V3" and p["num"] == "2"]
            route_net("+3V3", vt, W_GND, n_src=2)
    else:
        k = int(net[2:])
        route_net(net, [m["pads"]["SD"] for m in mods if m["sd"] == k] + ["HDR"], W_SIG)


ROUTED = []


def route_all():
    order = os.environ.get("D4_ORDER", "WS_MCU,BCLK_MCU,SD3,SD0,SD2,SD5,SD1,SD4,SD7,SD6,GND").split(",")
    for net in order:
        route_one(net)
        ROUTED.append(net)
        print(f"  {net} yonlendirildi, kopru: {len(jumpers)}")


def ripup(net):
    tracks[:] = [t for t in tracks if not (t["net"] == net and t["kind"] == "auto")]
    gone = {j["ref"] for j in jumpers if j["net"] == net and not j.get("fixed")}
    jumpers[:] = [j for j in jumpers if j["ref"] not in gone]
    pads[:] = [p for p in pads if p["ref"] not in gone]
    if net in assigned:
        assigned.pop(net)["net"] = "FREE"


def snapshot():
    return (list(pads), list(tracks), list(jumpers), [(p, p["net"]) for p in pads], dict(assigned))


def restore(s):
    pads[:], tracks[:], jumpers[:] = s[0], s[1], s[2]
    for p, n in s[3]:
        p["net"] = n
    assigned.clear()
    assigned.update(s[4])


def score():
    pour = make_pour()
    errors, nets = drc(pour)
    vp = len(nets.get(POUR, {1: 0}))
    bad = sum(len(v) - 1 for n, v in nets.items() if n != POUR)
    return len(jumpers) + (vp - 1) + 50 * bad


def rip_reroute(passes):
    best = score()
    print(f"  baslangic puani: {best}", flush=True)
    for ps in range(passes):
        improved = False
        for net in list(ROUTED):
            s = snapshot()
            ripup(net)
            try:
                route_one(net)
                sc = score()
            except RuntimeError:
                sc = 10 ** 9
            if sc < best:
                best, improved = sc, True
                print(f"  tur {ps + 1}: {net} yeniden -> puan {best}", flush=True)
            else:
                restore(s)
        if not improved:
            break
    return best


def merge_jumpers():
    """Ayni dogrultuda arka arkaya gelen iki kopruyu (uclari < 3 mm) tek kopruya birlestirir."""
    changed = True
    while changed:
        changed = False
        for j1 in jumpers:
            for j2 in jumpers:
                if j1 is j2 or j1["net"] != j2["net"] or j1.get("fixed") or j2.get("fixed"):
                    continue
                if math.dist(j1["b"], j2["a"]) < 3.0:
                    d1 = (j1["b"][0] - j1["a"][0], j1["b"][1] - j1["a"][1])
                    d2 = (j2["b"][0] - j2["a"][0], j2["b"][1] - j2["a"][1])
                    if abs(d1[0] * d2[1] - d1[1] * d2[0]) > 1e-6 * (1 + abs(d1[0]) + abs(d1[1])):
                        continue
                    mid = j1["b"], j2["a"]
                    jumpers.remove(j2)
                    pads[:] = [p for p in pads if p["ref"] != j2["ref"] and not
                               (p["ref"] == j1["ref"] and p["num"] == "2")]
                    j1["b"] = j2["b"]
                    add_pad(j1["ref"], "2", j1["net"], *j1["b"], d=PAD_TH)
                    mx, my = (mid[0][0] + mid[1][0]) / 2, (mid[0][1] + mid[1][1]) / 2
                    tracks[:] = [t for t in tracks if not (t["net"] == j1["net"] and t["kind"] == "auto" and
                                 all(math.dist(q, (mx, my)) < 3.5 for q in t["pts"]))]
                    changed = True
                    break
            if changed:
                break


def finalize_headers():
    """Secilmeyen aday pinler bakirsiz delik olur."""
    for p in list(pads):
        if p["net"] == "FREE":
            pads.remove(p)
            holes.append((p["x"], p["y"], p["drill"]))


# ----------------------------------------------------------------------------
# 3V3 dolgu, DRC
# ----------------------------------------------------------------------------
def make_pour():
    area = g.board_outline().buffer(-EDGE_CLR)
    block = [geom.buffer(POUR_CLR, resolution=8) for net, geom, _ in item_list() if net != POUR]
    block += [circle(x, y, d + 2 * 0.6) for x, y, d in holes]
    block += [circle(x, y, 2 * MOUNT_KEEP + 0.6) for x, y, d in npth]
    p = area.difference(unary_union(block))
    p = p.buffer(-POUR_MIN / 2, resolution=4).buffer(POUR_MIN / 2, resolution=4)
    vp = unary_union([pp["geom"] for pp in pads if pp["net"] == POUR])
    keep = [q for q in g.polys_of(p) if q.intersects(vp)]
    return keep


def repair_pour(max_add=6):
    """3V3 dolgusu kopuk adalara bolunduyse adayi ana dolguya yonlendiriciyle baglar
    (gerekirse kopru kullanir)."""
    added = 0
    for _ in range(max_add):
        pour = make_pour()
        errors, nets = drc(pour)
        parts = list(nets.get(POUR, {}).values())
        if len(parts) <= 1:
            return pour, added
        main = next(p for p in parts if "J1.1" in p)
        part = next(p for p in parts if p is not main)
        poly_of = lambda pt: unary_union([pour[int(d.split("#")[1])] for d in pt if d.startswith("dolgu#")])
        names = set(part)
        src_geom = unary_union([pp["geom"] for pp in pads if f'{pp["ref"]}.{pp["num"]}' in names] +
                               [poly_of(part)])
        sources = set(np.flatnonzero(raster(src_geom).ravel()).tolist())
        targets = set(np.flatnonzero(raster(poly_of(main).buffer(-1.0)).ravel()).tolist())
        n0 = len(jumpers)
        try:
            parts_r, free, found = route(POUR, W_SIG, sources, targets)
        except RuntimeError:
            print("  3V3 adasi baglanamadi:", sorted(part)[:4])
            return pour, added
        for kind, ids in parts_r:
            pts = [from_idx(k) for k in ids]
            if kind == "yol":
                if len(pts) >= 2:
                    add_track(POUR, pull(pts, free), W_SIG, "auto")
            else:
                add_jumper(POUR, pts[0], pts[1])
        merge_jumpers()
        added += len(jumpers) - n0
    return make_pour(), added


def drc(pour):
    errors = []
    items = item_list() + [(POUR, q, f"dolgu#{i}") for i, q in enumerate(pour)]
    geoms = [it[1] for it in items]
    tree = shapely.STRtree(geoms)
    inner = g.board_outline().buffer(-EDGE_CLR + 0.05)
    for a, (na, ga, da) in enumerate(items):
        for b in tree.query(ga.buffer(POUR_CLR)):
            if b <= a:
                continue
            nb, gb, db = items[b]
            if na == nb:
                continue
            need = POUR_CLR - 0.02 if ("dolgu" in da or "dolgu" in db) else CLR
            d = ga.distance(gb)
            if d < need - 1e-6:
                errors.append(f"bosluk {d:.2f} mm < {need:.2f}: {da} ({na}) <-> {db} ({nb})")
        if not inner.contains(ga):
            errors.append(f"kart kenarina yakin: {da}")
    # delikler
    allh = [(p["x"], p["y"], p["drill"]) for p in pads] + holes + npth
    for i in range(len(allh)):
        for j in range(i + 1, len(allh)):
            d = math.hypot(allh[i][0] - allh[j][0], allh[i][1] - allh[j][1]) - (allh[i][2] + allh[j][2]) / 2
            if d < 0.5:
                errors.append(f"delikler cok yakin: {allh[i]} {allh[j]}")
    for x, y, d in holes:
        hg = circle(x, y, d)
        for na, ga, da in items:
            if ga.distance(hg) < 0.5:
                errors.append(f"bakirsiz delik ({x:.2f},{y:.2f}) bakira yakin: {da}")
    for x, y, d in npth:
        hg = circle(x, y, 2 * MOUNT_KEEP)
        for na, ga, da in items:
            if ga.intersects(hg):
                errors.append(f"montaj deligi ({x},{y}) bakira yakin: {da}")
    # baglanti (bakir + on yuz kopruleri)
    uf = list(range(len(items)))

    def find(a):
        while uf[a] != a:
            uf[a] = uf[uf[a]]
            a = uf[a]
        return a
    for a, (na, ga, da) in enumerate(items):
        for b in tree.query(ga):
            if b > a and items[b][0] == na and ga.intersects(items[b][1]):
                uf[find(a)] = find(b)
    idx = {f'{p["ref"]}.{p["num"]}': k for k, p in enumerate(pads)}
    for jm in jumpers:
        uf[find(idx[jm["ref"] + ".1"])] = find(idx[jm["ref"] + ".2"])
    for n in (21, 22):                       # ESP32 kartinin GND pinleri kart icinde birbirine bagli
        uf[find(idx["J1.22"])] = find(idx[f"J2.{n}"])
    nets = {}
    for a, (na, ga, da) in enumerate(items):
        if na.startswith("NC") or na == "FREE":
            continue
        nets.setdefault(na, {}).setdefault(find(a), []).append(da)
    for net, parts in sorted(nets.items()):
        if len(parts) > 1:
            small = sorted(parts.values(), key=len)[:-1]
            errors.append(f"net {net} {len(parts)} parca: kopuk {[s[:4] for s in small][:5]}")
    return errors, nets


def check_geometry():
    with open(os.path.join(HERE, "array_geometry.json")) as f:
        ref = {c["ch"]: c for c in json.load(f)["channels"]}
    errs = []
    for m in mods:
        c = ref[m["ch"]]
        if (c["mic"], c["sd"], c["lr"]) != (m["ref"], m["sd"], m["lr"]) or \
                abs(c["x"] - m["x"] / 1000) > 1e-6 or abs(c["y"] + m["y"] / 1000) > 1e-6:
            errs.append(f"kanal {m['ch']}: {m['ref']} geometri uyusmuyor")
    return errs


# ----------------------------------------------------------------------------
def place_copper_text():
    """Bakir yuzde duz okunan yazi: baski yonunu kontrol etmek icin (on yuz bakisinda aynali)."""
    occ = unary_union([gm for n, gm, _ in item_list() if n != POUR] +
                      [circle(x, y, d) for x, y, d in holes] + [circle(x, y, 2 * MOUNT_KEEP) for x, y, d in npth])
    inner = g.board_outline().buffer(-(EDGE_CLR + 1.0))
    for txt, h in (("DRONE4x4 1S  BAKIR YUZ", 2.2), ("BAKIR YUZ", 2.2)):
        best = None
        for rot in (0, 90):
            for x in np.arange(-66, 67, 2.0):
                for y in np.arange(-66, 67, 2.0):
                    t = g.text_geom(txt, h, x, y, mirror=True, rot=rot)
                    bb = box(*t.bounds).buffer(1.6)
                    if not inner.contains(bb) or bb.intersects(occ):
                        continue
                    sc = abs(x) + abs(y)
                    if best is None or sc < best[0]:
                        best = (sc, t)
        if best:
            COPPER_TEXT.append(best[1])
            return txt
    return None


def renumber_jumpers():
    jumpers.sort(key=lambda j: (not j.get("fixed"), round(j["a"][1] / 10), j["a"][0]))
    ren = {}
    for k, j in enumerate(jumpers, 1):
        ren[j["ref"]] = f"K{k}"
    for p in pads:
        if p["ref"] in ren:
            p["ref"] = "~" + ren[p["ref"]]
    for p in pads:
        if p["ref"].startswith("~"):
            p["ref"] = p["ref"][1:]
    for j in jumpers:
        j["ref"] = ren[j["ref"]]


def write_gerbers(pour):
    files = []

    def save(gb, ext):
        path = os.path.join(OUT, f"{NAME}{ext}")
        gb.write(path)
        files.append(path)
    gb = g.Gerber("Copper,L2,Bot", ["%TF.FilePolarity,Positive*%"])
    for q in pour:
        gb.region(q)
    for t in tracks:
        gb.draw(t["pts"], t["w"])
    for pd in pads:
        gb.region(pd["geom"])
    for t in COPPER_TEXT:
        gb.region(t)
    save(gb, "-B_Cu.gbl")
    gb = g.Gerber("Profile,NP")
    gb.draw(list(g.board_outline().exterior.coords), 0.1)
    save(gb, "-Edge_Cuts.gm1")
    for kind, hl, ext in (("PTH", [(p["x"], p["y"], p["drill"]) for p in pads] + holes, "-PTH.drl"),
                          ("NPTH", npth, "-NPTH.drl")):
        sizes = sorted({d for _, _, d in hl})
        lines = ["M48", f"; Drone4x4 tek yuz {kind}", "FMAT,2", "METRIC,TZ"]
        lines += [f"T{i + 1}C{d:.3f}" for i, d in enumerate(sizes)] + ["%", "G90", "G05"]
        for i, d in enumerate(sizes):
            lines.append(f"T{i + 1}")
            lines += [f"X{x + BOARD / 2:.3f}Y{BOARD / 2 - y:.3f}" for x, y, dd in hl if dd == d]
        lines += ["T0", "M30"]
        path = os.path.join(OUT, f"{NAME}{ext}")
        open(path, "w").write("\n".join(lines) + "\n")
        files.append(path)
    zpath = os.path.join(OUT, f"{NAME}_gerber.zip")
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for f in files:
            z.write(f, os.path.basename(f))
    return zpath


def _patches(geom, **kw):
    from matplotlib.patches import PathPatch
    from matplotlib.path import Path
    out = []
    for poly in g.polys_of(geom):
        v, c = [], []
        for ring in [poly.exterior, *poly.interiors]:
            cc = list(ring.coords)
            v += cc
            c += [Path.MOVETO] + [Path.LINETO] * (len(cc) - 2) + [Path.CLOSEPOLY]
        out.append(PathPatch(Path(v, c), **kw))
    return out


def copper_union(pour):
    return unary_union(list(pour) + [t["geom"] for t in tracks] + [p["geom"] for p in pads] + COPPER_TEXT)


def all_holes():
    return [(p["x"], p["y"], p["drill"]) for p in pads] + holes + npth


def write_pdf(pour):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    A4 = (210.0, 297.0)
    cu = copper_union(pour)
    outline = g.board_outline()

    def page(mirror, title, lines):
        fig = plt.figure(figsize=(A4[0] / 25.4, A4[1] / 25.4))
        ox, oy = 30.0, 60.0                       # kartin sol-ust kosesi sayfada (mm)
        ax = fig.add_axes([ox / A4[0], 1 - (oy + BOARD) / A4[1], BOARD / A4[0], BOARD / A4[1]])
        ax.set_xlim((75, -75) if mirror else (-75, 75))
        ax.set_ylim(75, -75)
        ax.axis("off")
        for pp in _patches(cu, fc="black", ec="none", lw=0):
            ax.add_patch(pp)
        for x, y, d in all_holes():
            ax.add_patch(plt.Circle((x, y), 0.35 if d < 2 else d / 2, fc="white", ec="none"))
        x, y = outline.exterior.xy
        ax.plot(x, y, color="black", lw=0.3)
        fig.text(0.5, 1 - 12 / A4[1], title, ha="center", va="top", fontsize=13, weight="bold")
        for k, ln in enumerate(lines):
            fig.text(15 / A4[0], 1 - (22 + 5 * k) / A4[1], ln, fontsize=8.5, va="top")
        # 100 mm cetvel
        ax2 = fig.add_axes([ox / A4[0], 1 - (oy + BOARD + 25) / A4[1], 100 / A4[0], 10 / A4[1]])
        ax2.set_xlim(0, 100)
        ax2.set_ylim(0, 10)
        ax2.axis("off")
        ax2.plot([0, 100], [5, 5], color="black", lw=1)
        for t in range(0, 101, 10):
            ax2.plot([t, t], [3, 7], color="black", lw=0.8)
        ax2.text(50, 8.5, "OLCEK KONTROLU: bu cizgi tam 100 mm olmali", ha="center", fontsize=8)
        return fig

    path = os.path.join(OUT, f"{NAME}_bakir_baski.pdf")
    with PdfPages(path) as pdf:
        pdf.savefig(page(False, "TONER / UTU TRANSFERI ICIN BASKI SAYFASI",
                         ["Lazer yazicida %100 olcekte (\"sayfaya sigdir\" KAPALI) basin. Siyah = bakir kalir.",
                          "Bu sayfa tek yuzlu kartin ARKA (bakir) yuzu icindir; kartin on yuzunden bakis gibi cizilmistir.",
                          "Kagit bakira yuzustu konunca dogru yone doner. Karttaki 'BAKIR YUZ' yazisi burada TERS gorunur.",
                          "Beyaz noktalar delik merkezleridir (matkap kilavuzu). Kart 150 x 150 mm, 20x20 plaketten kesilir."]))
        pdf.savefig(page(True, "KONTROL SAYFASI - BASKI ICIN KULLANMAYIN",
                         ["Bitmis kartin bakir yuzu boyle gorunmeli: 'BAKIR YUZ' yazisi duz okunur.",
                          "Baskici film/UV yontemi kullaniyorsa ve hangi yuzu istedigini soruyorsa bu iki sayfayi gosterin."]))
    plt.close("all")
    return path


def write_assembly(pour):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    cu = copper_union(pour)
    outline = g.board_outline()

    def base(ax, mirror):
        ax.add_patch(_patches(outline, fc="#f7f3e8", ec="black", lw=0.8)[0])
        for pp in _patches(cu, fc="#d9c7a0" if not mirror else "#c89b4a", ec="none", alpha=0.35 if not mirror else 0.9):
            ax.add_patch(pp)
        for x, y, d in all_holes():
            ax.add_patch(plt.Circle((x, y), d / 2, fc="white", ec="#555", lw=0.4))
        ax.set_xlim((76, -76) if mirror else (-76, 76))
        ax.set_ylim(76, -76)
        ax.set_aspect("equal")
        ax.axis("off")

    path = os.path.join(OUT, f"{NAME}_montaj.pdf")
    png = os.path.join(HERE, "pcb_inmp441_1s_montaj.png")
    figs = []
    # 1) on yuz: moduller, kopruler, direncler
    fig, ax = plt.subplots(figsize=(11.7, 12.6))
    base(ax, False)
    lab = {"LR": "L/R", "WS": "WS", "SCK": "SCK", "GND": "GND", "VDD": "VDD", "SD": "SD"}
    for m in mods:
        ax.add_patch(plt.Circle((m["x"], m["y"]), 7.1, fc="none", ec="#1f4e9c", lw=1.0))
        n = m["n"]
        for k, pd in m["pads"].items():
            out = -1 if k in ("LR", "WS", "SCK") else 1          # L sirasi -n, R sirasi +n yonunde
            ox, oy = n[0] * out * 2.6, n[1] * out * 2.6
            ax.text(pd["x"] + ox, pd["y"] + oy, lab[k], fontsize=4.8, ha="center", va="center",
                    color="#1f4e9c", rotation=90 if n[1] != 0 else 0)
        ax.text(m["x"], m["y"] - 9.0, f'{m["ref"]}  (SD{m["sd"]} {m["lr"]})', fontsize=7, ha="center",
                weight="bold", color="#1f4e9c")
    for j in jumpers:
        col = {"GND": "black", "+3V3": "#2a9d2a"}.get(j["net"], "#d4630a")
        ax.plot([j["a"][0], j["b"][0]], [j["a"][1], j["b"][1]], color=col, lw=2.6, solid_capstyle="round")
        mx, my = (j["a"][0] + j["b"][0]) / 2, (j["a"][1] + j["b"][1]) / 2
        ax.text(mx, my - 1.6, j["ref"], fontsize=7, ha="center", color=col, weight="bold",
                bbox=dict(fc="white", ec="none", pad=0.3, alpha=0.8))
    for ref in ("R1", "R2"):
        a, b = [pd for pd in pads if pd["ref"] == ref]
        ax.plot([a["x"], b["x"]], [a["y"], b["y"]], color="#8a5a2b", lw=5, alpha=0.6)
        ax.text((a["x"] + b["x"]) / 2 + 2.2, (a["y"] + b["y"]) / 2, f"{ref} 47R", fontsize=7, rotation=90,
                va="center", color="#8a5a2b", weight="bold")
    ax.set_title("ON YUZ (bilesen yuzu) - moduller, kopruler (K), direncler (R). Yazilar modul pin adlari.\n"
                 "Siyah kopru = GND, yesil = 3V3, turuncu = sinyal. Kopruleri modullerden ONCE takin.", fontsize=10)
    fig.savefig(png, dpi=170, bbox_inches="tight")
    figs.append(fig)
    # 2) arka yuz: ESP32 soketi
    fig, ax = plt.subplots(figsize=(11.7, 12.6))
    base(ax, True)
    J = {(pd["ref"], int(pd["num"])): pd for pd in pads if pd["ref"] in ("J1", "J2")}
    for n in range(1, 23):
        x = hdr_x(n)
        pd = J.get(("J1", n))
        t = "" if pd is None else (pd["net"].replace("_MCU", "") + (f"\nIO{pd['gpio']}" if pd.get("gpio") is not None else ""))
        ax.text(x, J1_Y - 4.6, t, fontsize=4.2, ha="center", va="bottom", rotation=90)
    for (rf, n), pd in J.items():
        if rf == "J2":
            ax.text(pd["x"], J2_Y + 4.0, pd["net"] if not pd["net"].startswith("NC") else "", fontsize=4.2,
                    ha="center", va="top", rotation=90)
    ax.add_patch(plt.Rectangle((hdr_x(1) - 4.5, J1_Y - 1.5), hdr_x(22) - hdr_x(1) + 9, J2_Y - J1_Y + 3,
                               fc="none", ec="#b22", ls="--", lw=1.2))
    ax.text(hdr_x(1) - 6, (J1_Y + J2_Y) / 2, "ANT", rotation=90, color="#b22", fontsize=8, va="center")
    ax.text(hdr_x(22) + 6, (J1_Y + J2_Y) / 2, "USB", rotation=90, color="#b22", fontsize=8, va="center")
    ax.text(0, (J1_Y + J2_Y) / 2, "ESP32-S3-DevKitC-1 (klon)\nbu yuze takilir", ha="center", va="center",
            color="#b22", fontsize=9)
    ax.set_title("ARKA YUZ (bakir yuzu, arkadan bakis) - ESP32 soketleri J1 (22 pin) ve J2 (4-9, 21-22).\n"
                 "Disi header'i 1-2 mm havada tutup oval pedlerin disari tasan ucundan lehimleyin.", fontsize=10)
    figs.append(fig)
    with PdfPages(path) as pdf:
        for f in figs:
            pdf.savefig(f)
    plt.close("all")
    return path


def write_bom():
    rows = [
        ["M1-M16", "INMP441 modulu (erkek header'li)", 16, "On yuz, arkadan lehim"],
        ["U1", "ESP32-S3-DevKitC-1 N16R8 (klon, sira araligi 25.40 mm)", 1, "Arka yuze sokete takilir"],
        ["J1", "1x22 disi header 2.54 mm", 1, "Arka yuz, ayni yuzden lehim"],
        ["J2", "1x6 + 1x2 disi header 2.54 mm (J2 pin 4-9 ve 21-22)", 1, "Arka yuz, ayni yuzden lehim"],
        ["R1,R2", "47 ohm 1/4 W eksenel direnc (bacaklar 12.7 mm aralikla bukulur)", 2, "On yuz"],
        [",".join(j["ref"] for j in jumpers), "Kopru teli: 0.6 mm kalayli bakir tel (direnc bacagi da olur)",
         len(jumpers), "On yuz, toplam ~16 cm"],
        ["PCB", "FR4 tek yuz bakir plaket 1.6 mm, 150x150 mm'ye kesilir (20x20 cm plaketten)", 1, ""],
    ]
    with open(os.path.join(OUT, f"{NAME}_BOM.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Referans", "Parca", "Adet", "Not"])
        w.writerows(rows)
    with open(os.path.join(OUT, f"{NAME}_kopruler.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Kopru", "Net", "Uzunluk_mm", "Uc1_x", "Uc1_y", "Uc2_x", "Uc2_y", "Not"])
        for j in jumpers:
            note = f'{j["under"]} govdesinin altinda: modulden ONCE takin' if j.get("under") else ""
            w.writerow([j["ref"], j["net"], f'{math.dist(j["a"], j["b"]):.1f}',
                        f'{j["a"][0]:.2f}', f'{j["a"][1]:.2f}', f'{j["b"][0]:.2f}', f'{j["b"][1]:.2f}', note])


def write_firmware_pins():
    gp = lambda net: assigned[net]["gpio"]
    sd = [gp(f"SD{k}") for k in range(8)]
    path = os.path.join(HERE, "..", "firmware", "src", "board_1s.h")
    txt = f"""// OTOMATIK URETILDI: hardware/gen_pcb_inmp441_1s.py - elle degistirmeyin.
// Tek yuzlu INMP441 kartinin (yerel baski) ESP32-S3 pinleri. Derleme: -DD4_BOARD_1S
#pragma once
#define D4_PIN_BCLK {gp('BCLK_MCU')}          // {assigned['BCLK_MCU']['ref']}-{assigned['BCLK_MCU']['num']}
#define D4_PIN_WS   {gp('WS_MCU')}          // {assigned['WS_MCU']['ref']}-{assigned['WS_MCU']['num']}
#define D4_SD_PINS {{ {', '.join(str(s) for s in sd)} }}
"""
    open(path, "w").write(txt)
    return sd


def preview(pour):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    COL = {"WS": "#d62728", "BCLK": "#1f77b4", "GND": "black", POUR: "#2ca02c"}
    fig, ax = plt.subplots(figsize=(12, 12))
    ax.add_patch(_patches(g.board_outline(), fc="#0b3d1e", ec="k")[0])
    for q in pour:
        for pp in _patches(q, fc="#c8a046", ec="none", alpha=0.45):
            ax.add_patch(pp)
    for t in tracks:
        for pp in _patches(t["geom"], fc=COL.get(t["net"], "#9467bd"), ec="none"):
            ax.add_patch(pp)
    for pd in pads:
        for pp in _patches(pd["geom"], fc=COL.get(pd["net"], "#9467bd"), ec="k", lw=0.3):
            ax.add_patch(pp)
    for t in COPPER_TEXT:
        for pp in _patches(t, fc="#c8a046", ec="none"):
            ax.add_patch(pp)
    for j in jumpers:
        ax.plot([j["a"][0], j["b"][0]], [j["a"][1], j["b"][1]], color="orange", lw=2.2)
        ax.text(j["b"][0], j["b"][1] - 1.8, j["ref"], color="orange", fontsize=8, weight="bold")
    for x, y, d in all_holes():
        ax.add_patch(plt.Circle((x, y), d / 2, fc="k", ec="none"))
    ax.set_xlim(-76, 76)
    ax.set_ylim(76, -76)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title("Tek yuzlu kart - on yuzden bakis (bakir arkada). Turuncu = on yuz koprusu", fontsize=12)
    fig.savefig(os.path.join(HERE, "pcb_inmp441_1s_preview.png"), dpi=130, bbox_inches="tight")
    plt.close("all")


def main():
    os.makedirs(OUT, exist_ok=True)
    place_modules()
    place_headers()
    place_mounts()
    build_snake()
    place_pocket_jumpers()
    place_resistors()
    build_grails()
    print(f"  GND hatti: {len(GPIECES)} parca, {sum(1 for m in mods if m.get('gstub'))}/16 modul dogrudan bagli")
    try:
        route_all()
        rip_reroute(int(os.environ.get("D4_RRR", 1)))
    except RuntimeError as e:
        print("YONLENDIRME HATASI:", e)
    finalize_headers()
    txt = place_copper_text()
    pour, n_rep = repair_pour()
    print(f"  3V3 dolgu onarim koprusu: {n_rep}")
    errors, nets = drc(pour)
    errors += check_geometry()
    if os.environ.get("D4_OUT"):                     # parametre taramasi icin ara durum
        import pickle
        with open(os.path.join(OUT, "_state.pkl"), "wb") as f:
            pickle.dump(dict(pads=pads, tracks=tracks, jumpers=jumpers, holes=holes, npth=npth,
                             mods=mods, pour=pour), f)
    print(f"kopru: {len(jumpers)}  yol: {len(tracks)}  ped: {len(pads)}  dolgu parca: {len(pour)}")
    for e in errors[:40]:
        print("  ", e)
    print("DRC:", "temiz" if not errors else f"{len(errors)} hata")
    vparts = len(nets.get(POUR, {}))
    print(f"SONUC kopru={len(jumpers)} vparca={vparts} hata={len(errors)}")
    if os.environ.get("D4_OUT") or errors:
        if errors:
            print("DRC hatasi var - uretim dosyalari yazilmadi")
            sys.exit(1)
        return
    renumber_jumpers()
    zp = write_gerbers(pour)
    pdf = write_pdf(pour)
    asm = write_assembly(pour)
    write_bom()
    sd = write_firmware_pins()
    preview(pour)
    nh = len(all_holes()) - len(npth)
    print(f"Bakir yazi: {txt}")
    print(f"Delik: {nh} x 1.0 mm + {len(npth)} x {MOUNT_D} mm (montaj)")
    print(f"Pinler: BCLK=IO{assigned['BCLK_MCU']['gpio']} WS=IO{assigned['WS_MCU']['gpio']} SD0-7=IO{sd}")
    print("Dosyalar:", pdf, asm, zp, sep="\n  ")


if __name__ == "__main__":
    main()
