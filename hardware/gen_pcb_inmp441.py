#!/usr/bin/env python3
"""Drone4x4 - INMP441 modul tasiyici PCB (dizgisiz, tamamen delikli parca).

16 adet hazir INMP441 modulu 4x4, 40 mm aralikla bu karta lehimlenir; ESP32-S3-DevKitC-1
arkadaki disi header'lara takilir. Kartta SMD parca yok: dizgi, stencil, LCSC gerekmez.
Tum baglantilar (BCLK, WS, 8 SD hatti, 3V3, GND, her modulun L/R secimi) kart uzerindedir.

    python3 hardware/gen_pcb_inmp441.py      # hardware/production_inmp441/ altina yazar

DRC, Gerber yazici ve GND dolgu gen_pcb.py'den gelir; bu betik sadece yerlesimi ve yollari tanimlar.
Koordinatlar gen_pcb.py ile ayni: ON yuze bakarken x saga, y asagi, orijin kart merkezi, mm.

Montaj:
  ON yuz  : 16 INMP441 modulu. Modulun ses deligi olan (yazili) yuzu disari, metal kapakli
            mikrofon karta bakar; modul, erkek header'in plastigi uzerinde ~2.5 mm yukarida durur.
            Pinler karttan gecer, ARKA yuzde lehimlenir.
  ARKA yuz: ESP32-S3-DevKitC-1 icin 2 x 1x22 disi header, R1/R2 (47 ohm, 1/4 W).

Mikrofon numaralari, SD hatlari, L/R secimi ve GPIO'lar ICS-43434 kartiyla (gen_pcb.py) birebir
aynidir; firmware ve array_geometry.json degismeden kullanilir.
"""
import csv
import json
import os
import sys

import gen_pcb as g
from gen_pcb import GRID, J1_NAMES, PITCH, SD_MAP, W_PWR, W_SIG, add_th, add_track, add_via, circle, hdr_x, \
    silk_line, silk_text

HERE = os.path.dirname(os.path.abspath(__file__))
g.OUT = OUT = os.path.join(HERE, "production_inmp441")
g.NAME = NAME = "drone4x4_inmp441"

# ----------------------------------------------------------------------------
# INMP441 modulu (yaygin yuvarlak siyah modul: 2 sira x 3 pin, 2.54 mm adim)
# ----------------------------------------------------------------------------
MOD_ROW = 7.62           # iki pin sirasi arasi (olculen ~8 mm -> 0.3")
MOD_P = 2.54             # sira icindeki pin adimi
MOD_D = 14.2             # serigrafi cercevesi (modul capi)
MOD_PAD, MOD_DRILL = 1.70, 1.00
A = MOD_ROW / 2

# Pin konumlari: modulun YAZILI yuzune (ses deligi tarafi) karttan disari bakarken.
# Urun fotografindan (modulun bir sirasi "GND VDD SD", karsi sirasi "L/R WS SCK"; GND<->L/R,
# VDD<->WS, SD<->SCK karsilikli). Kartta modul 90 derece dondurulmus: siralar dikey.
MOD_PINS = {
    "LR":  (-A, -MOD_P), "WS":  (-A, 0.0), "SCK": (-A, +MOD_P),
    "GND": (+A, -MOD_P), "VDD": (+A, 0.0), "SD":  (+A, +MOD_P),
}
PIN_NUM = {"LR": "1", "WS": "2", "SCK": "3", "GND": "4", "VDD": "5", "SD": "6"}

# Satir boyunca F.Cu yatay hat ofsetleri (modul merkezine gore) ve arka yuz cikis ofseti
Y_VDD, Y_WS, Y_BCLK, Y_SD = -5.0, -6.4, 5.0, 6.4
STUB = 5.2

# ESP32-S3-DevKitC-1: moduller arasindaki serit icinde (ICS kartina gore +21.2 mm kaydirildi).
# Sira araliklari ve pin sirasi gen_pcb.py ile ayni: J2 = J1 + 25.40 (klon), J2B = J1 + 22.86 (orijinal).
J1_Y = 8.50
J2_Y = J1_Y + 25.40
J2B_Y = J1_Y + 22.86
PIN_WS, PIN_BCLK = 15, 16
TRUNK_X = {"+3V3": -40.0, "WS": 40.0, "BCLK": 42.0}     # B.Cu dikey ana hatlar

R_X0, R_X1 = 16.0, 26.16                                 # 47R, 1/4 W eksenel, 10.16 mm
R_Y = {"BCLK": 5.0, "WS": 1.5}
R_PAD, R_DRILL = 1.70, 0.90

mods = []


def place_module(row, col, sd_k, is_right):
    idx = row * 4 + col + 1
    ref = f"M{idx}"
    cx, cy = GRID[col], GRID[row]
    sd = f"SD{sd_k}"
    nets = {"LR": "+3V3" if is_right else "GND", "WS": "WS", "SCK": "BCLK",
            "SD": sd, "VDD": "+3V3", "GND": "GND"}
    P = {}
    for name, (dx, dy) in MOD_PINS.items():
        P[name] = (cx + dx, cy + dy)
        add_th(ref, PIN_NUM[name], nets[name], *P[name], d=MOD_PAD, drill=MOD_DRILL)

    # arka yuz cikislari -> F.Cu satir hatlarina via
    x, y = P["VDD"]
    add_track("+3V3", "B", [(x, y), (cx + STUB, y), (cx + STUB, cy + Y_VDD)], W_PWR)
    add_via("+3V3", cx + STUB, cy + Y_VDD)
    x, y = P["SD"]
    add_track(sd, "B", [(x, y), (x, cy + Y_SD)])
    add_via(sd, x, cy + Y_SD)
    x, y = P["WS"]
    add_track("WS", "B", [(x, y), (cx - STUB, y), (cx - STUB, cy + Y_WS)])
    add_via("WS", cx - STUB, cy + Y_WS)
    x, y = P["SCK"]
    add_track("BCLK", "B", [(x, y), (x, cy + Y_BCLK)])
    add_via("BCLK", x, cy + Y_BCLK)
    if is_right:                                  # sag kanal: L/R -> 3V3 (sol kanal: GND dolgusu)
        x, y = P["LR"]
        add_track("+3V3", "B", [(x, y), (x, cy + Y_VDD)])
        add_via("+3V3", x, cy + Y_VDD)

    # on serigrafi: modul cercevesi, numara + kanal, pin adlari
    g.silk["F"].append(circle(cx, cy, MOD_D, 48).difference(circle(cx, cy, MOD_D - 0.3, 48)))
    silk_text("F", f"M{idx} {'R' if is_right else 'L'}", 1.3, cx, cy - MOD_D / 2 - 1.3)
    for name, (dx, dy) in MOD_PINS.items():
        silk_text("F", name, 0.75, cx + dx * 0.47, cy + dy)
    mods.append(dict(name=f"M{idx}", row=row, col=col, x=cx, y=cy, sd=sd_k,
                     lr="R" if is_right else "L", ch=2 * sd_k + (1 if is_right else 0)))


def build():
    sd_of = {(r, s): k for k, (r, s, _) in enumerate(SD_MAP)}
    for row in range(4):
        for col in range(4):
            side = "L" if col < 2 else "R"
            place_module(row, col, sd_of[(row, side)], is_right=(col in (1, 2)))

    # ---- satir hatlari (F.Cu) + dikey ana hatlar (B.Cu) ----
    for net, dy, w in (("+3V3", Y_VDD, W_PWR), ("WS", Y_WS, W_SIG), ("BCLK", Y_BCLK, W_SIG)):
        for row in range(4):
            y = GRID[row] + dy
            xs = [v["x"] for v in g.vias if v["net"] == net and abs(v["y"] - y) < 1e-6] + [TRUNK_X[net]]
            add_track(net, "F", [(min(xs), y), (max(xs), y)], w)
            add_via(net, TRUNK_X[net], y)
        add_track(net, "B", [(TRUNK_X[net], GRID[0] + dy), (TRUNK_X[net], GRID[3] + dy)], w)

    # ---- DevKitC soketleri ----
    j1 = {1: "+3V3", 2: "+3V3", PIN_WS: "WS_MCU", PIN_BCLK: "BCLK_MCU", 22: "GND"}
    for k, (_, _, pin) in enumerate(SD_MAP):
        j1[pin] = f"SD{k}"
    for n in range(1, g.HDR_N + 1):
        add_th("J1", str(n), j1.get(n), hdr_x(n), J1_Y)
        gnd = "GND" if n in (1, 21, 22) else None
        add_th("J2", str(n), gnd, hdr_x(n), J2_Y)
        add_th("J2B", str(n), gnd, hdr_x(n), J2B_Y)
    add_track("+3V3", "B", [(hdr_x(2), J1_Y), (hdr_x(1), J1_Y), (TRUNK_X["+3V3"], J1_Y)], 0.4)

    # ---- BCLK / WS seri direncleri (delikli) ----
    for ref, net, pin in (("R1", "BCLK", PIN_BCLK), ("R2", "WS", PIN_WS)):
        y = R_Y[net]
        add_th(ref, "1", f"{net}_MCU", R_X0, y, d=R_PAD, drill=R_DRILL)
        add_th(ref, "2", net, R_X1, y, d=R_PAD, drill=R_DRILL)
        add_track(f"{net}_MCU", "F", [(hdr_x(pin), J1_Y), (hdr_x(pin), y), (R_X0, y)])
        silk_line("B", [(R_X0 + 2.0, y - 0.9), (R_X1 - 2.0, y - 0.9), (R_X1 - 2.0, y + 0.9),
                        (R_X0 + 2.0, y + 0.9), (R_X0 + 2.0, y - 0.9)], 0.15)
        silk_text("B", f"{ref} 47R", 0.9, (R_X0 + R_X1) / 2, y)
    add_track("BCLK", "F", [(R_X1, R_Y["BCLK"]), (TRUNK_X["BCLK"], R_Y["BCLK"])])
    add_via("BCLK", TRUNK_X["BCLK"], R_Y["BCLK"])
    add_track("WS", "B", [(R_X1, R_Y["WS"]), (TRUNK_X["WS"], R_Y["WS"])])

    # ---- SD hatlari: F.Cu'da cift boyunca yatay, B.Cu'da J1 pinine dikey ----
    for k, (row, side, pin) in enumerate(SD_MAP):
        net = f"SD{k}"
        y = GRID[row] + Y_SD
        xp = hdr_x(pin)
        crosses_j2 = row == 3                      # J2/J2B siralarinin pinleri arasindan gecer
        xv = xp + 1.27 if crosses_j2 else xp
        x_out = GRID[0] + A if side == "L" else GRID[3] + A
        add_track(net, "F", [(x_out, y), (xv, y)])
        add_via(net, xv, y)
        if crosses_j2:
            add_track(net, "B", [(xv, y), (xv, J2B_Y - 2.09), (xp, J2B_Y - 3.36), (xp, J1_Y)])
        else:
            add_track(net, "B", [(xv, y), (xp, J1_Y)])

    # ---- montaj delikleri ----
    for sx in (-1, 1):
        for sy in (-1, 1):
            g.npth.append((sx * g.MOUNT, sy * g.MOUNT, 3.2))
            g.keepouts.append(circle(sx * g.MOUNT, sy * g.MOUNT, 7.0))
            for s in "FB":
                g.mask_extra[s].append(circle(sx * g.MOUNT, sy * g.MOUNT, 3.4))

    # ---- serigrafi ----
    silk_text("F", "DRONE4x4  INMP441 CARRIER  v1.1", 2.2, 0, -70.6)
    silk_text("F", "FRONT - modules here, sound hole side up   pitch 40 mm", 1.5, 0, 71.0)
    cy_esp = (J1_Y + J2_Y) / 2
    silk_text("B", "ESP32-S3-DevKitC-1", 1.8, 0, cy_esp)
    silk_text("B", "J1", 1.2, -20.5, J1_Y + 2.2)
    silk_text("B", "1", 1.2, hdr_x(1) - 2.2, J1_Y)
    silk_text("B", "ANT", 1.4, -31.0, cy_esp, rot=90)
    silk_text("B", "USB", 1.4, 31.0, cy_esp, rot=90)
    silk_text("B", "ORIG 22.86", 1.0, 34.6, J2B_Y - 0.3)
    silk_text("B", "CLONE 25.40", 1.0, 35.0, J2_Y + 0.6)
    silk_text("B", "3V3", 1.0, -29.6, J1_Y - 2.2)
    silk_text("B", "GND", 1.0, 29.8, J1_Y - 2.2)
    silk_text("B", "DRONE4x4 INMP441 CARRIER v1.1  BACK", 1.8, 0, 44.0)
    silk_text("B", "BCLK=IO10 WS=IO9  SD0-7=IO6,7,15,16,17,18,8,11", 1.2, 0, 47.5)


# ----------------------------------------------------------------------------
def check_geometry():
    """Mikrofon konumlari/kanallari array_geometry.json ile ayni olmali (yazilim degismesin)."""
    with open(os.path.join(HERE, "array_geometry.json")) as f:
        ref = {c["ch"]: c for c in json.load(f)["channels"]}
    errs = []
    for m in mods:
        c = ref[m["ch"]]
        if (c["mic"], c["sd"], c["lr"]) != (m["name"], m["sd"], m["lr"]) or \
                abs(c["x"] - m["x"] / 1000) > 1e-6 or abs(c["y"] + m["y"] / 1000) > 1e-6:
            errs.append(f"kanal {m['ch']}: {m} != {c}")
    return errs


def write_bom():
    head = ["Designator", "Value", "Description", "Quantity", "Note"]
    rows = [
        [",".join(f"M{i}" for i in range(1, 17)), "INMP441 modul",
         "I2S MEMS mikrofon modulu, 2x3 pin 2.54 mm, sira arasi 7.62 mm", 16,
         "On yuz; modulle gelen erkek header ile, arkadan lehim"],
        ["J1,J2", "1x22 disi header 2.54 mm", "ESP32-S3-DevKitC-1 soketi (J2 yerine J2B: orijinal kart)", 2,
         "Arka yuz; 1x40 disi header'dan kesilir"],
        ["R1,R2", "47R 1/4W", "Eksenel direnc, BCLK/WS seri sonlandirma (47-100 ohm olur)", 2, "Arka yuz"],
    ]
    with open(os.path.join(OUT, f"{NAME}_BOM.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def preview(pours):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import PathPatch
    from matplotlib.path import Path

    def patch(geom, **kw):
        out = []
        for poly in g.polys_of(geom):
            verts, codes = [], []
            for ring in [poly.exterior, *poly.interiors]:
                c = list(ring.coords)
                verts += c
                codes += [Path.MOVETO] + [Path.LINETO] * (len(c) - 2) + [Path.CLOSEPOLY]
            out.append(PathPatch(Path(verts, codes), **kw))
        return out

    def draw(ax, L, mirror):
        ax.add_patch(patch(g.board_outline(), fc="#0b3d1e", ec="k", lw=0.5)[0])
        col = "#c8a046" if L == "F" else "#4a90d9"
        for p_ in pours[L]:
            for p in patch(p_, fc=col, ec="none", alpha=0.35):
                ax.add_patch(p)
        for net, geom, _ in g.on_layer(L):
            for p in patch(geom, fc=col, ec="none"):
                ax.add_patch(p)
        for s in g.silk[L]:
            for p in patch(s, fc="white", ec="none"):
                ax.add_patch(p)
        for x, y, d in g.pth + g.npth:
            ax.add_patch(plt.Circle((x, y), d / 2, fc="k", ec="none"))
        ax.set_xlim((76, -76) if mirror else (-76, 76))
        ax.set_ylim(76, -76)
        ax.set_aspect("equal")
        ax.axis("off")

    fig, axs = plt.subplots(1, 2, figsize=(24, 12))
    draw(axs[0], "F", False)
    axs[0].set_title("ON YUZ - INMP441 modulleri burada (ses deligi disari)", fontsize=14)
    draw(axs[1], "B", True)
    axs[1].set_title("ARKA YUZ - arkadan bakis: ESP32-S3 soketi, R1/R2", fontsize=14)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "pcb_inmp441_preview.png"), dpi=150)

    fig, ax = plt.subplots(figsize=(10, 8))
    draw(ax, "F", False)
    ax.set_xlim(-32, -8)
    ax.set_ylim(-8, -32)
    ax.axis("on")
    ax.set_title("M6 (sag kanal, L/R=3V3) - on yuz, mm")
    fig.savefig(os.path.join(HERE, "pcb_inmp441_cell.png"), dpi=150)
    plt.close("all")


def main():
    os.makedirs(OUT, exist_ok=True)
    build()
    pours, n_stitch = g.make_pours()
    g.prune_pours(pours)
    errors, nets = g.drc(pours)
    errors += check_geometry()
    if errors:
        print(f"DRC: {len(errors)} HATA - dosya uretilmedi")
        for e in errors[:60]:
            print("  ", e)
        sys.exit(1)
    files, zpath = g.write_gerbers(pours)
    # dizgi yok: bos krem lehim katmanlarini cikar
    import zipfile
    files = [f for f in files if "_Paste" not in f]
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for p in files:
            z.write(p, os.path.basename(p))
    for f in os.listdir(OUT):
        if "_Paste" in f:
            os.remove(os.path.join(OUT, f))
    write_bom()
    preview(pours)

    netcount = {}
    for p in g.pads:
        if not p["net"].startswith("NC"):
            netcount[p["net"]] = netcount.get(p["net"], 0) + 1
    print(f"Kart: {g.BOARD:.0f} x {g.BOARD:.0f} mm, 2 kat, SMD parca yok")
    print(f"Delikli ped: {len(g.pads)} | yol: {len(g.tracks)} | via: {len(g.vias)} ({n_stitch} GND dikis)")
    print("Netler:", ", ".join(f"{k}({v})" for k, v in sorted(netcount.items())))
    print(f"Gerber zip: {zpath} ({os.path.getsize(zpath) / 1024:.0f} kB)")
    print("DRC: temiz (aciklik >= %.2f mm, tum netler bagli, kisa devre yok); mikrofon geometrisi "
          "array_geometry.json ile ayni" % g.CLR)


if __name__ == "__main__":
    main()
