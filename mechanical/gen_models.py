#!/usr/bin/env python3
"""Drone4x4 3B baski parcalari (parametrik, CadQuery).

    pip install cadquery
    python3 mechanical/gen_models.py        # mechanical/stl/*.stl ve *.step yazar

Parcalar (hepsi 220x220 tablaya sigar, desteksiz basilir):
  back_case      Arka kasa: PCB (veya prototip plakasi) ustune oturur, ESP32'yi korur,
                 tabaninda 1/4"-20 tripod somunu yuvasi ve iki yanda USB kablo yarigi var.
  front_frame    On cerceve: ruzgar sungerini / kumasi mikrofonlarin onunde tutar.
  proto_plate    Prototip plakasi: 16 adet INMP441 modulunu PCB ile ayni 40 mm izgarada
                 tutar (PCB gelene kadar ayni kasa ve ayni yazilimla calisilir).

Koordinatlar: X/Y kart duzlemi (hardware/gen_pcb.py ile ayni), Z kalinlik yonu.
Parcalar X ve Y'de simetriktir; ayna goruntusu sorunu olmaz.
"""
import os

import cadquery as cq

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl")

# ---- PCB ile ortak olculer (hardware/gen_pcb.py) ----
BOARD = 150.0
CORNER_R = 4.0
PITCH = 40.0
GRID = [-1.5 * PITCH, -0.5 * PITCH, 0.5 * PITCH, 1.5 * PITCH]
MOUNT = 69.0
PCB_T = 1.6

# ---- baski ayarlari ----
FIT = 0.5            # PCB cevresindeki bosluk
WALL = 2.4
FLOOR = 2.4
M3_CLEAR = 3.4
M3_NUT_AF, M3_NUT_H = 5.7, 2.6          # M3 somun (anahtar agzi 5.5 + tolerans)
TRIPOD_AF, TRIPOD_H, TRIPOD_D = 11.4, 6.0, 6.8   # 1/4"-20 somun: AA 7/16" = 11.1 mm

# ---- arka kasa ----
DEPTH = 24.0         # PCB arka yuzu ile kasa tabani arasi (soket 8.5 + DevKitC ~6 + pay)
POST_D = 9.0
SLOT_W, SLOT_H = 16.0, 14.0             # USB kablo yarigi

# ---- INMP441 tasiyici kart (hardware/gen_pcb_inmp441.py) ----
# DevKitC orada moduller arasina kaydirildi: merkezi y = 21.2 (klon) / 19.9 (orijinal).
# Yariklar her iki yanda ve y'nin iki isaretinde: kasa ters takilsa da USB yarigi denk gelir.
USB_Y_INMP = 20.6
SLOT_W_INMP = 18.0
MOD_H = 6.0          # modulun on yuzden yuksekligi: header plastigi 2.5 + modul 1.6 + lehim ~1.5
FOAM_T = 6.0         # cercevenin icine konan akustik sunger kalinligi
TOP_T = 3.0          # cerceve on plakasi
UNDER_HEAD = 3.0     # civata basinin altinda kalan plastik (M3x30 yetsin diye)
BOSS_D = 9.0         # kose civata kolonu; M16 modul kenarina ~0.8 mm kalir
WIN_INMP = 2 * (GRID[3] + 7.1 + 1.0)    # modullerin 1 mm disina kadar acik pencere (136 mm)
RIM_W = 3.5          # PCB kenarina oturan duvar (moduller +-67.1'e kadar uzanir)

# ---- prototip plakasi (INMP441 modulu) ----
PLATE_T = 3.0
MODULE_D = 14.6      # yuvarlak INMP441 modul capi + bosluk (kare modulde koseden koseye)
MODULE_POCKET = 1.2
PORT_D = 2.0


def rounded_rect(size, r):
    return cq.Workplane("XY").rect(size, size).extrude(1).edges("|Z").fillet(r).faces("<Z").wires().toPending()


def slab(size, r, h, z0=0.0):
    return cq.Workplane("XY").workplane(offset=z0).rect(size, size).extrude(h).edges("|Z").fillet(r)


def corners():
    return [(sx * MOUNT, sy * MOUNT) for sx in (-1, 1) for sy in (-1, 1)]


def back_case(slot_ys=(0.0,), slot_w=SLOT_W):
    """Z=0 kasa dis tabani, Z yukari = karta dogru. PCB arka yuzu Z = FLOOR + DEPTH.
    slot_ys: USB yariklarinin y konumlari (her iki X duvarinda)."""
    outer = BOARD + 2 * (FIT + WALL)
    top = FLOOR + DEPTH + PCB_T                     # duvar ust kenari PCB on yuzuyle ayni hizada
    body = slab(outer, CORNER_R + FIT + WALL, top)
    cavity = slab(BOARD + 2 * FIT, CORNER_R + FIT, top, z0=FLOOR)
    body = body.cut(cavity)

    # kose direkleri: PCB bunlarin ustune oturur; M3x30 civata onden gecer, somun tabanda
    posts = (cq.Workplane("XY").workplane(offset=FLOOR).pushPoints(corners())
             .circle(POST_D / 2).extrude(DEPTH))
    # direkleri duvara baglayan dolgu (koseye kadar)
    for x, y in corners():
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
        fill = (cq.Workplane("XY").workplane(offset=FLOOR)
                .center(x + sx * 3.2, y + sy * 3.2).rect(6.4 + POST_D / 2, 6.4 + POST_D / 2).extrude(DEPTH))
        posts = posts.union(fill)
    inner = slab(BOARD + 2 * FIT, CORNER_R + FIT, DEPTH, z0=FLOOR)
    body = body.union(posts.intersect(inner))
    body = body.cut(cq.Workplane("XY").pushPoints(corners()).circle(M3_CLEAR / 2).extrude(top))
    body = body.cut(cq.Workplane("XY").pushPoints(corners()).polygon(6, M3_NUT_AF / 0.866).extrude(M3_NUT_H + 0.6))

    # tripod: tabanin ortasinda icten somun yuvasi
    boss_h = FLOOR + TRIPOD_H + 0.8
    body = body.union(cq.Workplane("XY").circle(12).extrude(boss_h))
    body = body.cut(cq.Workplane("XY").circle(TRIPOD_D / 2).extrude(boss_h))
    body = body.cut(cq.Workplane("XY").workplane(offset=boss_h - TRIPOD_H)
                    .polygon(6, TRIPOD_AF / 0.866).extrude(TRIPOD_H))

    # USB kablosu icin +-X duvarlarinda ustten acik yariklar (DevKitC'nin USB ucu +X'te)
    for sx in (-1, 1):
        for sy in slot_ys:
            body = body.cut(cq.Workplane("XY").workplane(offset=top - SLOT_H)
                            .center(sx * (outer / 2 - WALL / 2 - FIT / 2), sy)
                            .rect(WALL + FIT + 2, slot_w).extrude(SLOT_H))
    # tabanda havalandirma / ses bosaltma delikleri (kasa ici rezonansi azaltir)
    vents = [(x, y) for x in (-45, -15, 15, 45) for y in (-45, 45)] + [(x, 0) for x in (-45, 45)]
    body = body.cut(cq.Workplane("XY").pushPoints(vents).slot2D(18, 4).extrude(FLOOR))
    return body


def front_frame():
    """PCB on yuzune oturan cerceve; altina 5-10 mm akustik sunger / ruzgar kumasi sikistirilir."""
    outer = BOARD + 2 * (FIT + WALL)
    t = 3.0
    f = slab(outer, CORNER_R + FIT + WALL, t)
    win = 2 * (GRID[3] + 5.0)                        # mikrofonlarin 5 mm disina kadar acik
    f = f.cut(slab(win, 6.0, t))
    f = f.cut(cq.Workplane("XY").pushPoints(corners()).circle(M3_CLEAR / 2).extrude(t))
    # ince izgara: sungeri tutar, sesi engellemez (cubuklar mikrofon hizasindan gecmez)
    for off in (-PITCH, 0.0, PITCH):
        f = f.union(cq.Workplane("XY").center(off, 0).rect(2.0, win + 2).extrude(1.2))
        f = f.union(cq.Workplane("XY").center(0, off).rect(win + 2, 2.0).extrude(1.2))
    return f


def front_frame_inmp441():
    """INMP441 tasiyici kart icin on cerceve. Z=0 dis on yuz (tablaya bu yuz gelir, desteksiz);
    Z yukari = karta dogru. Duvar ve kose kolonlari PCB on yuzune oturur; icteki
    MOD_H + FOAM_T yuksekligindeki bosluga sunger konur ve modullerin ustune hafifce basar."""
    outer = BOARD + 2 * (FIT + WALL)
    rim_h = MOD_H + FOAM_T
    ft = TOP_T + rim_h
    f = slab(outer, CORNER_R + FIT + WALL, ft)
    # ic bosluk: PCB kenarindan RIM_W iceride
    inner = BOARD - 2 * RIM_W
    f = f.cut(slab(inner, CORNER_R, rim_h, z0=TOP_T))
    # kose kolonlari (civata buradan gecer)
    f = f.union(cq.Workplane("XY").workplane(offset=TOP_T).pushPoints(corners())
                .circle(BOSS_D / 2).extrude(rim_h))
    # on pencere + sungeri tutan izgara (cubuklar mikrofon hizasindan gecmez)
    f = f.cut(slab(WIN_INMP, 6.0, TOP_T))
    for off in (-PITCH, 0.0, PITCH):
        f = f.union(cq.Workplane("XY").center(off, 0).rect(2.0, WIN_INMP + 2).extrude(1.2))
        f = f.union(cq.Workplane("XY").center(0, off).rect(WIN_INMP + 2, 2.0).extrude(1.2))
    # M3 delik + on yuzden havsa (bas gomulur, M3x30 yeter)
    f = f.cut(cq.Workplane("XY").pushPoints(corners()).circle(M3_CLEAR / 2).extrude(ft))
    f = f.cut(cq.Workplane("XY").pushPoints(corners()).circle(6.4 / 2).extrude(ft - UNDER_HEAD))
    return f


def proto_plate():
    """Z=0 on yuz (ses tarafi). Modul cepleri arka yuzde (Z = PLATE_T)."""
    p = slab(BOARD, CORNER_R, PLATE_T)
    pts = [(x, y) for x in GRID for y in GRID]
    p = p.cut(cq.Workplane("XY").pushPoints(pts).circle(PORT_D / 2).extrude(PLATE_T))
    p = p.cut(cq.Workplane("XY").workplane(offset=PLATE_T - MODULE_POCKET)
              .pushPoints(pts).circle(MODULE_D / 2).extrude(MODULE_POCKET))
    # on yuzde port agzina havsa: ince plaka deliginin tup rezonansini azaltir
    p = p.cut(cq.Workplane("XY").pushPoints(pts).circle(PORT_D / 2 + 1.0).extrude(1.0, taper=45))
    p = p.cut(cq.Workplane("XY").pushPoints(corners()).circle(M3_CLEAR / 2).extrude(PLATE_T))
    # kablo demeti icin kablo bagi delikleri (her mikrofonun yaninda)
    ties = [(x + 11, y + d) for x in GRID for y in GRID for d in (-3, 3)]
    p = p.cut(cq.Workplane("XY").pushPoints(ties).rect(1.6, 3.2).extrude(PLATE_T))
    # ortada breadboard / DevKitC icin 4 adet M3 delik (60 x 30 mm)
    p = p.cut(cq.Workplane("XY").pushPoints([(sx * 30, sy * 15) for sx in (-1, 1) for sy in (-1, 1)])
              .circle(M3_CLEAR / 2).extrude(PLATE_T))
    return p


def main():
    os.makedirs(OUT, exist_ok=True)
    parts = (
        ("back_case", back_case),
        ("front_frame", front_frame),
        ("proto_plate", proto_plate),
        ("back_case_inmp441", lambda: back_case((-USB_Y_INMP, USB_Y_INMP), SLOT_W_INMP)),
        ("front_frame_inmp441", front_frame_inmp441),
    )
    only = set(os.environ.get("PARTS", "").split(",")) - {""}
    for name, fn in parts:
        if only and name not in only:
            continue
        solid = fn()
        cq.exporters.export(solid, os.path.join(OUT, f"{name}.stl"), tolerance=0.05, angularTolerance=0.2)
        cq.exporters.export(solid, os.path.join(OUT, f"{name}.step"))
        bb = solid.val().BoundingBox()
        vol = solid.val().Volume() / 1000.0
        print(f"{name:12s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:5.1f} mm, {vol:6.1f} cm3 "
              f"(~{vol * 1.24 * 0.45:.0f} g PLA, %20 dolgu varsayimi), gecerli={solid.val().isValid()}")


if __name__ == "__main__":
    main()
