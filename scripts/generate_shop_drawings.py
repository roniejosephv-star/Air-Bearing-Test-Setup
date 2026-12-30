#!/usr/bin/env python3
"""
Generate CAD-grade 2D orthographic shop drawings (300 DPI PNG sheets + combined PDF)
and consolidated vendor RFQ CSV directly from `spec/staride_ssot.yaml`,
`bom/bom_procurement.json`, and `fabrication/fab_manifest.json`.

Outputs:
  - fabrication/drawings/sheet1_robot_sled_plate.png
  - fabrication/drawings/sheet2_target_sled_and_funnel.png
  - fabrication/drawings/sheet3_cassette_thandle_airbearing.png
  - fabrication/drawings/sheet4_table_layout_and_bom.png
  - fabrication/drawings/Staride_1G_POC_Shop_Drawings.pdf
  - fabrication/vendor_rfq_lineitems.csv
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Tuple

import yaml
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
SSOT = yaml.safe_load((ROOT / "spec" / "staride_ssot.yaml").read_text(encoding="utf-8"))
BOM = json.loads((ROOT / "bom" / "bom_procurement.json").read_text(encoding="utf-8"))
FAB = json.loads((ROOT / "fabrication" / "fab_manifest.json").read_text(encoding="utf-8"))
OUT_DIR = ROOT / "fabrication" / "drawings"

# Landscape A3-like canvas @ crisp resolution (2400 x 1700 px)
W, H = 2400, 1700
BG = (248, 250, 252)
INK = (15, 23, 42)
BLUE = (29, 78, 216)
MUTED = (71, 85, 105)
DIM = (185, 28, 28)
FILL_ALU = (226, 232, 240)
FILL_POCKET = (203, 213, 225)
FILL_DARK = (51, 65, 85)
FILL_BRASS = (234, 179, 8)
FILL_PLA = (219, 234, 254)
GRID = (226, 232, 240)


def load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    candidates = (
        [r"C:\Windows\Fonts\consolab.ttf", r"C:\Windows\Fonts\arialbd.ttf"]
        if bold
        else [r"C:\Windows\Fonts\consola.ttf", r"C:\Windows\Fonts\arial.ttf"]
    )
    for p in candidates:
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


F_TITLE = load_font(34, True)
F_SUB = load_font(22, True)
F_BODY = load_font(19, False)
F_SMALL = load_font(16, False)
F_DIM = load_font(18, True)


def new_sheet(sheet_no: int, total: int, title: str, part_ref: str) -> Tuple[Image.Image, ImageDraw.ImageDraw]:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    # Subtle engineering grid
    for gx in range(80, W - 40, 80):
        d.line([(gx, 40), (gx, H - 180)], fill=GRID, width=1)
    for gy in range(80, H - 180, 80):
        d.line([(40, gy), (W - 40, gy)], fill=GRID, width=1)
    # Outer drawing border
    d.rectangle([32, 32, W - 32, H - 32], outline=INK, width=4)
    d.rectangle([42, 42, W - 42, H - 42], outline=INK, width=1)
    # Header bar
    d.rectangle([42, 42, W - 42, 114], fill=(15, 23, 42))
    d.text((68, 59), f"STARIDE 1-G AIR-BEARING POC — {title}", fill=(248, 250, 252), font=F_TITLE)
    d.text((W - 420, 66), f"SHEET {sheet_no} / {total}   |   UNITS: mm", fill=(125, 211, 252), font=F_SUB)
    # Title block bottom-right
    tb = [W - 960, H - 172, W - 42, H - 42]
    d.rectangle(tb, fill=(241, 245, 249), outline=INK, width=3)
    d.line([(tb[0], tb[1] + 54), (tb[2], tb[1] + 54)], fill=INK, width=2)
    d.line([(tb[0] + 460, tb[1] + 54), (tb[0] + 460, tb[3])], fill=INK, width=2)
    d.text((tb[0] + 18, tb[1] + 13), f"PART / ASSY: {part_ref}", fill=INK, font=F_SUB)
    d.text((tb[0] + 18, tb[1] + 66), "GENERAL TOL: ±0.10 mm  |  FLATNESS: <= 0.05 mm", fill=INK, font=F_SMALL)
    d.text((tb[0] + 18, tb[1] + 94), "THIRD-ANGLE PROJ.  |  DO NOT SCALE DRAWING", fill=MUTED, font=F_SMALL)
    d.text((tb[0] + 478, tb[1] + 66), "SSOT: spec/staride_ssot.yaml v2.0.0", fill=BLUE, font=F_SMALL)
    d.text((tb[0] + 478, tb[1] + 94), "REV C (COTS S102501 / S8013B06 / S8013H03)", fill=INK, font=F_SMALL)
    # Bottom-left notes box
    nb = [42, H - 172, W - 980, H - 42]
    d.rectangle(nb, fill=(255, 255, 255), outline=INK, width=2)
    d.text((nb[0] + 18, nb[1] + 12), "ENGINEERING NOTES:", fill=BLUE, font=F_SUB)
    return img, d


def dim_h(d: ImageDraw.ImageDraw, x0: float, x1: float, y: float, label: str, y_ref: float | None = None) -> None:
    if y_ref is not None:
        d.line([(x0, y_ref), (x0, y + (8 if y > y_ref else -8))], fill=DIM, width=2)
        d.line([(x1, y_ref), (x1, y + (8 if y > y_ref else -8))], fill=DIM, width=2)
    d.line([(x0, y), (x1, y)], fill=DIM, width=2)
    for px, sgn in ((x0, 1), (x1, -1)):
        d.polygon([(px, y), (px + sgn * 12, y - 6), (px + sgn * 12, y + 6)], fill=DIM)
    tw = d.textlength(label, font=F_DIM)
    mx = 0.5 * (x0 + x1)
    d.rectangle([mx - tw / 2 - 6, y - 24, mx + tw / 2 + 6, y - 2], fill=BG)
    d.text((mx - tw / 2, y - 24), label, fill=DIM, font=F_DIM)


def dim_v(d: ImageDraw.ImageDraw, y0: float, y1: float, x: float, label: str, x_ref: float | None = None) -> None:
    if x_ref is not None:
        d.line([(x_ref, y0), (x + (8 if x > x_ref else -8), y0)], fill=DIM, width=2)
        d.line([(x_ref, y1), (x + (8 if x > x_ref else -8), y1)], fill=DIM, width=2)
    d.line([(x, y0), (x, y1)], fill=DIM, width=2)
    for py, sgn in ((y0, 1), (y1, -1)):
        d.polygon([(x, py), (x - 6, py + sgn * 12), (x + 6, py + sgn * 12)], fill=DIM)
    d.rectangle([x + 8, 0.5 * (y0 + y1) - 12, x + 8 + d.textlength(label, font=F_DIM) + 8, 0.5 * (y0 + y1) + 12], fill=BG)
    d.text((x + 12, 0.5 * (y0 + y1) - 10), label, fill=DIM, font=F_DIM)


def draw_sheet1() -> Image.Image:
    img, d = new_sheet(1, 4, "ROBOT BASE SLED PLATE (CNC 6061-T6)", "robot_sled_plate_6061_mm.stl")
    # Plan view left side (scale: 3.3 px/mm)
    sc = 3.3
    cx, cy = 690, 860

    def tx(xm: float) -> float:
        return cx + xm * sc

    def ty(ym: float) -> float:
        return cy - ym * sc  # +Y up

    # Main 300x220 plate + 46 mm Pad A ear (to y=+148 mm)
    d.rectangle([tx(-150), ty(110), tx(150), ty(-110)], fill=FILL_ALU, outline=INK, width=4)
    d.rectangle([tx(-23), ty(125), tx(23), ty(100)], fill=FILL_ALU, outline=INK, width=3)
    d.ellipse([tx(-23), ty(148), tx(23), ty(102)], fill=FILL_ALU, outline=INK, width=4)
    d.line([tx(-21), ty(109), tx(21), ty(109)], fill=FILL_ALU, width=6)
    # Centerlines
    d.line([(tx(-170), ty(0)), (tx(170), ty(0))], fill=BLUE, width=1)
    d.line([(tx(0), ty(-130)), (tx(0), ty(165))], fill=BLUE, width=1)
    # Ballast pockets (88x46x3 mm deep at ±90, -58)
    for sx in (-90, 90):
        d.rectangle([tx(sx - 44), ty(-35), tx(sx + 44), ty(-81)], fill=FILL_POCKET, outline=INK, width=2)
        d.text((tx(sx - 40), ty(-37) - 22), "88x46x3 DP", fill=INK, font=F_SMALL)
    # 3x M16x2.0 tap-drill Ø14.0 thru bores for S8013H03
    pads = [("A", 0.0, 125.0), ("B", -108.25, -62.5), ("C", 108.25, -62.5)]
    for lbl, px, py in pads:
        d.ellipse([tx(px - 12.5), ty(py + 12.5), tx(px + 12.5), ty(py - 12.5)], outline=BLUE, width=2)
        d.ellipse([tx(px - 7.0), ty(py + 7.0), tx(px + 7.0), ty(py - 7.0)], fill=BG, outline=INK, width=3)
        d.text((tx(px + 15), ty(py + 12)), f"PAD {lbl}", fill=BLUE, font=F_SMALL)
    # 4x M4 SO-101 base holes (±28, -62 / -15)
    for hx in (-28, 28):
        for hy in (-62, -15):
            d.ellipse([tx(hx - 2.25), ty(hy + 2.25), tx(hx + 2.25), ty(hy - 2.25)], fill=BG, outline=INK, width=2)
    # Dimensions
    dim_h(d, tx(-150), tx(150), ty(-110) + 64, "300.0 mm", ty(-110))
    dim_h(d, tx(-23), tx(23), ty(148) - 48, "46.0 (R23 EAR)", ty(148))
    dim_h(d, tx(-108.25), tx(108.25), ty(-110) + 114, "216.5 mm (B-C SPAN)", ty(-62.5))
    dim_v(d, ty(110), ty(-110), tx(150) + 46, "220.0", tx(150))
    dim_v(d, ty(125), ty(0), tx(23) + 54, "R_tripod = 125.0", tx(23))
    dim_v(d, ty(148), ty(110), tx(-23) - 180, "+38 EAR", tx(-23))
    d.text((190, 160), "TOP PLAN VIEW (6061-T6, 8.0 mm THICK, EST. MASS 1,384 g)", fill=INK, font=F_SUB)

    # Side callout & section stackup on right side
    d.rectangle([1360, 180, 2310, 1460], fill=(255, 255, 255), outline=INK, width=2)
    d.text((1390, 200), "AIR-BEARING MOUNT STACKUP (EXACT COTS)", fill=BLUE, font=F_SUB)
    # Zoomed cross-section (14 px/mm)
    sx0, zy0, zsc = 1780, 1180, 14.0
    # Granite surface
    d.rectangle([sx0 - 300, zy0, sx0 + 300, zy0 + 48], fill=FILL_DARK, outline=INK, width=2)
    d.text((sx0 - 270, zy0 + 12), "GRADE 0 GRANITE (Z = 0.000)", fill=(255, 255, 255), font=F_SMALL)
    # S102501 bearing (Ø25 x 13 mm)
    d.rectangle([sx0 - 12.5 * zsc, zy0 - 13 * zsc, sx0 + 12.5 * zsc, zy0 - 1], fill=(30, 41, 59), outline=INK, width=3)
    d.rectangle([sx0 - 11.6 * zsc, zy0 - 1.5 * zsc, sx0 + 11.6 * zsc, zy0 - 1], fill=(100, 116, 139), outline=INK, width=1)
    # S8013B06 ball (Ø13 mm, center z = 13.51 mm)
    bc_y = zy0 - 13.51 * zsc
    d.ellipse([sx0 - 6.5 * zsc, bc_y - 6.5 * zsc, sx0 + 6.5 * zsc, bc_y + 6.5 * zsc], fill=(203, 213, 225), outline=INK, width=3)
    # Shaft (M10 x 0.75)
    d.rectangle([sx0 - 5.0 * zsc, zy0 - 40 * zsc, sx0 + 5.0 * zsc, bc_y - 3.5 * zsc], fill=(148, 163, 184), outline=INK, width=2)
    # Washer (2.3 mm @ Z=20.4..22.7)
    d.rectangle([sx0 - 9.5 * zsc, zy0 - 22.7 * zsc, sx0 + 9.5 * zsc, zy0 - 20.4 * zsc], fill=FILL_ALU, outline=INK, width=2)
    # Jam nut (16 mm AF x 4.3 mm @ Z=22.7..27.0)
    d.rectangle([sx0 - 8.0 * zsc, zy0 - 27.0 * zsc, sx0 + 8.0 * zsc, zy0 - 22.7 * zsc], fill=FILL_BRASS, outline=INK, width=2)
    # 6061-T6 plate (Z=27..35 mm) with M16x2.0 S8013H03 nut housing
    d.rectangle([sx0 - 280, zy0 - 35 * zsc, sx0 - 8.0 * zsc, zy0 - 27 * zsc], fill=FILL_ALU, outline=INK, width=3)
    d.rectangle([sx0 + 8.0 * zsc, zy0 - 35 * zsc, sx0 + 280, zy0 - 27 * zsc], fill=FILL_ALU, outline=INK, width=3)
    d.rectangle([sx0 - 8.0 * zsc, zy0 - 35.5 * zsc, sx0 + 8.0 * zsc, zy0 - 27 * zsc], fill=(71, 85, 105), outline=INK, width=2)
    # SMC KQ2L04-M3G elbow at Z=6.63 mm
    ey = zy0 - 6.63 * zsc
    d.rectangle([sx0 + 12.5 * zsc, ey - 3.5 * zsc, sx0 + 24.5 * zsc, ey + 3.5 * zsc], fill=FILL_BRASS, outline=INK, width=2)
    d.rectangle([sx0 + 21.0 * zsc, zy0 - 18.5 * zsc, sx0 + 27.0 * zsc, ey + 3.5 * zsc], fill=BLUE, outline=INK, width=2)
    # Callout labels
    dim_v(d, zy0 - 35 * zsc, zy0 - 27 * zsc, sx0 - 360, "8.0 PLATE", sx0 - 280)
    dim_v(d, zy0 - 27 * zsc, zy0, sx0 - 360, "27.0 CLEAR", sx0 - 180)
    d.text((1390, 290), "1. New Way S102501  (Ø25x13 mm, M3x0.5 port, 5 µm fly)", fill=INK, font=F_BODY)
    d.text((1390, 326), "2. New Way S8013B06 (Ø13 mm ball, M10x0.75x54 mm)", fill=INK, font=F_BODY)
    d.text((1390, 362), "3. New Way S8013H03 (M10x0.75 ID / M16x2.0 OD nut hsg)", fill=INK, font=F_BODY)
    d.text((1390, 398), "4. SMC KQ2L04-M3G   (M3x0.5 -> Ø4 mm PU elbow, L1=15.4)", fill=INK, font=F_BODY)
    d.text((1390, 434), "5. Jam nut: 16 AF x 4.3 mm | Washer: 2.3 mm", fill=INK, font=F_BODY)
    d.text((1390, 470), "6. EPDM bumper hits PLATE (Z=27..35), NOT bearing!", fill=DIM, font=F_BODY)

    d.text((62, H - 122), "1. 3x M16x2.0-6H THRU (Ø14.0 TAP DRILL) FOR S8013H03 — NO BLIND Ø26 POCKET!", fill=INK, font=F_SMALL)
    d.text((62, H - 94), "2. 4x Ø4.5 THRU (M4 CLR) FOR SO-101 base_link AT X=±28, Y=-62 / -15 mm.", fill=INK, font=F_SMALL)
    d.text((62, H - 66), "3. BREAK ALL SHARP EDGES 0.5x45°. MATERIAL: 6061-T6 (AMS 4027 / ASTM B209).", fill=INK, font=F_SMALL)
    return img


def draw_sheet2() -> Image.Image:
    img, d = new_sheet(2, 4, "TARGET SLED PLATE & 35° DOCK FUNNEL SHROUD", "target_sled_plate_6061_mm.stl / rail_dock_funnel_frame_mm.stl")
    sc = 3.2
    cx, cy = 690, 585
    tx = lambda x: cx + x * sc
    ty = lambda y: cy - y * sc
    d.text((190, 145), "A. TARGET SLED BASEPLATE (340 x 140 x 8 mm, 6061-T6, 1,016 g)", fill=INK, font=F_SUB)
    d.rectangle([tx(-170), ty(70), tx(170), ty(-70)], fill=FILL_ALU, outline=INK, width=4)
    d.line([(tx(-190), ty(0)), (tx(190), ty(0))], fill=BLUE, width=1)
    d.line([(tx(0), ty(-90)), (tx(0), ty(90))], fill=BLUE, width=1)
    for lbl, px, py in (("A", 0.0, 50.0), ("B", -130.0, -50.0), ("C", 130.0, -50.0)):
        d.ellipse([tx(px - 12.5), ty(py + 12.5), tx(px + 12.5), ty(py - 12.5)], outline=BLUE, width=2)
        d.ellipse([tx(px - 7.0), ty(py + 7.0), tx(px + 7.0), ty(py - 7.0)], fill=BG, outline=INK, width=3)
        d.text((tx(px + 16), ty(py + 10)), f"PAD {lbl}", fill=BLUE, font=F_SMALL)
    for hx in (-150, -50, 50, 150):
        d.ellipse([tx(hx - 2.75), ty(-54 + 2.75), tx(hx + 2.75), ty(-54 - 2.75)], fill=BG, outline=INK, width=2)
    dim_h(d, tx(-170), tx(170), ty(-70) + 60, "340.0 mm", ty(-70))
    dim_h(d, tx(-130), tx(130), ty(-70) + 110, "260.0 mm (B-C SPAN)", ty(-50))
    dim_v(d, ty(70), ty(-70), tx(170) + 46, "140.0", tx(170))
    dim_v(d, ty(50), ty(-50), tx(-170) - 96, "100.0", tx(-130))

    # B. Dock Funnel Frame (PLA-CF)
    cy2 = 1235
    ty2 = lambda y: cy2 - y * sc
    d.text((190, 962), "B. 35° CHAMFERED DOCK FUNNEL SHROUD (PLA-CF, 161.5 g, ±6 mm CAPTURE)", fill=INK, font=F_SUB)
    d.rectangle([tx(-197), ty2(76), tx(197), ty2(-76)], fill=FILL_PLA, outline=INK, width=4)
    d.rectangle([tx(-183.5), ty2(62.5), tx(183.5), ty2(-62.5)], fill=BG, outline=INK, width=3)
    for sx in (-120, -40, 40, 120):
        d.line([(tx(sx), ty2(-68)), (tx(sx), ty2(68))], fill=BLUE, width=1)
        d.text((tx(sx - 28), ty2(8)), f"X={sx:+d}", fill=BLUE, font=F_SMALL)
    dim_h(d, tx(-183.5), tx(183.5), ty2(-76) + 56, "367.0 THROAT (TRUSS SPAN 360)", ty2(-62.5))
    dim_v(d, ty2(62.5), ty2(-62.5), tx(197) + 28, "125.0", tx(183.5))

    # Cross-section of 35° funnel on right
    d.rectangle([1520, 200, 2320, 1440], fill=(255, 255, 255), outline=INK, width=2)
    d.text((1550, 224), "35° FUNNEL LIP CROSS-SECTION", fill=BLUE, font=F_SUB)
    ox, oy, fs = 1920, 960, 5.5
    # Rail pallet
    d.rectangle([ox - 58 * fs, oy, ox + 58 * fs, oy + 4 * fs], fill=FILL_ALU, outline=INK, width=3)
    # Truss base foot outline
    d.rectangle([ox - 60 * fs, oy - 70, ox + 60 * fs, oy - 2], fill=(254, 240, 138), outline=INK, width=2)
    d.text((ox - 95, oy - 48), "TRUSS (120 mm)", fill=INK, font=F_SMALL)
    # Left & Right 35° flared lips
    ang = math.radians(35.0)
    for sgn in (-1, 1):
        p0 = (ox + sgn * 62.5 * fs, oy)
        p1 = (ox + sgn * (62.5 + 18 * math.sin(ang)) * fs, oy - 18 * math.cos(ang) * fs)
        d.line([p0, p1], fill=BLUE, width=22)
    dim_h(d, ox - 62.5 * fs, ox + 62.5 * fs, oy + 80, "125.0 mm THROAT (2.5/SIDE)", oy)
    dim_h(d, ox - 72.8 * fs, ox + 72.8 * fs, oy - 135, "145.6 mm TOP CAPTURE", oy - 88)
    d.text((1510, 1180), "PRINT SPEC: PLA-CF, 0.2 mm LAYER, 4 WALLS, 35% GYROID", fill=INK, font=F_SMALL)
    d.text((1510, 1215), "CLEAR OF 4 mm TRUSS-TO-SOLAR INNER GAP!", fill=DIM, font=F_SMALL)

    d.text((62, H - 122), "1. TARGET PLATE: 3x M16x2.0-6H THRU (Ø14.0 TAP DRILL) FOR S8013H03 NUT HOUSINGS.", fill=INK, font=F_SMALL)
    d.text((62, H - 94), "2. 4x Ø5.5 THRU (M5 CLR) AT Y=-54, X=[-150, -50, +50, +150] mm FOR 340 mm RAIL.", fill=INK, font=F_SMALL)
    d.text((62, H - 66), "3. RAIL SLOTS (80 mm PITCH): X = [-120, -40, +40, +120] mm; K&J D41 N42 MAGNET POCKETS.", fill=INK, font=F_SMALL)
    return img


def draw_sheet3() -> Image.Image:
    img, d = new_sheet(3, 4, "SOLAR CASSETTE & UNIVERSAL T-HANDLE", "cassette_solar_wing_mm.stl / thandle_specimen_adapter_mm.stl")
    # Cassette top view
    sc = 6.0
    cx, cy = 610, 790
    tx = lambda x: cx + x * sc
    ty = lambda y: cy - y * sc
    d.text((170, 165), "A. SOLAR WING CASSETTE — QTY 2 (PLA-CF, 49.0 g ea.)", fill=INK, font=F_SUB)
    # Feet
    d.rectangle([tx(-33), ty(71), tx(-21), ty(-71)], fill=FILL_DARK, outline=INK, width=2)
    d.rectangle([tx(21), ty(71), tx(33), ty(-71)], fill=FILL_DARK, outline=INK, width=2)
    # Walls (±24 center, ±3 thick -> inner face ±21 mm = 42.0 mm gap!)
    d.rectangle([tx(-27), ty(48), tx(-21), ty(-48)], fill=FILL_PLA, outline=INK, width=3)
    d.rectangle([tx(21), ty(48), tx(27), ty(-48)], fill=FILL_PLA, outline=INK, width=3)
    # End stops
    d.rectangle([tx(-27), ty(-65), tx(27), ty(-71)], fill=FILL_DARK, outline=INK, width=2)
    d.rectangle([tx(-27), ty(71), tx(27), ty(65)], fill=FILL_DARK, outline=INK, width=2)
    # Solar foot dashed outline (32 mm wide)
    d.rectangle([tx(-16), ty(44), tx(16), ty(-44)], outline=DIM, width=2)
    d.text((tx(-15), ty(8)), "32 mm\nFOOT", fill=DIM, font=F_SMALL)
    dim_h(d, tx(-21), tx(21), ty(-71) + 70, "42.0 GAP (5.0/SIDE)", ty(-48))
    dim_h(d, tx(-33), tx(33), ty(71) - 60, "66.0 OVERALL", ty(71))
    dim_v(d, ty(71), ty(-71), tx(33) + 56, "142.0", tx(33))

    # T-handle elevation (right)
    tx2, ty2, ts = 1720, 1080, 11.0
    d.text((1350, 165), "B. UNIVERSAL SPECIMEN T-HANDLE — QTY 5 (21.3 g ea.)", fill=INK, font=F_SUB)
    # Collar 32x4
    d.rectangle([tx2 - 16 * ts, ty2 - 4 * ts, tx2 + 16 * ts, ty2], fill=FILL_ALU, outline=INK, width=3)
    # Stem Ø16 x 36
    d.rectangle([tx2 - 8 * ts, ty2 - 40 * ts, tx2 + 8 * ts, ty2 - 4 * ts], fill=FILL_DARK, outline=INK, width=3)
    # Top flange 34x6
    d.rectangle([tx2 - 17 * ts, ty2 - 46 * ts, tx2 + 17 * ts, ty2 - 40 * ts], fill=(251, 146, 60), outline=INK, width=3)
    # M4 bore
    d.rectangle([tx2 - 2.15 * ts, ty2 - 46 * ts, tx2 + 2.15 * ts, ty2], fill=BG, outline=BLUE, width=2)
    dim_h(d, tx2 - 17 * ts, tx2 + 17 * ts, ty2 - 46 * ts - 55, "34.0 x 34.0 FLANGE", ty2 - 46 * ts)
    dim_h(d, tx2 - 8 * ts, tx2 + 8 * ts, ty2 - 22 * ts, "Ø16.0", ty2 - 22 * ts)
    dim_h(d, tx2 - 16 * ts, tx2 + 16 * ts, ty2 + 52, "32.0 x 32.0 COLLAR", ty2)
    dim_v(d, ty2 - 46 * ts, ty2, tx2 + 17 * ts + 65, "46.0 TOTAL", tx2 + 17 * ts)
    dim_v(d, ty2 - 40 * ts, ty2 - 4 * ts, tx2 - 17 * ts - 180, "36.0 STEM", tx2 - 8 * ts)

    d.text((62, H - 122), "1. CASSETTE: 42.0 mm INNER GAP GIVES 5.0 mm/SIDE CLEARANCE AROUND 32 mm SOLAR FOOT.", fill=INK, font=F_SMALL)
    d.text((62, H - 94), "2. T-HANDLE: WRAP Ø16 mm STEM IN 0.5 mm SILICONE GRIP TAPE (MATCHES µ=1.8 MUJOCO CONTACT).", fill=INK, font=F_SMALL)
    d.text((62, H - 66), "3. CENTRAL Ø4.3 mm THRU BORE FOR M4 MOUNTING BOLT INTO TRUSS / SOLAR / CAL CUBE.", fill=INK, font=F_SMALL)
    return img


def draw_sheet4() -> Image.Image:
    img, d = new_sheet(4, 4, "TABLE PLAN LAYOUT, STAND & BOM SUMMARY", "1000 x 800 mm Grade 0 Granite — Full POC Bench")
    sc = 1.25
    ox, oy = 160, 1280
    tx = lambda x: ox + x * 1000.0 * sc
    ty = lambda y: oy - y * 1000.0 * sc

    # Granite plate
    d.rectangle([tx(0), ty(0.8), tx(1.0), ty(0)], fill=(226, 232, 240), outline=INK, width=5)
    # Raised EPDM bumper
    d.rectangle([tx(-0.02), ty(0.82), tx(1.02), ty(-0.02)], outline=FILL_DARK, width=8)
    # Corner tags 0..3
    for ct in SSOT["environment"]["gantry_vision"]["corner_tags"]:
        px, py = ct["pos_world_m"][0], ct["pos_world_m"][1]
        d.rectangle([tx(px - 0.025), ty(py + 0.025), tx(px + 0.025), ty(py - 0.025)], fill=INK)
        d.text((tx(px - 0.014), ty(py + 0.014)), f"T{ct['id']}", fill=BG, font=F_SMALL)
    # Robot & target sleds
    rx, ry = SSOT["sleds"]["robot_base_sled"]["home_xy_m"]
    d.rectangle([tx(rx - 0.15), ty(ry + 0.11), tx(rx + 0.15), ty(ry - 0.11)], fill=FILL_ALU, outline=BLUE, width=4)
    d.text((tx(rx - 0.09), ty(ry + 0.01)), "ROBOT SLED\n(4.0 / 5.0 kg)", fill=BLUE, font=F_SMALL)
    txp, typ = SSOT["sleds"]["target_sled"]["home_xy_m"]
    d.rectangle([tx(txp - 0.17), ty(typ + 0.07), tx(txp + 0.17), ty(typ - 0.07)], fill=FILL_PLA, outline=BLUE, width=4)
    d.text((tx(txp - 0.09), ty(typ + 0.02)), "TARGET SLED\n(2.75 kg)", fill=BLUE, font=F_SMALL)
    # Specimens
    for sname, scfg in SSOT["specimens"].items():
        sx, sy = scfg["pos_world_m"][0], scfg["pos_world_m"][1]
        col = (254, 240, 138) if "truss" in sname else ((191, 219, 254) if "solar" in sname else (254, 202, 202))
        r = 0.05 if "truss" in sname else (0.045 if "solar" in sname else 0.03)
        d.rectangle([tx(sx - r), ty(sy + r), tx(sx + r), ty(sy - r)], fill=col, outline=INK, width=2)
        d.text((tx(sx - r), ty(sy - r - 0.01)), sname, fill=INK, font=F_SMALL)
    # 3 kinematic stand legs dashed circles
    for lbl, lx, ly in (("FL", 0.095, 0.110), ("FR", 0.905, 0.110), ("RC", 0.500, 0.690)):
        d.ellipse([tx(lx - 0.035), ty(ly + 0.035), tx(lx + 0.035), ty(ly - 0.035)], outline=DIM, width=3)
        d.text((tx(lx - 0.015), ty(ly + 0.01)), lbl, fill=DIM, font=F_SMALL)
    dim_h(d, tx(0), tx(1.0), ty(0) + 70, "1,000.0 mm", ty(0))
    dim_v(d, ty(0.8), ty(0), tx(1.0) + 56, "800.0", tx(1.0))

    # BOM Quick Table right
    bx, by = 1556, 220
    d.text((bx, by - 38), "LOCKED BOM SUMMARY (₹3,58,000 / $4,264)", fill=BLUE, font=F_SUB)
    y = by
    total_inr = 0
    for it in BOM["items"]:
        lt = it["qty"] * it["unit_price_inr"]
        total_inr += lt
        d.rectangle([bx, y, 2320, y + 108], fill=(255, 255, 255), outline=INK, width=1)
        d.text((bx + 12, y + 10), f"{it['item_id']} ({it['lead_time_days']}d) — {it['subsystem']}  |  Qty {it['qty']}  |  ₹{lt:,}", fill=INK, font=F_SMALL)
        d.text((bx + 12, y + 36), it["component"][:68], fill=BLUE, font=F_SMALL)
        d.text((bx + 12, y + 62), it["specification"][:74], fill=MUTED, font=F_SMALL)
        y += 116
    d.text((bx + 12, y + 12), f"TOTAL: ₹{total_inr:,} (USD ~$4,264) | CRITICAL PATH: BOM-03 (21 d)", fill=DIM, font=F_SUB)

    d.text((62, H - 122), "1. EPDM BUMPER: Z = +15.5 TO +40.5 mm (CENTER +28.0) — HITS 6061-T6 PLATE, PROTECTS S102501!", fill=INK, font=F_SMALL)
    d.text((62, H - 94), "2. LEVELING: 3x M16x1.0 KINEMATIC FEET (FL, FR, RC) TO <= 0.005 mm/m.", fill=INK, font=F_SMALL)
    d.text((62, H - 66), "3. GANTRY: DECOUPLED 40x40L FLOOR FRAME, CAMERA AT Z=1,157 mm (FOV 54°).", fill=INK, font=F_SMALL)
    return img


def export_rfq_csv() -> None:
    out_csv = ROOT / "fabrication" / "vendor_rfq_lineitems.csv"
    rows = [
        ("BOM-03a", "New Way Air Bearings", "S102501", "25 mm Flat Round Porous Carbon Air Bearing (Ø25x13, M3x0.5, 0.53 NLPM)", 6, "21 d", "CRITICAL PATH"),
        ("BOM-03b", "New Way Air Bearings", "S8013B06", "13 mm Round-End Ball Mounting Screw (M10x0.75x54, 16 mm hex nut, 2.3 mm washer)", 6, "21 d", "SOLD SEPARATELY!"),
        ("BOM-03c", "New Way Air Bearings", "S8013H03", "Nut Housing Assembly (M10x0.75 ID / M16x2.0 OD)", 6, "21 d", "SOLD SEPARATELY!"),
        ("BOM-03d", "SMC Pneumatics", "KQ2L04-M3G", "Male Elbow One-Touch Fitting (M3x0.5 -> Ø4 mm OD PU tube, gasket seal)", 6, "7 d", "Verify 6+2 spares"),
        ("BOM-04a", "Local CNC (6061-T6)", "robot_sled_plate_6061_mm.stl", "300x258x8 mm plate, 46 mm Pad A ear, 3x M16x2.0 thru, 2x ballast pockets, <=0.05 mm flat", 1, "7 d", "Sheet 1"),
        ("BOM-04b", "Local CNC (6061-T6)", "target_sled_plate_6061_mm.stl", "340x140x8 mm plate, 3x M16x2.0 thru, 4x M5 rail holes, <=0.05 mm flat", 1, "7 d", "Sheet 2"),
        ("BOM-04c", "Local CNC (C36000)", "BALLAST-1KG-PAIR", "2x 87x45x15 mm brass slugs (~1.0 kg pair) dropping into robot sled pockets", 1, "7 d", "Recommended 5 kg opt"),
        ("BOM-07a", "3D Print (PLA-CF)", "rail_dock_funnel_frame_mm.stl", "394.2x152.2x18.74 mm, 35° chamfered ±6 mm dock funnels, 0.2 mm / 4 walls / 35% gyroid", 1, "5 d", "Sheet 2"),
        ("BOM-07b", "3D Print (PLA-CF)", "cassette_solar_wing_mm.stl", "66x142x18 mm, 42.0 mm inner gap (5.0 mm/side clearance)", 2, "5 d", "Sheet 3"),
        ("BOM-07c", "3D Print (PLA-CF/TPU)", "thandle_specimen_adapter_mm.stl", "34x34x46 mm T-handle w/ Ø16 mm stem + M4 thru bore", 5, "5 d", "Sheet 3"),
    ]
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["rfq_line", "vendor_class", "sku_or_file", "description", "qty", "est_lead", "notes"])
        w.writerows(rows)
    print(f"[RFQ] Wrote {out_csv.relative_to(ROOT)} ({len(rows)} line items)")


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sheets = [
        ("sheet1_robot_sled_plate.png", draw_sheet1()),
        ("sheet2_target_sled_and_funnel.png", draw_sheet2()),
        ("sheet3_cassette_thandle_airbearing.png", draw_sheet3()),
        ("sheet4_table_layout_and_bom.png", draw_sheet4()),
    ]
    imgs = []
    for fname, im in sheets:
        out_p = OUT_DIR / fname
        im.save(str(out_p), dpi=(300, 300))
        imgs.append(im)
        print(f"[DWG] Saved {out_p.relative_to(ROOT)} ({out_p.stat().st_size:,} bytes)")
    pdf_p = OUT_DIR / "Staride_1G_POC_Shop_Drawings.pdf"
    imgs[0].save(str(pdf_p), save_all=True, append_images=imgs[1:], resolution=300.0)
    print(f"[DWG] Saved combined PDF {pdf_p.relative_to(ROOT)} ({pdf_p.stat().st_size:,} bytes)")
    export_rfq_csv()


if __name__ == "__main__":
    main()
