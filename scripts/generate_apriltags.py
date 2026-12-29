#!/usr/bin/env python3
"""Generate exact tag36h11 AprilTag textures and photorealistic PBR/decal PNGs
for the Staride SO-101 Air-Bearing Testbed.

Uses OpenCV cv2.aruco (DICT_APRILTAG_36h11) so all fiducial markers are genuine,
machine-scannable AprilTags.
"""

from __future__ import annotations

import math
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
TEX_DIR = ROOT / "assets" / "textures"
TAG_DIR = TEX_DIR / "apriltags"

TAG_IDS = [
    0, 1, 2, 3,        # Granite table corners
    10, 11, 12,        # Robot base sled
    20, 21, 22,        # Target sled
    30, 31, 32, 33, 34 # Specimens (truss_l/r, solar_l/r, cal_cube)
]


def load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
        r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf",
    ]
    for path in candidates:
        if Path(path).exists():
            try:
                return ImageFont.truetype(path, size=size)
            except OSError:
                pass
    return ImageFont.load_default()


def generate_apriltags() -> None:
    TAG_DIR.mkdir(parents=True, exist_ok=True)
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    size_px = 256
    # tag36h11 marker is 8x8 modules (6x6 data + 1-module black border).
    # Use 24 px/module -> 192x192 marker + 32 px clean matte white quiet zone = 256x256.
    grid_px = 192
    pad = (size_px - grid_px) // 2

    for tag_id in TAG_IDS:
        marker = aruco.generateImageMarker(dictionary, tag_id, grid_px)
        # Clean matte print contrast levels (avoid harsh clipping in Cycles/AgX)
        marker_rgb = np.where(marker > 127, 238, 16).astype(np.uint8)
        canvas = np.full((size_px, size_px, 3), 242, dtype=np.uint8)
        canvas[pad:pad + grid_px, pad:pad + grid_px, :] = marker_rgb[:, :, None]

        img = Image.fromarray(canvas, mode="RGB")
        draw = ImageDraw.Draw(img)
        # Subtle outer die-cut line only (leaves full 1-module+ white quiet zone clean for detection)
        draw.rectangle([1, 1, size_px - 2, size_px - 2], outline=(200, 200, 200), width=1)

        out = TAG_DIR / f"tag36h11_{tag_id:02d}.png"
        img.save(out, "PNG")
    print(f"[OK] Generated {len(TAG_IDS)} exact tag36h11 AprilTags in {TAG_DIR}")


def _wrap_blur(arr: np.ndarray, sigma: float | tuple[float, float]) -> np.ndarray:
    """Tileable Gaussian blur using scipy.ndimage."""
    from scipy.ndimage import gaussian_filter
    if arr.ndim == 3:
        if isinstance(sigma, tuple):
            return gaussian_filter(arr, sigma=(sigma[0], sigma[1], 0.0), mode="wrap")
        return gaussian_filter(arr, sigma=(sigma, sigma, 0.0), mode="wrap")
    return gaussian_filter(arr, sigma=sigma, mode="wrap")


def generate_granite_textures() -> None:
    """Tileable Grade 0 lapped black metrology granite albedo & roughness."""
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(42)
    h = w = 1024

    # Base deep charcoal granite tone
    base = np.zeros((h, w, 3), dtype=np.float32)
    base[:, :, 0] = 28.0
    base[:, :, 1] = 30.0
    base[:, :, 2] = 32.0

    # Low-frequency mineral clouding (tileable)
    noise_low = rng.normal(0.0, 1.0, (h // 8, w // 8)).astype(np.float32)
    noise_low = cv2.resize(noise_low, (w, h), interpolation=cv2.INTER_CUBIC)
    noise_low = _wrap_blur(noise_low, 18.0)
    base += noise_low[:, :, None] * 6.0

    # Medium mineral grains
    noise_mid = rng.uniform(0.0, 1.0, (h // 2, w // 2)).astype(np.float32)
    noise_mid = cv2.resize(noise_mid, (w, h), interpolation=cv2.INTER_LINEAR)
    dark_mask = noise_mid < 0.25
    light_mask = noise_mid > 0.86
    base[dark_mask] -= np.array([10.0, 10.0, 11.0])
    base[light_mask] += np.array([20.0, 22.0, 25.0])

    # Fine quartz/mica crystalline speckles
    speck = rng.uniform(0.0, 1.0, (h, w))
    quartz = speck > 0.965
    mica = (speck > 0.91) & (speck <= 0.965)
    dark_bio = speck < 0.14
    base[quartz] = np.array([112.0, 116.0, 122.0])
    base[mica] = np.array([62.0, 65.0, 70.0])
    base[dark_bio] = np.array([14.0, 15.0, 17.0])

    # Subtle blue-gray feldspar crystals
    feld = rng.uniform(0.0, 1.0, (h, w)) > 0.992
    base[feld] = np.array([142.0, 146.0, 152.0])

    # Mild softening so lapped surface looks smooth, not noisy TV static
    base = _wrap_blur(base, 0.55)
    albedo = np.clip(base, 0, 255).astype(np.uint8)
    Image.fromarray(albedo, mode="RGB").save(TEX_DIR / "granite_black_albedo.png", "PNG")

    # Roughness: lapped Grade 0 granite is satin-glossy (Rq <= 0.4 um) ~0.16..0.28
    rough = np.full((h, w), 0.20, dtype=np.float32)
    rough += noise_low * 0.025
    rough[quartz] = 0.10
    rough[mica] = 0.12
    rough[dark_bio] = 0.26
    rough = _wrap_blur(rough, 0.6)
    rough_u8 = np.clip(rough * 255.0, 0, 255).astype(np.uint8)
    Image.fromarray(rough_u8, mode="L").save(TEX_DIR / "granite_black_roughness.png", "PNG")
    print("[OK] Generated granite_black_albedo.png & granite_black_roughness.png")


def generate_insize_nameplate() -> None:
    w, h = 640, 200
    img = Image.new("RGB", (w, h), (18, 20, 24))
    draw = ImageDraw.Draw(img)
    # Brushed brass outer border
    draw.rectangle([4, 4, w - 5, h - 5], outline=(204, 168, 86), width=5)
    draw.rectangle([14, 14, w - 15, h - 15], outline=(160, 130, 62), width=2)
    # Subtle corner rivet dots
    for cx, cy in [(26, 26), (w - 26, 26), (26, h - 26), (w - 26, h - 26)]:
        draw.ellipse([cx - 7, cy - 7, cx + 7, cy + 7], fill=(185, 188, 192), outline=(85, 88, 92), width=2)

    f_brand = load_font(54, bold=True)
    f_sub = load_font(22, bold=True)
    f_small = load_font(18, bold=False)

    draw.text((48, 30), "INSIZE", fill=(230, 190, 92), font=f_brand)
    draw.rectangle([258, 40, 262, 92], fill=(204, 168, 86))
    draw.text((280, 38), "6900-SERIES  GRADE 0", fill=(232, 234, 236), font=f_sub)
    draw.text((280, 68), "BLACK GRANITE PLATE", fill=(182, 186, 192), font=f_small)
    draw.line([44, 114, w - 44, 114], fill=(130, 108, 56), width=2)
    draw.text((48, 128), "1000 × 800 × 100 mm   |   DIN 876 / ISO 8512-2   |   FLAT ≤ 0.015 mm", fill=(206, 208, 212), font=f_small)
    draw.text((48, 156), "STARIDE TESTBED DATUM Z = 0.000 m   •   S/N STR-G0-2026-01", fill=(150, 156, 162), font=f_small)
    img.save(TEX_DIR / "insize_nameplate.png", "PNG")
    print("[OK] Generated insize_nameplate.png")


def generate_solar_panel_texture() -> None:
    """Crisp monocrystalline deep-blue silicon cell grid with silver busbars & fingers."""
    w, h = 1024, 512
    # Deep silicon backing gap (off-white/silver grid lines between cells)
    img = Image.new("RGB", (w, h), (205, 210, 218))
    draw = ImageDraw.Draw(img)

    cols, rows = 8, 4
    margin = 10
    gap = 6
    cw = (w - 2 * margin - (cols - 1) * gap) / cols
    ch = (h - 2 * margin - (rows - 1) * gap) / rows

    rng = np.random.default_rng(7)
    for r in range(rows):
        for c in range(cols):
            x0 = int(round(margin + c * (cw + gap)))
            y0 = int(round(margin + r * (ch + gap)))
            x1 = int(round(x0 + cw))
            y1 = int(round(y0 + ch))
            chm = 10  # chamfered monocrystalline corner

            # Slight realistic cell-to-cell blue/indigo hue variation
            dr = int(rng.integers(-4, 6))
            dg = int(rng.integers(-6, 8))
            db = int(rng.integers(-10, 14))
            cell_color = (max(8, 14 + dr), max(24, 38 + dg), max(72, 108 + db))

            poly = [
                (x0 + chm, y0), (x1 - chm, y0),
                (x1, y0 + chm), (x1, y1 - chm),
                (x1 - chm, y1), (x0 + chm, y1),
                (x0, y1 - chm), (x0, y0 + chm),
            ]
            draw.polygon(poly, fill=cell_color)

            # Fine horizontal micro-fingers
            for fy in range(y0 + 7, y1 - 5, 7):
                draw.line([(x0 + 3, fy), (x1 - 3, fy)], fill=(68, 92, 148), width=1)

            # 3 crisp silver vertical busbars per cell
            for frac in (0.22, 0.50, 0.78):
                bx = int(round(x0 + frac * (x1 - x0)))
                draw.line([(bx, y0 + 2), (bx, y1 - 2)], fill=(198, 206, 218), width=2)

    img.save(TEX_DIR / "solar_panel_cells.png", "PNG")
    print("[OK] Generated solar_panel_cells.png")


def generate_carbon_weave() -> None:
    """Tileable 2x2 twill carbon fiber weave for 0.35 L 300-bar HPA cylinder."""
    size = 512
    step = 16  # tow width in px
    n = size // step
    y_idx, x_idx = np.indices((size, size))
    tx = x_idx // step
    ty = y_idx // step
    lx = (x_idx % step) / step
    ly = (y_idx % step) / step

    # 2x2 twill pattern: warp on top where ((tx + ty) % 4) < 2
    warp = ((tx + ty) % 4) < 2
    # Cylindrical filament shading profile inside each tow
    warp_shade = 0.65 + 0.35 * np.sin(lx * math.pi)
    weft_shade = 0.60 + 0.32 * np.sin(ly * math.pi)
    # Subtle micro-fiber streak along tow direction
    rng = np.random.default_rng(13)
    streak_x = cv2.GaussianBlur(rng.normal(0, 0.06, (size, size)).astype(np.float32), (1, 13), 0)
    streak_y = cv2.GaussianBlur(rng.normal(0, 0.06, (size, size)).astype(np.float32), (13, 1), 0)

    val = np.where(warp, 0.14 * warp_shade + streak_x, 0.08 * weft_shade + streak_y)
    # Thin tow seam darkening
    seam = (lx < 0.06) | (lx > 0.94) | (ly < 0.06) | (ly > 0.94)
    val = np.where(seam, val * 0.55, val)

    rgb = np.stack([val * 0.96, val * 0.99, val * 1.05], axis=-1)
    rgb = np.clip(rgb * 255.0, 0, 255).astype(np.uint8)
    Image.fromarray(rgb, mode="RGB").save(TEX_DIR / "carbon_weave.png", "PNG")
    print("[OK] Generated carbon_weave.png")


def generate_pressure_gauge_dial() -> None:
    """Crisp 0-10 bar regulator gauge dial showing nominal 4.5 bar green zone."""
    size = 512
    cx = cy = size // 2
    img = Image.new("RGB", (size, size), (242, 240, 232))
    draw = ImageDraw.Draw(img)

    # Outer bezel shadow ring
    draw.ellipse([8, 8, size - 9, size - 9], fill=(246, 245, 240), outline=(45, 48, 52), width=14)

    # Green optimal band (4.14 to 5.52 bar out of 0..10 bar, sweep 225 deg -> -45 deg = 270 deg)
    def val_to_angle(v: float) -> float:
        return math.radians(135.0 + (v / 10.0) * 270.0)

    # Arc band
    bbox = [48, 48, size - 48, size - 48]
    draw.arc(bbox, start=135 + 0.414 * 270, end=135 + 0.552 * 270, fill=(38, 165, 76), width=26)
    draw.arc(bbox, start=135 + 0.70 * 270, end=405, fill=(210, 48, 42), width=18)

    f_num = load_font(34, bold=True)
    f_lbl = load_font(26, bold=True)
    f_sm = load_font(18, bold=False)

    for i in range(0, 51):
        v = i * 0.2
        ang = val_to_angle(v)
        major = (i % 5 == 0)
        r_out = 212
        r_in = 178 if major else 194
        x0, y0 = cx + r_in * math.cos(ang), cy + r_in * math.sin(ang)
        x1, y1 = cx + r_out * math.cos(ang), cy + r_out * math.sin(ang)
        draw.line([(x0, y0), (x1, y1)], fill=(25, 28, 32), width=5 if major else 2)
        if major:
            r_txt = 144
            tx, ty = cx + r_txt * math.cos(ang), cy + r_txt * math.sin(ang)
            s = str(int(round(v)))
            tb = draw.textbbox((0, 0), s, font=f_num)
            draw.text((tx - (tb[2] - tb[0]) / 2, ty - (tb[3] - tb[1]) / 2 - 4), s, fill=(24, 28, 32), font=f_num)

    # Labels
    for text, yoff, font, col in [
        ("BAR", 315, f_lbl, (24, 28, 32)),
        ("NOM 4.5", 352, f_sm, (32, 130, 60)),
        ("S102501", 378, f_sm, (95, 100, 108)),
    ]:
        tb = draw.textbbox((0, 0), text, font=font)
        draw.text((cx - (tb[2] - tb[0]) / 2, yoff), text, fill=col, font=font)

    # Needle at 4.5 bar
    ang = val_to_angle(4.5)
    nx, ny = cx + 178 * math.cos(ang), cy + 178 * math.sin(ang)
    bx, by = cx - 42 * math.cos(ang), cy - 42 * math.sin(ang)
    draw.line([(bx, by), (nx, ny)], fill=(195, 32, 28), width=10)
    draw.ellipse([cx - 22, cy - 22, cx + 22, cy + 22], fill=(28, 30, 34), outline=(140, 145, 150), width=3)

    img.save(TEX_DIR / "pressure_gauge_dial.png", "PNG")
    print("[OK] Generated pressure_gauge_dial.png")


def generate_battery_label() -> None:
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (24, 28, 34))
    draw = ImageDraw.Draw(img)
    draw.rectangle([10, 10, w - 11, h - 11], outline=(58, 178, 96), width=6)
    draw.rectangle([10, 10, w - 11, 74], fill=(42, 145, 78))

    f_big = load_font(42, bold=True)
    f_med = load_font(28, bold=True)
    f_sm = load_font(20, bold=False)

    draw.text((28, 18), "LiFePO4  12.8V  5Ah", fill=(248, 250, 248), font=f_big)
    draw.text((28, 94), "64 Wh  •  4S INTEGRATED BMS", fill=(230, 234, 236), font=f_med)
    draw.text((28, 142), "MAX CHARGE: 14.6V  |  CUTOFF: 10.0V", fill=(168, 178, 186), font=f_sm)
    draw.text((28, 176), "STARIDE SO-101 BUS SUPPLY (UNTETHERED)", fill=(138, 148, 156), font=f_sm)
    draw.text((28, 210), "LFP-12.8V-5Ah  •  + RED / - BLACK", fill=(236, 198, 72), font=f_sm)
    img.save(TEX_DIR / "battery_label.png", "PNG")
    print("[OK] Generated battery_label.png")


def generate_estop_plate() -> None:
    size = 512
    cx = cy = size // 2
    img = Image.new("RGB", (size, size), (235, 192, 22))
    draw = ImageDraw.Draw(img)
    draw.ellipse([18, 18, size - 19, size - 19], outline=(24, 24, 24), width=8)
    draw.ellipse([142, 142, size - 143, size - 143], fill=(42, 42, 42), outline=(24, 24, 24), width=4)
    f = load_font(38, bold=True)
    for text, y in [("EMERGENCY", 60), ("STOP", 408)]:
        tb = draw.textbbox((0, 0), text, font=f)
        draw.text((cx - (tb[2] - tb[0]) / 2, y), text, fill=(18, 18, 18), font=f)
    img.save(TEX_DIR / "estop_plate.png", "PNG")
    print("[OK] Generated estop_plate.png")


def generate_brushed_alu() -> None:
    size = 512
    rng = np.random.default_rng(99)
    base = rng.normal(194.0, 9.0, (size, size)).astype(np.float32)
    brushed = _wrap_blur(base, (0.4, 12.0))
    brushed = np.clip(brushed, 165, 220).astype(np.uint8)
    rgb = np.stack([brushed, brushed, np.clip(brushed.astype(np.int32) + 3, 0, 255).astype(np.uint8)], axis=-1)
    Image.fromarray(rgb, mode="RGB").save(TEX_DIR / "brushed_alu_albedo.png", "PNG")
    print("[OK] Generated brushed_alu_albedo.png")


def main() -> None:
    generate_apriltags()
    generate_granite_textures()
    generate_insize_nameplate()
    generate_solar_panel_texture()
    generate_carbon_weave()
    generate_pressure_gauge_dial()
    generate_battery_label()
    generate_estop_plate()
    generate_brushed_alu()
    print("[DONE] All textures generated successfully.")


if __name__ == "__main__":
    main()
