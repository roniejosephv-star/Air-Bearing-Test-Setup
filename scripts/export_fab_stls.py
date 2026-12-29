#!/usr/bin/env python3
"""
Staride 1-G Air-Bearing POC Test Bench — Fabrication STL Exporter (Option B / Gate G9)

Uses `trimesh` + `manifold3d` exact CSG directly from `spec/staride_ssot.yaml` to export
1:1 millimeter-unit watertight shop STLs ready for CNC (6061-T6) and 3D printing (PLA-CF):
  1. robot_sled_plate_6061_mm.stl       — 300x220x8 mm + +15 mm Pad A ear (R=125) + ballast pocket
  2. target_sled_plate_6061_mm.stl      — 340x140x8 mm + 3x Pad A/B/C seats + rail mounts
  3. rail_dock_funnel_frame_mm.stl      — 380x148 mm 35° chamfered ±6 mm dock funnel shroud
  4. cassette_solar_wing_mm.stl         — 42 mm inner gap (5.0 mm/side clearance) cassette
  5. thandle_specimen_adapter_mm.stl    — 16 mm Ø stem, 34x34 mm flange, 32x32 mm collar

Also emits `fabrication/fab_manifest.json` + `fabrication/README_SHOP_SPEC.md`.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import trimesh
import yaml
from trimesh.creation import box, cylinder

ROOT = Path(__file__).resolve().parent.parent
SSOT_PATH = ROOT / "spec" / "staride_ssot.yaml"
OUT_DIR = ROOT / "fabrication"
STL_DIR = OUT_DIR / "stls"


def _union(meshes: list[trimesh.Trimesh]) -> trimesh.Trimesh:
    if len(meshes) == 1:
        return meshes[0]
    return trimesh.boolean.union(meshes, engine="manifold")


def _diff(base: trimesh.Trimesh, cutters: list[trimesh.Trimesh]) -> trimesh.Trimesh:
    return trimesh.boolean.difference([base] + cutters, engine="manifold")


def _translated_box(extents_xyz, center_xyz, euler_xyz=(0.0, 0.0, 0.0)) -> trimesh.Trimesh:
    m = box(extents=extents_xyz)
    if any(abs(a) > 1e-9 for a in euler_xyz):
        T_r = trimesh.transformations.euler_matrix(*euler_xyz, axes="sxyz")
        m.apply_transform(T_r)
    m.apply_translation(center_xyz)
    return m


def _translated_cyl(radius: float, height: float, center_xyz, sections: int = 36) -> trimesh.Trimesh:
    m = cylinder(radius=radius, height=height, sections=sections)
    m.apply_translation(center_xyz)
    return m


def build_robot_sled_plate(ssot: dict) -> trimesh.Trimesh:
    """300x220x8 mm 6061-T6 plate + +15 mm Pad A ear (Y=+125 mm) + 1 kg ballast pocket + SO-101 mounts."""
    t = 8.0
    plate = _translated_box((300.0, 220.0, t), (0.0, 0.0, t / 2.0))
    # +15 mm Pad A CNC mounting ear enclosing R_tripod = 125 mm — widened to 46 mm (R23 mm) for M16x2.0 S8013H03 nut housing!
    ear_base = _translated_box((46.0, 34.0, t), (0.0, 110.0, t / 2.0))
    ear_cap = _translated_cyl(23.0, t, (0.0, 125.0, t / 2.0))
    solid = _union([plate, ear_base, ear_cap])

    pads_mm = [(x * 1000.0, y * 1000.0) for x, y in ssot["sleds"]["robot_base_sled"]["pads_local_xy_m"].values()]
    cutters = []
    for px, py in pads_mm:
        # EXACT New Way S8013H03 nut housing bore: M16x2.0 tap drill = Ø14.0 mm THROUGH-HOLE (NO blind Ø26 pocket!)
        # Bearing pivots on S8013B06 Ø13 mm ball socket at Z=13.51 mm; plate sits at Z=27..35 mm!
        cutters.append(_translated_cyl(7.0, t + 4.0, (px, py, t / 2.0)))
    # Recessed 1.0 kg C36000 brass ballast slug pocket (rear-left/right symmetric pockets, 3 mm deep floor stays 5 mm)
    cutters.append(_translated_box((88.0, 46.0, 3.0), (-90.0, -58.0, t - 1.5)))
    cutters.append(_translated_box((88.0, 46.0, 3.0), (90.0, -58.0, t - 1.5)))
    # SO-101 base_link M4 clearance holes around mount offset Y=-38.8 mm
    for hx in (-28.0, 28.0):
        for hy in (-62.0, -15.0):
            cutters.append(_translated_cyl(2.25, t + 4.0, (hx, hy, t / 2.0)))
    return _diff(solid, cutters)


def build_target_sled_plate(ssot: dict) -> trimesh.Trimesh:
    """340x140x8 mm 6061-T6 plate + 3x Pad A/B/C seats + rail mount bores."""
    t = 8.0
    plate = _translated_box((340.0, 140.0, t), (0.0, 0.0, t / 2.0))
    pads_mm = [(x * 1000.0, y * 1000.0) for x, y in ssot["sleds"]["target_sled"]["pads_local_xy_m"].values()]
    cutters = []
    for px, py in pads_mm:
        # EXACT New Way S8013H03 nut housing bore: M16x2.0 tap drill = Ø14.0 mm THROUGH-HOLE (NO blind Ø26 pocket!)
        cutters.append(_translated_cyl(7.0, t + 4.0, (px, py, t / 2.0)))
    # Assembly rail M5 mounting holes along y_local = -54 mm
    for hx in (-150.0, -50.0, 50.0, 150.0):
        cutters.append(_translated_cyl(2.75, t + 4.0, (hx, -54.0, t / 2.0)))
    return _diff(plate, cutters)


def build_rail_dock_funnel_frame(ssot: dict) -> trimesh.Trimesh:
    """3D-printable PLA-CF bolt-on shroud with exact 35° chamfered ±6 mm dock funnels from SSOT."""
    ts = ssot["sleds"]["target_sled"]
    fn = ts["dock_funnel"]
    ang = math.radians(float(fn["chamfer_deg"]))
    lt = float(fn["lip_half_t_m"]) * 2000.0  # full thickness mm
    lh = float(fn["lip_half_h_m"]) * 2000.0  # full height mm
    yt = float(fn["y_throat_m"]) * 1000.0
    xt = float(fn["x_outer_throat_m"]) * 1000.0
    base_t = 4.0
    yc = yt + (lt / 2.0) * math.cos(ang) + (lh / 2.0) * math.sin(ang)
    xc = xt + (lt / 2.0) * math.cos(ang) + (lh / 2.0) * math.sin(ang)
    zc = base_t + (lh / 2.0) * math.cos(ang) - (lt / 2.0) * math.sin(ang)

    parts = [
        # Outer flat base skirt around pallet (keeps clear under slots)
        _translated_box((386.0, 14.0, base_t), (0.0, -(yt + 5.0), base_t / 2.0)),
        _translated_box((386.0, 14.0, base_t), (0.0, +(yt + 5.0), base_t / 2.0)),
        _translated_box((16.0, 140.0, base_t), (-(xt + 5.0), 0.0, base_t / 2.0)),
        _translated_box((16.0, 140.0, base_t), (+(xt + 5.0), 0.0, base_t / 2.0)),
        # 4 exact 35° flared entry lips matching staride_bench_1g.xml
        _translated_box((374.0, lt, lh), (0.0, -yc, zc), euler_xyz=(ang, 0.0, 0.0)),
        _translated_box((374.0, lt, lh), (0.0, +yc, zc), euler_xyz=(-ang, 0.0, 0.0)),
        _translated_box((lt, 126.0, lh), (-xc, 0.0, zc), euler_xyz=(0.0, -ang, 0.0)),
        _translated_box((lt, 126.0, lh), (+xc, 0.0, zc), euler_xyz=(0.0, ang, 0.0)),
    ]
    solid = _union(parts)
    # 4 corner M4 tie-down holes
    holes = [_translated_cyl(2.25, 10.0, (sx, sy, 2.0)) for sx in (-178.0, 178.0) for sy in (-66.0, 66.0)]
    return _diff(solid, holes)


def build_solar_cassette(ssot: dict) -> trimesh.Trimesh:
    """Solar wing cassette: 42 mm inner gap (5.0 mm/side clearance around 32 mm foot) + chamfered tops."""
    c = ssot["cassettes"]
    wx = float(c["wall_x_m"]) * 1000.0
    wt = float(c["wall_half_t_m"]) * 2000.0
    wl = float(c["wall_half_len_m"]) * 2000.0
    wh = float(c["wall_half_h_m"]) * 2000.0
    sy = float(c["stop_y_m"]) * 1000.0

    parts = [
        _translated_box((12.0, 142.0, 4.0), (-(wx + 3.0), 0.0, 2.0)),
        _translated_box((12.0, 142.0, 4.0), (+(wx + 3.0), 0.0, 2.0)),
        _translated_box((wt, wl, wh), (-wx, 0.0, wh / 2.0)),
        _translated_box((wt, wl, wh), (+wx, 0.0, wh / 2.0)),
        _translated_box((2 * wx + wt, 6.0, 14.0), (0.0, -sy, 7.0)),
        _translated_box((2 * wx + wt, 6.0, 14.0), (0.0, +sy, 7.0)),
    ]
    solid = _union(parts)
    holes = [_translated_cyl(2.25, 10.0, (sx * (wx + 6.0), sy_h, 2.0)) for sx in (-1, 1) for sy_h in (-60.0, 60.0)]
    return _diff(solid, holes)


def build_thandle(ssot: dict) -> trimesh.Trimesh:
    """Drop-in specimen T-handle: 16 mm Ø stem, 34x34 mm top flange, 32x32 mm base collar."""
    th = ssot["thandle"]
    ch = [x * 2000.0 for x in th["collar_half_m"]]
    sr = float(th["stem_radius_m"]) * 1000.0
    sh = float(th["stem_half_h_m"]) * 2000.0
    fh = [x * 2000.0 for x in th["flange_half_m"]]
    parts = [
        _translated_box(ch, (0.0, 0.0, ch[2] / 2.0)),
        _translated_cyl(sr, sh + 1.0, (0.0, 0.0, ch[2] + sh / 2.0)),
        _translated_box(fh, (0.0, 0.0, ch[2] + sh + fh[2] / 2.0)),
    ]
    solid = _union(parts)
    # Central M4 bolt hole for specimen attachment
    hole = _translated_cyl(2.15, ch[2] + sh + fh[2] + 4.0, (0.0, 0.0, 20.0))
    return _diff(solid, [hole])


def main() -> None:
    ssot = yaml.safe_load(SSOT_PATH.read_text(encoding="utf-8"))
    STL_DIR.mkdir(parents=True, exist_ok=True)

    specs = [
        ("robot_sled_plate_6061_mm.stl", "6061-T6 CNC", 2.70, 1, build_robot_sled_plate),
        ("target_sled_plate_6061_mm.stl", "6061-T6 CNC", 2.70, 1, build_target_sled_plate),
        ("rail_dock_funnel_frame_mm.stl", "PLA-CF 3D Print", 1.29, 1, build_rail_dock_funnel_frame),
        ("cassette_solar_wing_mm.stl", "PLA-CF 3D Print", 1.29, 2, build_solar_cassette),
        ("thandle_specimen_adapter_mm.stl", "TPU-95A / PLA-CF", 1.21, 5, build_thandle),
    ]

    manifest_items = []
    md_rows = []
    for fname, mat, rho_g_cm3, qty, fn in specs:
        mesh = fn(ssot)
        mesh.process(validate=True)
        out_p = STL_DIR / fname
        mesh.export(str(out_p))
        vol_cm3 = float(mesh.volume / 1000.0)
        mass_g = vol_cm3 * rho_g_cm3
        ext = [round(float(x), 2) for x in mesh.extents]
        assert mesh.is_watertight, f"{fname} is NOT watertight!"
        info = {
            "file": str(out_p.relative_to(ROOT)).replace("\\", "/"),
            "material": mat,
            "qty": qty,
            "units": "mm",
            "bbox_mm": ext,
            "volume_cm3": round(vol_cm3, 2),
            "est_mass_g": round(mass_g, 1),
            "faces": int(len(mesh.faces)),
            "watertight": bool(mesh.is_watertight),
        }
        manifest_items.append(info)
        md_rows.append(f"| `{fname}` | {mat} | {qty} | `{ext[0]} × {ext[1]} × {ext[2]}` | {mass_g:.1f} g | PASS |")
        print(f"[FAB] {fname:34s} | {ext} mm | {mass_g:6.1f} g | watertight={mesh.is_watertight} | faces={len(mesh.faces)}")

    (OUT_DIR / "fab_manifest.json").write_text(json.dumps({"schema": "staride_fab_manifest_v1", "items": manifest_items}, indent=2), encoding="utf-8")

    readme = f"""# Staride 1-G Air-Bearing POC — Shop Fabrication Package (`fabrication/`)

All STLs are exported **1:1 in millimeters (`mm`)**, **watertight**, directly from `spec/staride_ssot.yaml` via `scripts/export_fab_stls.py` (`manifold3d` exact CSG).

| STL File | Process / Material | Qty | Bounding Box (`mm`) | Est. Mass (ea.) | Watertight |
|---|---|---:|---|---:|---|
{chr(10).join(md_rows)}

## Shop Tolerances & Callouts
- **`robot_sled_plate_6061_mm.stl`:** Bottom face flatness `<= 0.05 mm`; `3×` **`M16 × 2.0` tapped through-bores** (`Ø14.0 mm` tap drill) accepting **New Way `S8013H03` nut housings** + **`S8013B06` (`M10×0.75 × 54 mm`) ball mounting screws** (`Pad A` centered on **`46 mm`-wide `+15 mm` CNC ear** at `Y = +125.0 mm`); plate underside sits at **`Z = 27.0 mm`** above granite (`14 mm` gimbal + `2.3 mm` washer + `4.3 mm` jam nut + `15.4 mm` `SMC KQ2L04-M3G` elbow clearance!); twin `88×46×3 mm` pockets accept optional `1.0 kg` C36000 brass ballast slugs (`4.0 → 5.0 kg` sled upgrade); `4× M4` holes fit `SO-101` `base_link`.
- **`target_sled_plate_6061_mm.stl`:** `3×` **`M16 × 2.0` tapped through-bores** (`Ø14.0 mm` tap drill for `S8013H03` at `A=[0,50]`, `B=[-130,-50]`, `C=[+130,-50] mm`); `4× M5` holes along `Y=-54 mm` mount the `340 mm` 4-slot anodized rail.
- **`rail_dock_funnel_frame_mm.stl`:** Print `0.2 mm` layer, `4` walls, `35%` gyroid infill, **no supports needed** if angled lip overhangs are tuned or printed with tree supports. Exact `35°` chamfered `±6 mm` Y-axis & outer X-axis lead-ins match `sim/generated/staride_bench_1g.xml`.
- **`cassette_solar_wing_mm.stl`:** Print **2×** (left & right solar staging); inner wall gap is **`42.0 mm`** (`5.0 mm/side` around `32.0 mm` solar foot).
- **`thandle_specimen_adapter_mm.stl`:** Print **5×** (2 trusses, 2 solar wings, 1 cal cube); wrap `16 mm` Ø stem in `0.5 mm` silicone grip tape to match simulated `μ=1.8` high-friction grasp pads.
"""
    (OUT_DIR / "README_SHOP_SPEC.md").write_text(readme, encoding="utf-8")
    print(f"[FAB] Wrote {OUT_DIR.relative_to(ROOT)}/fab_manifest.json and README_SHOP_SPEC.md")


if __name__ == "__main__":
    main()
