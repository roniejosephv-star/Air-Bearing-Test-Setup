# Staride 1-G Air-Bearing POC — Shop Fabrication Package (`fabrication/`)

All STLs are exported **1:1 in millimeters (`mm`)**, **watertight**, directly from `spec/staride_ssot.yaml` via `scripts/export_fab_stls.py` (`manifold3d` exact CSG).

| STL File | Process / Material | Qty | Bounding Box (`mm`) | Est. Mass (ea.) | Watertight |
|---|---|---:|---|---:|---|
| `robot_sled_plate_6061_mm.stl` | 6061-T6 CNC | 1 | `300.0 × 272.0 × 8.0` | 1418.3 g | PASS |
| `target_sled_plate_6061_mm.stl` | 6061-T6 CNC | 1 | `340.0 × 140.0 × 8.0` | 1013.0 g | PASS |
| `rail_dock_funnel_frame_mm.stl` | PLA-CF 3D Print | 1 | `394.2 × 152.2 × 18.74` | 161.5 g | PASS |
| `cassette_solar_wing_mm.stl` | PLA-CF 3D Print | 2 | `66.0 × 142.0 × 18.0` | 49.0 g | PASS |
| `thandle_specimen_adapter_mm.stl` | TPU-95A / PLA-CF | 5 | `34.0 × 34.0 × 46.0` | 21.3 g | PASS |

## Shop Tolerances & Callouts
- **`robot_sled_plate_6061_mm.stl`:** Bottom face flatness `<= 0.05 mm`; `3×` Ø26 mm air-pad seats + `M8` ball-stud bores (`Pad A` centered on `+15 mm` CNC ear at `Y = +125.0 mm`); twin `88×46×3 mm` pockets accept optional `1.0 kg` C36000 brass ballast slugs (`4.0 → 5.0 kg` sled upgrade); `4× M4` holes fit `SO-101` `base_link`.
- **`target_sled_plate_6061_mm.stl`:** `3×` Ø26 mm air-pad seats (`A=[0,50]`, `B=[-130,-50]`, `C=[+130,-50] mm`); `4× M5` holes along `Y=-54 mm` mount the `340 mm` 4-slot anodized rail.
- **`rail_dock_funnel_frame_mm.stl`:** Print `0.2 mm` layer, `4` walls, `35%` gyroid infill, **no supports needed** if angled lip overhangs are tuned or printed with tree supports. Exact `35°` chamfered `±6 mm` Y-axis & outer X-axis lead-ins match `sim/generated/staride_bench_1g.xml`.
- **`cassette_solar_wing_mm.stl`:** Print **2×** (left & right solar staging); inner wall gap is **`42.0 mm`** (`5.0 mm/side` around `32.0 mm` solar foot).
- **`thandle_specimen_adapter_mm.stl`:** Print **5×** (2 trusses, 2 solar wings, 1 cal cube); wrap `16 mm` Ø stem in `0.5 mm` silicone grip tape to match simulated `μ=1.8` high-friction grasp pads.
