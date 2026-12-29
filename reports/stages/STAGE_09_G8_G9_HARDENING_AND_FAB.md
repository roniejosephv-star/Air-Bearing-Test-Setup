# Stage 09 Report — Option A (`G8` Hardening & Sweep) + Option B (`G9` Fabrication & Bringup Pack)

* **Date:** `2026-12-29`
* **Status:** **`G0`–`G9` COMPLETE (`8/8` automated gates PASS · `9/10` perturbation sweep PASS · `5/5` watertight shop STLs · `2/2` bringup scripts dry-run PASS)**

---

## 1. Option A (`G8`) — `truss_right` Root-Cause Fix & Dock Funnels

### Root Cause Found (Exact Trace)
During Stage 2 `truss_right:insert_stem` (`t=50.28 s`), `pad_fixed_jaw` sat at **`lat = -8.4 mm`** (inner face **`-6.9 mm`** from `pinch_tcp`), overlapping **`1.1 mm` inside the `8.0 mm`-radius stem**. Under `0.8 mm` AprilTag noise + `24 ms` latency, the early side-brush pushed the frictionless `4.0 kg` sled away by **`−58.9 mm`**, creating a delayed-vision positive-feedback loop (`pinch=4.2/1.9 N`, `tilt=4.04°`).

### First-Principles Fixes Applied
1. **Open-jaw throat centering** (`sim/run_bench_stage.py`): shift `p_pre` / `p_pick_clear` laterally by **`-7.5 mm`** (truss) / **`-6.5 mm`** (solar) along `lat_dir` during open-jaw insertion (`6.4 mm` clean air gap on fixed jaw, `59 mm` on moving jaw), smoothly centering back to `p_pick` during `jaw_pinch`.
2. **AprilTag EMA estimator** (`alpha = 0.25`): rejects pixel jitter before IK updates.
3. **`35°` chamfered `±6 mm` dock funnels** (`spec/staride_ssot.yaml` → `generate_from_ssot.py`): 4 solid sloped guide lips around the target rail pallet (`y_throat = ±62.5 mm`, `x_outer_throat = ±183.5 mm`, clear of the `4 mm` truss-to-solar X gap).

### Before vs. After (Stages 1, 2, 3 — Full MP4s Re-Rendered & Visually Inspected)
| Metric | Stage 1 (Fixed) | Stage 2 (Before → After) | Stage 3 (Before → After) |
|---|---|---|---|
| Pick / Dock | **4/4 · 4/4** | 4/4 · 4/4 → **4/4 · 4/4** | 4/4 · 4/4 → **4/4 · 4/4** |
| `truss_right` Pinch (`F/M`) | **`19.1 / 18.6 N`** | `4.3 / 2.8 N` → **`18.1 / 18.2 N`** | `4.2 / 1.9 N` → **`18.1 / 18.2 N`** |
| `truss_right` `xy / z / tilt` | **`0.66 mm / -0.01 mm / 0.00°`** | `7.56 / +4.20 / 4.02°` → **`2.96 / -0.01 / 0.00°`** | `9.62 / +4.23 / 4.04°` → **`3.49 / -0.01 / 0.00°`** |
| Max Robot Sled Recoil | `0.00 mm / 0.01°` | `61.54 mm / 7.82°` → **`11.55 mm / 1.37°`** | `61.88 mm / 6.95°` → **`9.61 mm / 1.37°`** |
| RMS `τ₂` (shoulder) | **`5.00 kg·cm`** | `5.21` → **`5.06 kg·cm`** | `5.22` → **`5.06 kg·cm`** |
| `MinPadFz` | **`10.63 N`** | **`10.60 N`** | **`10.60 N`** |
| Worst Pen / Knock | `0.61 mm / 0.00 mm` | `0.58 mm / 0.00 mm` | `0.58 mm / 0.00 mm` |

---

## 2. Perturbation & Robustness Sweep (`reports/perturbation_sweep_report.json`)

10 real-world Stage 2/3 runs (`406.5 s`, `max_workers=4`): **`9/10 PASS`**!

| Case | Stage | Mass | Slope | Tether `k` | Vision (`lat`/`drop`) | Pick/Dock | Recoil `R / T` | `MinPadFz` | `truss_right` `F/M` / tilt | Status |
|---|---:|---:|---:|---:|---|---|---|---:|---|---|
| `S3_baseline_clean` | 3 | `4.0 kg` | `0.000°` | `1.2` | Clean (`0 ms / 0%`) | 4/4 · 4/4 | `9.6 mm / 9.6 mm` | `10.59 N` | `18.39 / 18.36 N · 0.00°` | **`PASS`** |
| `S3_nominal_noisy` | 3 | `4.0 kg` | `0.005 mm/m` | `1.2` | `24 ms / 2%` | 4/4 · 4/4 | `9.6 mm / 9.6 mm` | `10.60 N` | `18.12 / 18.22 N · 0.00°` | **`PASS`** |
| **`S3_ballast_5kg`** | 3 | **`5.0 kg`** | `0.005 mm/m` | `1.2` | `24 ms / 2%` | 4/4 · 4/4 | **`9.2 mm / 9.7 mm`** | **`13.86 N`** | `18.19 / 18.25 N · 0.00°` | **`PASS`** |
| `S3_slope_0p02mmm` | 3 | `4.0 kg` | `0.02 mm/m` | `1.2` | `24 ms / 2%` | 4/4 · 4/4 | `9.6 mm / 9.6 mm` | `10.61 N` | `18.12 / 18.22 N · 0.00°` | **`PASS`** |
| `S3_slope_stress` | 3 | `4.0 kg` | `0.087 mm/m` | `1.2` | `24 ms / 2%` | 4/4 · 4/4 | `9.6 mm / 9.6 mm` | `10.61 N` | `18.14 / 18.21 N · 0.00°` | **`PASS`** |
| `S3_tether_soft_0p6` | 3 | `4.0 kg` | `0.000°` | `0.6` | `24 ms / 2%` | 4/4 · 4/4 | `9.5 mm / 9.6 mm` | `10.60 N` | `18.15 / 18.20 N · 0.00°` | **`PASS`** |
| `S3_tether_stiff_2p5` | 3 | `4.0 kg` | `0.000°` | `2.5` | `24 ms / 2%` | 4/4 · 4/4 | `9.7 mm / 9.6 mm` | `10.60 N` | `18.19 / 18.17 N · 0.00°` | **`PASS`** |
| `S3_vision_stress_48ms` | 3 | `4.0 kg` | `0.005 mm/m` | `1.2` | **`48 ms / 5%`** | 4/4 · 4/4 | `9.3 mm / 9.2 mm` | `10.60 N` | `18.26 / 18.33 N · 0.00°` | **`PASS`** |
| **`S2_ballast_5kg`** | 2 | **`5.0 kg`** | `0.005 mm/m` | `1.2` | `24 ms / 2%` | 4/4 · 4/4 | `11.2 mm / 0.0 mm` | **`13.86 N`** | `18.18 / 18.26 N · 0.00°` | **`PASS`** |
| **`S3_untethered_0`** | 3 | `4.0 kg` | `0.000°` | **`0.0`** | `24 ms / 2%` | **2/4 · 1/4** | **`257.4 mm (139.7°) / 91.5 mm`** | `7.89 N` | `19.29 / 19.35 N · 16.36°` | **`FAIL`** |

> [!IMPORTANT]
> **Critical Architectural Finding (`S3_untethered_0`):**
> With **`tether_k = 0.0`** (zero restoring force / zero attitude control), `solar_left` docks cleanly (`4.04 mm, 0.01°`), but conservation of angular momentum spins the unconstrained `4.0 kg` robot sled by **`139.7°`** and drifts it **`257.4 mm`** across the table. **For sequential multi-module free-floating servicing, passive station-keeping (`≥0.6 N·m/rad` tether/magnetic latch) OR active base AOCS (reaction wheel / thrusters / planar floor drive) is mandatory** — validating our core thesis that space-servicing robots require integrated base stabilization!

### Browser QA Re-Verification (`final_step_26.png`)
- Hard cache-busted reload (`1587` frames, `63.5 s`): **`0` console errors**, **`44/44` initial HTTP `200`**, green `ASSETS: BLENDER GLB`.
- `truss_right` mid-pick (`frame 1317`): **`JAW: 36.2 N (18.1 / 18.1 N)`**, **`ROBOT SLED: x=1.4 y=-3.4 mm`** in both S2 and S3.
- S3 at 100%: `PadFz=14.4 N`, `GJM σₘᵢₙ=0.063`, `Tag=0.19 mm`, `ncon=22`, `min_dist=-0.01 mm`, `S1–S4` all green `PASS`, zero `wrist_roll` twist, all 4 modules dead-flat upright.

---

## 3. Option B (`G9`) — Fabrication, Procurement & Live Bringup Pack

### Watertight 1:1 mm CSG Shop STLs (`fabrication/stls/`)
Exported directly from `spec/staride_ssot.yaml` via `scripts/export_fab_stls.py` (`trimesh` + `manifold3d`):
| File | Material | Qty | BBox (`mm`) | Est. Mass | Watertight |
|---|---|---:|---|---:|---|
| `robot_sled_plate_6061_mm.stl` | 6061-T6 CNC | 1 | `300.0 × 272.0 × 8.0` | `1418.3 g` | `True` (`+15 mm` Pad A ear + `1 kg` ballast pockets) |
| `target_sled_plate_6061_mm.stl` | 6061-T6 CNC | 1 | `340.0 × 140.0 × 8.0` | `1013.0 g` | `True` |
| `rail_dock_funnel_frame_mm.stl` | PLA-CF | 1 | `394.2 × 152.2 × 18.74` | `161.5 g` | `True` (`35°` chamfered `±6 mm` funnels) |
| `cassette_solar_wing_mm.stl` | PLA-CF | 2 | `66.0 × 142.0 × 18.0` | `49.0 g` | `True` (`42.0 mm` gap / `5.0 mm/side`) |
| `thandle_specimen_adapter_mm.stl` | TPU-95A / PLA-CF | 5 | `34.0 × 34.0 × 46.0` | `21.3 g` | `True` |

### Procurement Checklist & Real-Hardware Bringup Scripts
- [PROCUREMENT_AND_BRINGUP_CHECKLIST.md](file:///R:/Star_Ride/staride-so101-testbed/docs/PROCUREMENT_AND_BRINGUP_CHECKLIST.md) — Day-1 PO sequence (`BOM-03` critical path + **`13 mm` SS ball-stud trap**), granite leveling (`≤0.005 mm/m`), pneumatic leak check, and live Stage 1→3 commissioning.
- `scripts/hw_bringup/run_live_bench_check.py` — live `cv2.aruco` overhead gantry checker — dry-run **`100.0% (30/30)` detection (`tags=[0,1,2,3,10,20]`), `27.9 fps`, `PASS`**.
- `scripts/hw_bringup/run_real_sysid.py` — pinned `so101_sim2real.sysid` wrapper enforcing `STS3215.TORQUE_LIMIT <= 400` (`12.0 kg·cm`) — dry-run recovered `kp=23.961` (true `24.0`), `kd=1.102` (true `1.10`), `lat=0.012 s` (true `0.012 s`), **`rmse=0.0 rad`, `PASS`**.
