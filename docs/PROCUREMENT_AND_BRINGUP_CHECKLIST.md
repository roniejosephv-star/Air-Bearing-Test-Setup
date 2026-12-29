# Staride 1-G Air-Bearing POC Test Bench — Procurement, Fabrication & Live Bringup Checklist

* **Baseline:** Grade 0 Black Granite + Untethered HPA + Real `SO-ARM100` `SO-101` (`ST-3215-C047`)
* **Locked Total BOM:** **₹3,58,000 (\$4,264)** (`bom/bom_procurement.json`, `schema_version: 2.0.0`)
* **Critical Path:** **`BOM-03` (21-day lead)** — order Day 1!

---

## 1. Day-1 Procurement & PO Verification Checklist

| Step | BOM ID | Qty | Critical Spec / PO Trap to Verify | Lead | Status |
|---|---|---:|---|---:|---|
| 1 | **`BOM-03`** | 6 | New Way **`S102501`** (`Ø25 × 13 mm`, `70 N` granite / `80 N` lapped @ `60 psi / 4.14 bar`, `0.53 NLPM`, `M3×0.5` port). **SOLD SEPARATELY — add to same PO:** **`6×` New Way `S8013B06`** (`M10×0.75 × 54 mm` ball screw, `16 mm` hex jam nut, `2.3 mm` washer) + **`6×` New Way `S8013H03`** (`M10×0.75` I.D. / **`M16×2.0` O.D.** nut housing) + **`6×` SMC `KQ2L04-M3G`** (`M3×0.5` → `Ø4 mm` PU elbow). | **21 d** | `[ ]` |
| 2 | **`BOM-01`** | 1 | `1000 × 800 × 100 mm` Grade 0 Black Granite (`DIN 876`). Require serialized **flatness map certificate** (`local ≤ 0.005 mm`, `overall ≤ 0.015 mm`). | 14 d | `[ ]` |
| 3 | **`BOM-08`** | 1 | Decoupled `40×40L` gantry (`Z = 1200 mm`) + `FLIR BFS-U3-13Y3M-C` (or `Basler acA1300-200um`) global shutter + `6 mm` `f/1.4` lens + polarized LED ring (prevents granite specular glare on AprilTags!). | 12 d | `[ ]` |
| 4 | **`BOM-02`** | 1 | `45×90` stand + `3× M16×1.0` fine-pitch kinematic leveling jacks + `EPDM-2A2` `20×25 mm` perimeter bumpers + `0.02 mm/m` block level. | 10 d | `[ ]` |
| 5 | **`BOM-05`** | 2 | `0.35 L` 300-bar carbon HPA tank + dual-stage regulator (`4.5 bar`, `<0.08 bar` droop) + `Festo 5 µm` filter (`ISO 8573-1 [6:8:4]`) + `SMC` 3-way manifold + `SEN0257` transducer (use `3.3 V` resistor divider for `ESP32-S3` ADC!). | 10 d | `[ ]` |
| 6 | **`BOM-06`** | 1 | `SO-101` (`so101_new_calib`) kit + **`6×` Feetech `ST-3215-C047` (`12 V`)** + `12.8 V 5 Ah LiFePO4` battery. Confirm Waveshare/Feetech USB-to-TTL bus board included. | 10 d | `[ ]` |
| 7 | **`BOM-04`** | 2 | **CNC 6061-T6** plates per `fabrication/stls/robot_sled_plate_6061_mm.stl` (**`46 mm`-wide `+15 mm` Pad A ear**, `R=125 mm`, **`3× M16×2.0` tapped thru-bores** for `S8013H03`, `1.0 kg` brass ballast pocket) and `target_sled_plate_6061_mm.stl`. Plate underside sits at **`Z = 27.0 mm`** above granite. | 7 d | `[ ]` |
| 8 | **`BOM-07`** | 1 | `340 mm` 4-slot rail + **`rail_dock_funnel_frame_mm.stl`** (`35°` chamfered `±6 mm` lead-in, PLA-CF) + **`cassette_solar_wing_mm.stl`** (`42 mm` inner gap / `5.0 mm/side`) + `K&J D41 N42` magnets + `DRV5053` / `A1104` Hall sensors. | 5 d | `[ ]` |
| 9 | **`BOM-09`** | 1 | `NUC13ANHi5` mini-PC + `2× ESP32-S3-DevKitC-1` + `Schneider XB4BS8442` physical E-stop box. | 5 d | `[ ]` |

---

## 2. Incoming Mechanical Inspection & Bench Setup

1. **Granite & Stand (`BOM-01`/`02`):**
   - Clean granite with 99% IPA + lint-free wipes; verify zero burrs or scratches.
   - Level with `M16×1.0` jacks to **`≤ 0.005 mm/m`** (target: `<3.8 mm` drift over `30 s` on air bearings!).
   - Mount `EPDM` perimeter bumpers (`20 × 25 mm`, **center `Z = +28 mm`, span `+15.5..+40.5 mm`** so the `8 mm 6061-T6` baseplates hit the bumper instead of crushing the porous carbon air bearings!).
2. **Air Bearings & Pneumatics (`BOM-03`/`05`):**
   - Leak-check HPA regulators at `4.5 bar` static (`<0.05 bar` drop over `10 min`).
   - Confirm **`0.56–0.69 NLPM/pad`** clean dry air flow and `5 µm` fly height (`zero drag` finger-tap glide test across all 4 quadrants).
   - Verify **`Pad A` spherical socket** seats flush inside the `+15 mm` CNC ear (`R_tripod = 125 mm`, zero overhang).
3. **Overhead AprilTag Gantry (`BOM-08`):**
   - Mount corner tags `0–3` at `[42, 42]`, `[958, 42]`, `[958, 758]`, `[42, 758] mm` (matte laminated paper, zero gloss glare).
   - Mount sled tags `10` (robot sled) and `20` (target sled), specimen tags `30–34`.
   - Run `scripts/hw_bringup/run_live_bench_check.py --camera 0` → verify **`≥99%` detection @ `120 Hz`**, homography residual **`<1.0 mm`**, yaw error **`<0.3°`**.

---

## 3. Staged Real-Hardware Commissioning (`Stage 1 → 2 → 3`)

### Phase 1 — ST-3215 Bench SysID (`so101-sim2real`)
- Clamp SO-101 to workbench **with air bearings OFF**.
- Enforce **`12.0 kg·cm` (`40%`) firmware torque limit** via `Feetech` control table before enabling motion!
- Run:
  ```powershell
  .\.venv\Scripts\python.exe scripts\hw_bringup\run_real_sysid.py --port COM4 --dry-run
  # Remove --dry-run when connected to real USB-TTL bus + 12.8 V LiFePO4 + E-stop in hand:
  .\.venv\Scripts\python.exe scripts\hw_bringup\run_real_sysid.py --port COM4 --output reports\real_sysid_fit.json
  ```
- Compare measured `B_EMF`, `frictionloss`, `armature`, and backlash against `spec/staride_ssot.yaml` (`0.58 N·m·s/rad`, `0.052 N·m`, `0.028 kg·m²`, `±0.5°`).

### Phase 2 — Real Stage 1 (Clamped Sleds)
- Clamp both sleds with rubber stops (`air OFF`).
- Run `4/4` pick-and-place sequence; verify `S1–S4` Hall-effect latches trigger, `RMS τ₂ ≤ 6 kg·cm`, zero jaw-stem early contact.

### Phase 3 — Real Stage 2 (Robot Sled Floating)
- Pressurize **Robot Sled ONLY** (`4.14 bar`); keep Target Sled clamped.
- Run with **1.0 kg brass ballast installed** (`5.0 kg` option) first, then baseline `4.0 kg`. Log AprilTag recoil + Hall latches.

### Phase 4 — Real Stage 3 (Dual-Floating)
- Pressurize **BOTH** Robot and Target sleds (`4.14 bar`).
- Execute `4/4` ORU assembly; verify `truss_right` centers into `35°` chamfered dock funnel (`≤2 mm` latch), zero bumper slams, `MinPadFz` margin intact.
- Feed logged real CSV/JSON directly back into `workbench/staride_so101_workbench.html` for **Sim-vs-Real overlay comparison**!
