# Stage 05 — Real-Mesh Sim-to-Real Verification & GLB Workbench Pack

**Document ID:** `STR-SO101-PRD-SPEC-001`  
**Schema Version:** `2.0.0`  
**MuJoCo Engine:** `4.2.0` (`sim/staride_so101_real_mujoco.xml`, Jacobian DLS IK via `mj_jacSite`)  
**Generated (UTC):** `2026-12-29T06:20:04Z`  
**Unconstrained Baseline Status:** `ACTION_REQUIRED` (`TC-02` honestly fails unconstrained `4.0 kg / 440.6 mm`)  
**Envelope-Enforced + 5.0 kg Ballast Status:** **`PASS` (7/7 gates satisfied)**

---

## 1. Executive Summary

Replacing the Stage 1 synthetic box/capsule SO-101 arm with the real **`TheRobotStudio/SO-ARM100`** (`so101_new_calib.urdf`) CAD meshes, exact inertias, joint limits, and **`Feetech ST-3215-C047`** datasheet ratings uncovered **three critical real-world physics findings** before hardware fabrication:

1. **Tipping Margin @ Real `440.62 mm` Max Reach (`TC-02`):** At the baseline `4.0 kg` robot sled mass, lifting `400 g` at `440.62 mm` drops minimum air-pad load to **`1.39 N` static** and **`-0.31 N` dynamic (`1.5 m/s²`) — lifting off / tipping!**  
   **Remediation:** Add **`+1.0 kg` C36000 brass ballast slugs** at Pads B/C (`BOM-04`, raising robot sled to **`5.0 kg`**). Minimum load becomes **`4.66 N` static / `2.96 N` dynamic**, still under 20% of each `New Way S102501` air bearing's `80 N` ideal load capacity @ `60 psi`.
2. **Shoulder Torque Budget (`ST-3215-C047` @ 12 V):** Real `0.385 kg` pitching mass alone creates **`8.81 kg·cm` (`0.864 N·m`)** static gravity torque at `440.62 mm` horizontal reach. Adding `140 g` solar panel pushes peak reach to **`14.55 kg·cm`** — exceeding BOTH the **`10.0 kg·cm` datasheet rated continuous torque** and **`12.0 kg·cm` PRD firmware ceiling**!  
   **Remediation:** Enforce a **payload-aware firmware reach envelope** (`<= 305 mm` for `140 g` @ `10.0 kg·cm` rated). All four real rail docking slots (`X = [380, 460, 540, 620], Y = 586, Z = 98 mm`; `R = 264.0–287.3 mm`) operate cleanly at **`8.19–9.41 kg·cm` (`<= 10.0 kg·cm` rated continuous!)**.
3. **Rear-Hemisphere `shoulder_pan` Limit (`±110°`):** Real `SO-101` `shoulder_pan` range is `[-1.91986, +1.91986] rad` (`±110°`), not `±149°`. `truss_left/right` (`±69.9°`) and `solar_left/right` (`±103.8°`) are reachable, but **`cal_cube` at `(410, 135) mm` (`-154.7°`) is behind the arm's mechanical stop**. Relocate it into the forward hemisphere or treat it strictly as a static calibration/ballast fixture.

---

## 2. Synthetic Stage 1 → Real SO-101 (`SO-ARM100`) Delta Table

| Metric | Synthetic Stage 1 (`staride_so101_mujoco.xml`) | Real-Mesh Stage 5 (`staride_so101_real_mujoco.xml`) | Delta | Engineering Impact |
|---|---:|---:|---:|---|
| SO-101 Total Mass | 0.49 kg (est.) | **0.632006 kg** | +29.0% | Higher sled drift mass (`4.632 kg` total) |
| SO-101 Moving Mass | 0.350 kg | **0.485006 kg** | **+38.6%** | Higher coupled recoil & momentum |
| SO-101 Pitching Mass | 0.260 kg | **0.385000 kg** | **+48.1%** | Larger gravity moment on `shoulder_lift` |
| Max Horizontal Reach (`pan → TCP`) | 370.0 mm | **440.62 mm** (URDF 440.82 mm) | **+70.62 mm** | Longer lever arm exposes tipping & torque limits |
| Gripper Mechanism | Parallel slide (`0–25 mm`) | **Single revolute jaw (`[-10°, +100°]`)** | Real CAD | Matches physical SO-101 follower kit |
| `TC-01` Drift @ `0.02 mm/m` (30 s) | 14.552 mm | **15.345 mm** | +0.793 mm | Fine-leveling `<= 0.005 mm/m` mandatory |
| `TC-01` Drift @ `0.005 mm/m` (30 s) | 3.638 mm | **3.837 mm** | +0.199 mm | Passes `< 5.0 mm` across all 5 zones |
| `TC-02` 400 g Tipping (`4.0 kg` dyn) | 3.29 N | **-0.31 N (TIPS)** | -3.60 N | **`+1.0 kg` ballast (`5.0 kg`) → `2.96 N` dyn** |
| `TC-02` 140 g @ Max Reach Torque | 11.40 kg·cm | **14.55 kg·cm** | +3.15 kg·cm | Firmware reach envelope required; slots run `8.65–9.41` |
| `TC-03` Stage 1 Max Error (20 cyc) | 1.538 mm | **1.435 mm** (`±0.044°` enc) | -0.103 mm | Backlash `>= 0.08°` pushes outliers `> 2.0 mm` |
| `TC-04` Open-Loop Success Rate | 50% (12.25 mm) | **0% (22.03 mm)** | -50 pp | Real recoil miss dramatically stronger! |
| `TC-04` 120 Hz Visual Servo Rate | 100% (0.52 mm) | **100% (1.34 mm mean / 1.81 max)** | +0.82 mm | Still `< ±4.0 mm` V-groove capture cone |
| `TC-05` Stage 3 4-Module Docks | 40/40 (100%) | **40/40 (100%)**, `0` hits | 0 | Max robot `3.67 mm`, target `32.85 mm` |
| `TC-06` Watchdog Soft-Park | 96.0 ms | **142.0 ms** | +46.0 ms | Heavier arm inertia; still `<= 200 ms` |
| `TC-07` Momentum Error | 2.1936% | **2.1786%** | -0.015 pp | `0` drops, `2.0 ms` skew, real recoil `9.15°` yaw |

---

## 3. Real-Mesh FAT/SAT Test Matrix (`TC-01` – `TC-07`)

Source: [`reports/verification_report.json`](../verification_report.json)

| ID | Test Case | Criterion | Real-Mesh Result | Status |
|---|---|---|---|---|
| **TC-01** | Zero-Drift (30 s, 5 zones, `4.632 kg`) | `< 5.0 mm` | **`3.837 mm`** max @ `0.005 mm/m` (`15.345 mm` @ `0.02 mm/m`) | **PASS** |
| **TC-02** | Tipping (`400 g @ 440.6 mm`) & `ST-3215-C047` Torque | `Fz >= 1.5 N`; `τ <= 10.0` rated | Unconstrained `4 kg`: `1.39 N` stat / **`-0.31 N` dyn**, `14.55 kg·cm` @ `140 g`; **5.0 kg ballast + envelope: `2.96 N` dyn, slots `8.65–9.41 kg·cm <= 10.0` rated** | **ACTION_REQUIRED** *(ENVELOPE_PASS)* |
| **TC-03** | Stage 1 Clamped Repeatability (`20 cyc`, DLS IK) | `20/20`, `<= ±2.0 mm` | **`20/20`, mean `1.158 mm`, max `1.435 mm`**, peak `τ₂ = 10.40 kg·cm` (at `±0.044°` 12-bit encoder quant). *Backlash `0.08°`: `19/20 (2.38 mm)`; `0.15°`: `17–19/20 (2.21–3.09 mm)`.* | **PASS** |
| **TC-04** | Stage 2 Open-Loop vs 120 Hz Visual Servo | OL miss; VS `>= 95%` | OL **`0/20 (0%, 22.03 mm, 3.94 mm recoil)`** vs VS **`20/20 (100%, 1.34 mm mean, 1.81 mm max)`** | **PASS** |
| **TC-05** | Stage 3 Dual-Float 4-Module Assembly | `>= 90%`, `0` hits/breaches | **`40/40 (100%)`**, `0` bumper hits, `0` geofence breaches (`3.67 / 32.85 mm` max disp) | **PASS** |
| **TC-06** | 100 Hz Safety Watchdog Fault Injection | `<= 200 ms` soft-park | **`142.0 ms`** across low-air (`3.1 bar`), E-stop, and over-torque faults | **PASS** |
| **TC-07** | LeRobot 30 Hz Sync & Momentum Parity | `0` drops, `< 5 ms`, `< 10%` err | **`0` drops, `2.0 ms` skew, `2.1786%` error**, recoil `[-7.68, 0.54] mm, +9.15°` yaw | **PASS** |

### Real `SO-101` Payload-Aware Safe Reach Envelope (`TC-02`)

| Payload | Torque @ `440.6 mm` | Safe Reach (`10.0 kg·cm` Rated Cont.) | Safe Reach (`12.0 kg·cm` PRD Peak) | Tipping Safe Reach (`4.0 kg` Dyn) |
|---|---:|---:|---:|---:|
| `truss` (`120 g`) | `13.73 kg·cm` | **`320 mm`** | `385 mm` | `440 mm` |
| `solar_panel` (`140 g`) | `14.55 kg·cm` | **`305 mm`** | `360 mm` | `440 mm` |
| `cal_cube_300g` | `21.12 kg·cm` | **`210 mm`** | `255 mm` | `440 mm` |
| `cal_cube_400g` | `25.22 kg·cm` | **`180 mm`** | `215 mm` | `386 mm` (`440 mm` w/ `5.0 kg` sled!) |

---

## 4. Real-Mesh Pick-and-Place Dexterity Demo

Script: [`sim/run_dexterity_demo.py`](../../sim/run_dexterity_demo.py) · Summary: [`reports/dexterity_demo_report.json`](../dexterity_demo_report.json)  
Task: Pick **`truss_left` (`120 g`)** from `(0.240, 0.420, 0.0)` and dock onto **`rail_slot_1`** at `(0.380, 0.586, 0.098 m)` in Stage 2 (floating robot sled, `125 Hz` Jacobian DLS visual servoing, exact `-1.177 N` gravity payload wrench).

- **Grasp TCP Error:** **`1.436 mm`**
- **Dock TCP Error:** **`1.691 mm`**
- **Final Truss-to-Slot XY Error:** **`0.035 mm`** (seated flush at `Z = 0.098 m`)
- **Peak `shoulder_lift` Torque:** `12.00 kg·cm` (transient clamp at PRD ceiling; steady-state slot `8.90 kg·cm <= 10.0` rated)
- **Max Floating Sled Recoil:** **`5.71 mm` (`5.96°` yaw)**

| Proof Frame | Path |
|---|---|
| 01 Approach (hover, jaw open) | [`reports/renders/mujoco_dexterity_01_approach.png`](../renders/mujoco_dexterity_01_approach.png) |
| 02 Descend & Grasp | [`reports/renders/mujoco_dexterity_02_grasp.png`](../renders/mujoco_dexterity_02_grasp.png) |
| 03 Lift & Carry | [`reports/renders/mujoco_dexterity_03_carry.png`](../renders/mujoco_dexterity_03_carry.png) |
| 04 Dock & Release (`rail_slot_1`) | [`reports/renders/mujoco_dexterity_04_dock.png`](../renders/mujoco_dexterity_04_dock.png) |

---

## 5. Hardware-in-the-Loop (HIL) Readiness Notes

1. **Order `BOM-03` First (21-day Critical Path):** `New Way S102501` porous-carbon flat bearings (`6x`) — **explicitly confirm `13 mm` Grade 25 stainless steel tooling ball studs (sold separately per drawing!)**.
2. **Add `+1.0 kg` Brass Ballast (`BOM-04`):** Machine C36000 counterweight lugs at Pads B/C to bring `robot_base_sled` from `4.0 kg` to `5.0 kg` while keeping XY CoM centered and `Z_CoG <= 52 mm`.
3. **Firmware Torque & Reach Limiter (`BOM-06`):** Cap `ST-3215-C047` sustained commands to **`10.0 kg·cm`** (`12.0 kg·cm` transient peak ceiling) and enforce the payload reach table above inside the ROS2/LeRobot driver.
4. **Analog Pressure Divider (`BOM-05`):** `DFRobot SEN0257` outputs `0.5–4.5 V`; install a resistor voltage divider before the `3.3 V` `ESP32-S3` ADC pin.
5. **Hall Switch Part Note (`BOM-07`):** Legacy `Allegro A3144` is EOL — use `TI DRV5053` (linear analog) or `Allegro A1104` (digital drop-in).
6. **Workbench GLB Serving:** Open `workbench/staride_so101_workbench.html` over HTTP (e.g., `python -m http.server`) to activate all 14 real Blender `.glb` PBR meshes (`ASSETS: BLENDER GLB` badge). Opening via `file://` gracefully degrades to procedural geometry (`ASSETS: PROCEDURAL FALLBACK`).

---

## 6. Complete Digital Twin File Inventory

- **Blender Master:** `blender/staride_so101_testbed.blend` (`blender/build_staride_assets.py`)
- **Visual PBR Meshes (15 glTF 2.0 Y-up GLBs):** `assets/meshes/visual/*.glb` (`granite_table`, `gantry_vision`, `robot_sled`, `target_sled`, `truss`, `solar_panel`, `cal_cube`, 7× `so101_*_link`, `staride_full_assembly`)
- **Collision Meshes (13 watertight Z-up STLs):** `assets/meshes/collision/*.stl` + `assets/meshes/mesh_manifest.json`
- **URDF / OpenUSD / MJCF:**
  - `urdf/staride_so101_testbed.urdf`
  - `usd/staride_so101_testbed.usda`
  - `sim/staride_so101_real_mujoco.xml` *(active Phase 4 truth)*
  - `sim/staride_so101_mujoco.xml` *(preserved Stage 1 synthetic history)*
- **Verification & Demo Harness:** `sim/run_fat_verification.py`, `sim/run_dexterity_demo.py`, `scripts/validate_asset_parity.py`, `scripts/build_workbench.py`
- **Reports & Manifest:** `config/staride_agent_manifest.json` (`v2.0.0`), `reports/verification_report.json`, `reports/asset_parity_report.json`, `reports/dexterity_demo_report.json`
- **BOM:** `bom/bom_procurement.json` (`v2.0.0`, ₹358,000 / $4,264), `bom/bom_procurement.csv`
- **HTML5 3D Workbench:** `workbench/staride_so101_workbench.html` (`v2.0.0`, `node --check` clean)
- **Hardware Datasheets & Catalog:** `hardware/hardware_catalog.json`, `hardware/HARDWARE_CATALOG.md`, `hardware/datasheets/*.pdf` (10 PDFs), `hardware/images/*` (6 images), `hardware/specs/*.md` (8 spec cards)
- **Renders:** 4× Blender Cycles PNGs (`hero_3quarter`, `top_orthographic`, `sled_airbearing_detail`, `so101_arm_detail`) + 4× MuJoCo `4.2.0` dexterity proof PNGs (`mujoco_dexterity_01..04`)
