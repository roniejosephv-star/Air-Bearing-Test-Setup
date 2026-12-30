<div align="center">

# Staride Air-Bearing Test Setup

### Earth `1-G` Free-Floating Robotics POC Test Bench for Orbital Data-Center Servicing

*From datasheet & Blender 5.3.1 Cycles CAD → cross-format parity (**URDF · OpenUSD · MuJoCo 4.2.0**) → real-contact 4-module pick-and-place → **interactive Three.js GLB digital twin** → **fabrication-ready CNC shop drawings & locked BOM**.*

[![Gates](https://img.shields.io/badge/Gates-G0--G11_PASS-16a34a?style=flat-square)](docs/TASK_GATES.md)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-4.2.0-2563eb?style=flat-square)](sim/generated/staride_bench_1g.xml)
[![OpenUSD](https://img.shields.io/badge/OpenUSD-26.11-0ea5e9?style=flat-square)](usd/staride_so101_testbed.usda)
[![Blender](https://img.shields.io/badge/Blender-5.3.1_Cycles-f97316?style=flat-square)](blender/staride_so101_testbed.blend)
[![Robot](https://img.shields.io/badge/Arm-LeRobot_SO--101_%2F_ST--3215-ef4444?style=flat-square)](hardware/HARDWARE_CATALOG.md)
[![BOM](https://img.shields.io/badge/Locked_BOM-%E2%82%B93.58L_%2F_%244.26k-0f172a?style=flat-square)](bom/bom_procurement.json)

<br>

<img src="reports/renders/hero_3quarter.png" alt="Staride 1-G Air-Bearing POC Test Bench — Blender 5.3.1 Cycles Render" width="92%">

</div>

---

## Why This Project Exists

Before flying robotic servicing hardware to maintain **orbital data centers**, you need a **buildable, low-cost Earth `1-G` POC test bench** that reproduces free-floating reaction dynamics in the lab. This repository delivers the complete **single-source-of-truth (`SSOT`) simulation, digital-twin, and fabrication package** for a dual-floating planar air-bearing testbed carrying the open-source **LeRobot SO-101 (`ST-3215-C047`)** 6-DOF manipulator — verified zero-cheat in MuJoCo before cutting a single millimeter of aluminum.

- **Real Contact Physics Only:** Zero `contype=0` cheats, zero specimen teleporting, zero synthetic `0-G` thrusters inside the passive `1-G` bench.
- **Exact COTS Hardware:** Modeled to the millimeter against official **New Way `S102501` Rev F**, **`S8013B06`**, **`S8013H03`**, **SMC `KQ2L04-M3G`**, **Feetech `ST-3215-C047`**, and **TheRobotStudio `SO-ARM100`** datasheets.
- **Shop-Ready Deliverables:** `5/5` watertight `1:1 mm` CNC/3D-print STLs, **4-sheet 2D blueprint PDF**, Vendor RFQ pack, and real-hardware bringup scripts.

---

## Watch It Run — Dual-Floating 4-Module Assembly

Both simulations execute **zero-cheat real-contact 4-module pick-and-place** (`2×` upright solar wings + `2×` lattice truss bays) using the ST-3215 `4096`-tick servo twin (`B_EMF = 0.58`, `12.0 kg·cm` firmware cap), noisy `cv2.aruco` AprilTag overhead tracking (`24 ms` latency + `2%` dropout + EMA filter), and `35°` chamfered `±6 mm` rail dock funnels.

<table>
  <tr>
    <th width="50%">Stage 3 — Dual-Floating Bench (Passive + Tether)</th>
    <th width="50%">G10 — Unconstrained Free-Float (<code>tether_k = 0</code>) + RW &amp; Cold-Gas AOCS</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/stage3_dual_float_demo.gif" alt="Stage 3 Dual-Floating 4-Module Pick and Place" width="100%">
      <br><sub><b>4/4 Pick · 4/4 Dock · 0.00° Tilt</b> | Recoil R=16.5 mm / T=16.6 mm | MinPadFz=10.64 N<br>
      <a href="reports/renders/bench_stage3_4mod.mp4">Download full MP4 (15.4 MB)</a></sub>
    </td>
    <td align="center">
      <img src="docs/assets/g10_freefloat_aocs_demo.gif" alt="G10 Unconstrained Free-Float with Physical Reaction Wheel and Cold-Gas Thrusters" width="100%">
      <br><sub><b>4/4 Pick · 4/4 Dock · 0.00° Tilt</b> | RW 0.12 N·m / 39.7 rad/s | RCS 6.87 N·s (8.4% tank)<br>
      <a href="reports/renders/g10_freefloat_aocs_4mod.mp4">Download full MP4 (15.2 MB)</a></sub>
    </td>
  </tr>
</table>

---

## Interactive 3D Digital-Twin Workbench (Three.js + Blender GLBs)

Replay the verified **Stage 1 (Clamped)**, **Stage 2 (Robot Float)**, and **Stage 3 (Dual Float)** MuJoCo trajectories (`staride_replay_v2`) in the browser with **exact 6-DOF `SO-101` kinematics** (including `wrist_roll` parity), live **3-pad `Fz` tipping loads**, **`GJM σₘᵢₙ`**, **AprilTag residual**, split jaw forces, and `S1`–`S4` Hall-effect dock latches.

<div align="center">
<img src="docs/assets/workbench_stage3.png" alt="Staride HTML5 GLB 3D Engineering Workbench — Stage 3 Dual Float" width="92%">
</div>

> **Run locally:** Serve the repo root (`python -m http.server 8765 --bind 127.0.0.1`) and open `http://127.0.0.1:8765/workbench/staride_so101_workbench.html`.

---

## Real COTS Air-Bearing Stack & Hardware Realism

Auditing New Way's official **`S102501` Rev F drawing** caught and fixed 6 critical hardware/CAD mismatches: proper spherical ball-gimbal clearance (`Z_plate_bot = 27.0 mm`), real **`M16×2.0` tapped thru-bores** (replacing blind pockets that would pinch the bearing), `46 mm` `Pad A` mounting ear, and a **raised `EPDM` perimeter bumper (`Z = +15.5..+40.5 mm`)** so impacts hit the `8 mm 6061-T6` aluminum plate instead of crushing the porous carbon air bearings.

<table>
  <tr>
    <th width="50%">New Way <code>S102501</code> + <code>S8013B06</code> + <code>S8013H03</code> Close-Up</th>
    <th width="50%">Overhead Plan View (AprilTags &amp; Solar Cassettes)</th>
  </tr>
  <tr>
    <td align="center">
      <img src="reports/renders/sled_airbearing_detail.png" alt="Blender Cycles Close-Up of New Way S102501 Air Bearing Mount" width="100%">
      <br><sub>Exact Ø25×13 mm porous carbon pad, Ø13 mm ball socket at Z=13.51 mm, 16 mm jam nut &amp; SMC <code>KQ2L04-M3G</code> elbow</sub>
    </td>
    <td align="center">
      <img src="reports/renders/top_orthographic.png" alt="Top Orthographic View with AprilTags and Solar Cassettes" width="100%">
      <br><sub>Unified inside-out layout, <code>tag36h11</code> fiducials (IDs 0–3, 10–12, 20–22, 30–34), 42 mm solar cassette gap (5 mm/side)</sub>
    </td>
  </tr>
</table>

---

## Fabrication-Ready 2D Shop Drawings & Locked BOM

All `5` shop STLs are **watertight, `1:1 mm` exact CSG** (`manifold3d`) generated directly from `spec/staride_ssot.yaml`, paired with a **4-sheet 300 DPI orthographic PDF** and ready-to-send Vendor RFQ pack.

<div align="center">
<img src="fabrication/drawings/sheet1_robot_sled_plate.png" alt="2D Shop Drawing Sheet 1 — Robot Base Sled Plate (CNC 6061-T6)" width="88%">
<br><sub><a href="fabrication/drawings/Staride_1G_POC_Shop_Drawings.pdf"><b>Download 4-Sheet Shop Drawings PDF (1.27 MB)</b></a> · <a href="fabrication/VENDOR_RFQ_PACK.md">Vendor RFQ Pack</a> · <a href="fabrication/README_SHOP_SPEC.md">Shop STLs Spec</a> · <a href="docs/PROCUREMENT_AND_BRINGUP_CHECKLIST.md">PO &amp; Bringup Checklist</a></sub>
</div>

<details>
<summary><b>Locked BOM Summary — ₹3,58,000 ($4,264 USD) · 21-Day Critical Path (click to expand)</b></summary>

| BOM ID | Subsystem | Key COTS SKU(s) | Qty | Line (₹) | Line ($) | Lead |
|---|---|---|---:|---:|---:|---:|
| **BOM-01** | Guide Surface | Grade 0 Black Granite `1000×800×100 mm` (`DIN 876`, flatness map) | 1 | ₹65,000 | $774 | 14 d |
| **BOM-02** | Stand & Leveling | Bosch Rexroth `45×90` + `3× M16×1.0` feet + `EPDM` bumpers + `INSIZE 4903-150A` | 1 | ₹28,000 | $333 | 10 d |
| **BOM-03** | Air Bearings *(CP)* | **New Way `S102501` + `S8013B06` + `S8013H03` + SMC `KQ2L04-M3G`** | 6 | ₹87,000 | $1,038 | **21 d** |
| **BOM-04** | Sled Plates & Ballast | CNC `6061-T6` (`M16×2.0` bores, `Pad A` ear) + `C36000` brass ballast | 2 | ₹24,000 | $286 | 7 d |
| **BOM-05** | Pneumatics (HPA) | `0.35 L` 300-bar carbon tank + dual-stage reg (`4.5 bar`) + Festo `5 µm` filter | 2 | ₹37,000 | $440 | 10 d |
| **BOM-06** | Manipulator | LeRobot `SO-101` (`6×` Feetech `ST-3215-C047`) + `12.8 V 5 Ah LiFePO4` | 1 | ₹26,000 | $310 | 10 d |
| **BOM-07** | Rail & Specimens | `340 mm` 4-slot rail + `35°` dock funnels + `D41 N42` + `DRV5053` + ORUs | 1 | ₹11,000 | $131 | 5 d |
| **BOM-08** | Overhead Metrology | `40×40L` gantry + `FLIR BFS-U3-13Y3M-C` 170 fps + `6 mm` lens + polarized LED | 1 | ₹42,000 | $500 | 12 d |
| **BOM-09** | Edge Compute & Safety | `NUC13ANHi5` + `2× ESP32-S3-DevKitC-1` + Schneider `XB4BS8442` E-stop | 1 | ₹38,000 | $452 | 5 d |
| **TOTAL** | | **Zero unbudgeted servo upgrades** | | **₹3,58,000** | **$4,264** | **21 d** |

</details>

---

## Single-Source-of-Truth Architecture

```mermaid
flowchart LR
    SSOT["spec/staride_ssot.yaml<br/>(Single Source of Truth)"] --> GEN["scripts/generate_from_ssot.py"]
    SSOT --> BLEND["blender/build_staride_assets.py<br/>(Blender 5.3.1 Cycles)"]
    SSOT --> FAB["scripts/export_fab_stls.py<br/>+ generate_shop_drawings.py"]

    BLEND --> GLB["assets/meshes/visual/*.glb<br/>+ collision/*.stl"]
    GEN --> MJCF["sim/generated/staride_bench_1g.xml<br/>(MuJoCo 4.2.0)"]
    GEN --> URDF["urdf/staride_so101_testbed.urdf"]
    GEN --> USD["usd/staride_so101_testbed.usda<br/>(OpenUSD 26.11)"]

    MJCF --> RUN["run_bench_stage.py (S1/S2/S3)<br/>+ run_g10_freefloat_aocs.py"]
    RUN --> REPLAY["reports/trajectories/<br/>staride_replay_v2_stage*.json"]
    GLB --> WEB["workbench/<br/>staride_so101_workbench.html"]
    REPLAY --> WEB

    FAB --> SHOP["fabrication/stls/*.stl<br/>+ Shop Drawings PDF + RFQ"]
    HW["scripts/hw_bringup/<br/>run_real_sysid.py + live_bench_check.py"] --> REAL["Physical 1-G POC Bench<br/>(so101_sim2real + cv2.aruco)"]
```

---

## Verified Benchmark Results (`G0` → `G11`)

### End-to-End 4-Module Assembly Comparison
| Run Configuration | Pick / Dock | Peak / RMS `τ₂` | Robot Recoil | Target Recoil | `MinPadFz` | Worst Pen / Knock | Dock Tilt |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Stage 1** — Clamped | **4/4 · 4/4** | `12.00 / 5.00 kg·cm` | `0.00 mm / 0.01°` | `0.01 mm` | `10.65 N` | `0.60 / 0.00 mm` | `0.00°` |
| **Stage 2** — Robot Float (`tether_k=1.2`) | **4/4 · 4/4** | `12.00 / 5.03 kg·cm` | `19.93 mm / 4.78°` | `0.01 mm` | `10.64 N` | `0.58 / 0.00 mm` | `0.00°` |
| **Stage 3** — Dual Float (`tether_k=1.2`) | **4/4 · 4/4** | `12.00 / 5.04 kg·cm` | `16.52 mm / 4.24°` | `16.57 mm` | `10.64 N` | `0.58 / 0.00 mm` | `0.00°` |
| **`S3_ballast_5kg`** (`+1 kg` brass) | **4/4 · 4/4** | `12.00 / 5.05 kg·cm` | `14.87 mm / 4.35°` | `16.97 mm` | **`13.90 N`** | `0.58 / 0.00 mm` | `0.00°` |
| **`S3_untethered_0`** (`k=0`, no AOCS) | `3/4 · 0/4` | `12.00 / 6.79 kg·cm` | `287.4 mm / 160.6°` | `151.9 mm` | `8.31 N` | `4.38 / 346.1 mm` | `0–87°` |
| **`G10`** (`k=0` + **RW & Cold-Gas AOCS**) | **4/4 · 4/4** | `12.00 kg·cm` | **`15.4 mm / 5.09°`** | `20.7 mm` | `10.62 N` | `0.00°` all docks | **`0.00°`** |

> **Key Architectural Insight:** A 10-case perturbation sweep (`reports/perturbation_sweep_report.json`) passed **`9/10`** stabilized cases (`0.00–0.087 mm/m` slope, `k = 0.6–2.5 N·m/rad`, `4.0/5.0 kg` sleds, up to `48 ms / 5%` AprilTag dropout). Only unstabilized `tether_k = 0.0` spun `160.6°` by conservation of angular momentum — and adding a physical `Ø120×10 mm` reaction wheel + `±0.40 N` cold-gas HPA micro-thrusters (`G10`) restored **`4/4` docks** using only **`8.4%`** of the onboard `0.35 L` tank!

### Gated Execution Status ([`docs/TASK_GATES.md`](docs/TASK_GATES.md))
| Gate | Status | Scope |
|---|---|---|
| `G0`–`G3` | `PASS` | Plugin/pinning, `16/16` cross-format parity, ST-3215 servo twin (`5/5`), `cv2.aruco` AprilTag tracker (`3/3`) |
| `G4`–`G6` | `PASS` | Stage 1 Clamped, Stage 2 Robot Float, Stage 3 Dual Float (`4/4`, `0.00°` tilt, MP4s inspected) |
| `G7` | `PASS` | Three.js GLB workbench (`wrist_roll` fixed, Node FK `9/9`, Browser QA `0` errors / `44/44` HTTP `200`) |
| `G8`–`G9` | `PASS` | Open-jaw centering + `35°` funnels + `9/10` sweep + `5/5` shop STLs + PO checklist + dry-run bringup scripts |
| `G10`–`G11` | `PASS` | Unconstrained free-float RW+RCS AOCS (`4/4`) + exact COTS New Way `S102501` rebuild + 4-sheet PDF & RFQ |

---

## Quick Start

### 1. Clone (with pinned submodules) & Bootstrap Environment
```powershell
git clone --recurse-submodules https://github.com/roniejosephv-star/Air-Bearing-Test-Setup.git
cd Air-Bearing-Test-Setup
.\scripts\bootstrap_windows.ps1
```

### 2. Verify All Gates (`G0`–`G7`)
```powershell
.\.venv\Scripts\python.exe scripts\check_gate.py --all
.\.venv\Scripts\python.exe scripts\validate_asset_parity.py
```

### 3. Launch the Interactive 3D Workbench
```powershell
.\.venv\Scripts\python.exe -m http.server 8765 --bind 127.0.0.1
# Open http://127.0.0.1:8765/workbench/staride_so101_workbench.html
```

### 4. Run MuJoCo Simulations & Real-Hardware Bringup
```powershell
# Passive 1-G air-bearing bench (Stage 1 / 2 / 3)
.\.venv\Scripts\python.exe -u sim\run_bench_stage.py --stage 3 --tether-k-nm 1.2 --noisy-vision

# Unconstrained free-float (tether_k = 0.0) w/ physical reaction wheel & cold-gas thrusters
.\.venv\Scripts\python.exe -u sim\run_g10_freefloat_aocs.py

# Hardware bringup dry-runs (remove --dry-run on live bench!)
.\.venv\Scripts\python.exe scripts\hw_bringup\run_live_bench_check.py --dry-run
.\.venv\Scripts\python.exe scripts\hw_bringup\run_real_sysid.py --dry-run
```

---

## Repository Structure

```text
Air-Bearing-Test-Setup/
├── spec/staride_ssot.yaml               # Single source of truth (COTS dims, poses, actuators)
├── blender/build_staride_assets.py      # Reproducible Blender 5.3.1 PBR + Cycles builder
├── assets/meshes/{visual,collision}/    # 15 PBR .glb + 14 watertight .stl (incl. S102501)
├── urdf/staride_so101_testbed.urdf      # Unified real-scale URDF (matches SO-ARM100 verbatim)
├── usd/staride_so101_testbed.usda       # Self-contained OpenUSD 26.11 UsdPhysics stage
├── sim/
│   ├── generated/staride_bench_1g.xml   # Generated 1-G passive bench MJCF (zero cheats)
│   ├── bench/                           # ST-3215 adapter, AprilTag tracker, SE(2) GJM/RNS
│   ├── run_bench_stage.py               # Stage 1 / 2 / 3 runner (emits staride_replay_v2)
│   ├── run_g10_freefloat_aocs.py        # G10 physical RW + cold-gas HPA micro-thruster demo
│   └── run_perturbation_sweep.py        # 10-case robustness matrix
├── workbench/staride_so101_workbench.html # Interactive Three.js GLB digital twin
├── fabrication/
│   ├── stls/                            # 5 watertight 1:1 mm CNC & PLA-CF shop STLs
│   ├── drawings/                        # 4-sheet 300 DPI PDF blueprints + PNGs
│   └── VENDOR_RFQ_PACK.md               # Ready-to-send RFQ emails & CSV line items
├── hardware/                            # Verified COTS datasheets (PDFs), specs & catalog
├── bom/bom_procurement.{json,csv}       # Physics-locked BOM (₹3,58,000 / $4,264)
├── scripts/hw_bringup/                  # Live gantry vision & so101_sim2real SysID scripts
├── docs/                                # TASK_GATES, PROCUREMENT_AND_BRINGUP_CHECKLIST, assets
├── reports/                             # Stage 00–10 reports, MP4 videos, sweep JSONs
└── third_party/LOCK.md                  # Pinned upstream open-source references
```

---

## Upstream Credits & License

- **[`TheRobotStudio/SO-ARM100`](https://github.com/TheRobotStudio/SO-ARM100)** (Apache-2.0) — Official `so101_new_calib.urdf` & CAD meshes.
- **[`Aron0709/so101-sim2real`](https://github.com/Aron0709/so101-sim2real)** (MIT, submodule) — ST-3215 `ServoBank`, Feetech protocol & SysID fitting.
- **[`ashBabu/SMASHe`](https://github.com/ashBabu/SMASHe)** (submodule, read-only analytical reference — no upstream LICENSE file; no source copied verbatim) — Planar GJM/RNS reference equations.
- **Original work in this repository:** Licensed under the terms in [`LICENSE`](LICENSE).
