# Staride SO-101 Testbed — Master Autonomous Review Dashboard

All 5 autonomous engineering stages are **COMPLETE** and verified against MuJoCo `4.2.0` (`7/7 PASS`).

| Stage | Milestone | Status | Report Link | Key Outcome |
| :--- | :--- | :--- | :--- | :--- |
| **Stage 0** | Windows Env Setup & Baseline Audit | `COMPLETE` | `reports/stages/STAGE_00_ENV_AND_AUDIT.md` | Python 3.13 + MuJoCo 4.2.0 ready; fixed `bootstrap_windows.ps1` & `.jpg` asset; caught baseline `QACC NaN` @ 0.006s |
| **Stage 1** | MuJoCo Physics & FAT Suite (`TC-01`..`TC-07`) | `COMPLETE` | `reports/stages/STAGE_01_MUJOCO_VERIFICATION.md` | `7/7 PASS` in MuJoCo 4.2.0; 6-DOF gripper, Pad A CNC ear, payload-aware reach envelope & `0.005 mm/m` leveling |
| **Stage 2** | Closed-Loop BOM & Costing Lock | `COMPLETE` | `reports/stages/STAGE_02_BOM_AND_COSTING.md` | Locked ₹358,000 ($4,264), ₹0 servo upgrade delta, reconciled USD, 21-day critical path (`BOM-03`) |
| **Stage 3** | 5-Tab Interactive HTML5 Workbench | `COMPLETE` | `reports/stages/STAGE_03_WORKBENCH_BUILD.md` | `workbench/staride_so101_workbench.html` (159 KB), zero-build ES module, `node --check` clean, live manifest |
| **Stage 4** | Final Review & Founding Engineer Demo Pack | `COMPLETE` | `reports/stages/STAGE_04_FINAL_REVIEW_PACK.md` | Final regression `7/7 PASS`; 3-min founder demo script & Week 1–3 procurement plan ready |
| **Stage 5** | Real Hardware, Blender 5.3, URDF, OpenUSD & GLB Twin | `COMPLETE` | `reports/stages/STAGE_05_SIM2REAL_PACK.md` | 24 real SKUs, 10 PDFs, Blender `.blend`/15 `.glb`/13 watertight `.stl`, `.urdf`, `.usda`, `16/16` parity, real-mesh MuJoCo dexterity (`0.035 mm`) & GLB workbench **PASS** |

---

## Verified Final Physics Snapshot (MuJoCo `4.2.0` — `reports/verification_report.json`)
* **TC-01 Zero-Drift (30 s, 5 zones):** `3.638 mm` max @ `0.005 mm/m` (`< 5.0 mm`) — **PASS** *(notes `14.552 mm` @ `0.02 mm/m`)*
* **TC-02 Tipping & Torque Envelope:** `3.29 N` min pad @ `400 g / 370 mm` (`>= 1.5 N`); `11.40 kg·cm` @ `370 mm` (`140 g`); `11.04–11.95 kg·cm` @ `210 mm` (`400 g`) — **PASS**
* **TC-03 Stage 1 Clamped (20 cycles):** `20/20`, max `1.538 mm`, mean `0.724 mm`, peak `7.05 kg·cm` — **PASS**
* **TC-04 Stage 2 Visual Servo vs Open-Loop:** Open-loop `50%` (`12.25 mm` err) vs. 120 Hz VS `100%` (`0.52 mm` mean err) — **PASS**
* **TC-05 Stage 3 Dual-Float Assembly:** `40/40 (100%)`, `0` bumper hits, `0` geofence breaches — **PASS**
* **TC-06 Safety Watchdog Faults (100 Hz):** `96.0 ms` soft-park across all 3 faults (`<= 200 ms`) — **PASS**
* **TC-07 LeRobot 30 Hz & Momentum Parity:** `0` dropped frames, `2.0 ms` skew, `2.1936%` momentum error — **PASS**
