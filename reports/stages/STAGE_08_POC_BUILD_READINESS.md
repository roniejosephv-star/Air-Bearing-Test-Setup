# Stage 08 Report — Staride 1-G Air-Bearing POC Test-Bench Go/No-Go Build Readiness

* **Status:** **`CONDITIONAL GO` (Build-Ready with 3 Mechanical Recommendations)**
* **Scope:** Earth `1-G` Planar Air-Bearing POC Test Bench (`Stage 1` Clamped → `Stage 2` Robot Sled Floating → `Stage 3` Dual-Floating: Robot + Target Rail Sleds) proving orbital data-center service-layer robotic pick-and-place feasibility prior to flight hardware.
* **Date:** `2026-12-29`
* **Gate Suite:** **`G0`–`G7` ALL `PASS`** (`scripts/check_gate.py --all` exit `0`)

---

## 1. Executive Summary & Refactor Outcomes
The first-principles refactor eliminated every empirically proven P0/P1/P2 simulation and viewer defect and replaced hand-rolled physics/mocks with pinned upstream components and a single source of truth (`spec/staride_ssot.yaml`):

| Defect Fixed (Before) | Resolution (After) | Verified Metric |
|---|---|---|
| HTML viewer omitted `wrist_roll` (`90.01°` / `39.03 mm` jaw error) | `setJointZ(glbJointGroups.roll, sim.qRoll)` + live-IK `sled_yaw` sign + `pinch_tcp` marker | Node FK **`9/9 PASS`** + Browser QA **`0`** console errors, visual 1:1 match |
| Double-counted ST-3215 back-EMF (`damping=0.60` → `12.54 kg·cm` passive drag) | `mjcf_mechanical_damping=0.02` in MJCF + upstream `so101_sim2real.servo.ServoBank` (`B_EMF=0.58`) | Passive drag `<1.5 kg·cm @ 2 rad/s`; `test_g2_st3215.py` **`5/5 PASS`** |
| `645 mm` layout drift & `1.5 mm` USD cassette clash | `spec/staride_ssot.yaml` → `generate_from_ssot.py` (`pxr.Usd`, `±24 mm` walls → `5.0 mm/side` clearance) | `validate_asset_parity.py` **`16/16 PASS`**; `test_g1_parity.py` **`5/5 PASS`** |
| Oracle `qpos` vision in floating runs | `AprilTagGantryTracker` (`cv2.aruco` `DICT_APRILTAG_36h11`, FIFO latency + dropout hold) | `test_g3_apriltag.py` **`3/3 PASS`** (`>=98%`, `<1.5 mm / 0.5°`) |
| Legacy `0-G` fake RW/RCS thrusters | Pure planar `1-G` air-bearing physics (`airbearing_gjm.py` `SE(2)` GJM/RNS + 3-pad `Fz`) | Zero fake thrusters; live `PadFz`, `GJM σₘᵢₙ`, `Tag` error in `staride_replay_v2` |

### Pinned Upstream Stack (`third_party/LOCK.md`)
- `TheRobotStudio/SO-ARM100` (Apache-2.0) — ground-truth `so101_new_calib.urdf` & CAD meshes
- `Aron0709/so101-sim2real` (`86c646eb`, MIT) — ST-3215 `ServoBank` twin & calibration model (`--no-deps -e`)
- `ashBabu/SMASHe` (`7efc4631`, read-only analytical reference — no repo LICENSE) — planar GJM/RNS equations
- `mujoco==4.2.0`, `usd-core==26.11`, `opencv-python==5.1.0.95` (`cv2.aruco`), `gkjohnson/urdf-loaders` (`0.13.1` frame contract)

---

## 2. Gate Verification Matrix (`G0` → `G7`)
| Gate | Status | Key Verification Output |
|---|---|---|
| **G0** | `PASS` | `plugin(5 skills) \| LOCK+TASK_GATES \| venv(mujoco=4.2.0,so101_sim2real,aruco)` |
| **G1** | `PASS` | `parity 16/16` + `tests/test_g1_parity.py` `5/5` (watertight STLs, zero penetrations, `5.0 mm/side` cassette gap) |
| **G2** | `PASS` | `tests/test_g2_st3215.py` `5/5` (droop, `4096`-tick, `10 ms` latency, `±0.5°` backlash, `implicit` vs `implicitfast`) |
| **G3** | `PASS` | `tests/test_g3_apriltag.py` `3/3` (`>=98%` detection, `<1.5 mm / 0.5°` pose, FIFO latency) |
| **G4** | `PASS` | Stage 1 Clamped: `pick=4/4 dock=4/4 pen=0.59mm knock=0.0mm min_fz=10.63N` (`bench_stage1_4mod.mp4` inspected) |
| **G5** | `PASS` | Stage 2 Robot Float: `pick=4/4 dock=4/4 pen=0.59mm knock=0.0mm min_fz=10.61N` (`bench_stage2_4mod.mp4` inspected) |
| **G6** | `PASS` | Stage 3 Dual Float: `pick=4/4 dock=4/4 pen=0.58mm knock=0.0mm min_fz=10.59N` (`bench_stage3_4mod.mp4` inspected) |
| **G7** | `PASS` | Node FK `9/9 PASS`, `node --check` clean, Browser QA `0` console errors, `27/27` HTTP `200`, `wrist_roll` visual 1:1 match |

---

## 3. End-to-End 1-G Bench Comparison (Stages 1, 2, 3)

Run parameters: `sled_mass=4.0 kg`, `micro_slope=0.0°`, `tether_k_nm=1.2` (S2/S3), `noisy_vision=True` (S2/S3), ST-3215 `4096`-tick + `B_EMF=0.58` droop + `12.0 kg·cm` PRD firmware cap, `implicitfast`, `dt=2 ms`.

| Metric | Stage 1 (Clamped) | Stage 2 (Robot Float) | Stage 3 (Dual Float) | Margin / Target |
|---|---:|---:|---:|---|
| Picked / Docked | **4/4 · 4/4** | **4/4 · 4/4** | **4/4 · 4/4** | `4/4` required |
| Peak `τ₂` (shoulder) | `11.96 kg·cm` | `12.00 kg·cm` | `12.00 kg·cm` | Capped at `12.0 kg·cm` PRD (`30 kg·cm` stall) |
| RMS `τ₂` (shoulder) | `5.05 kg·cm` | `5.21 kg·cm` | `5.22 kg·cm` | **52% of `10.0 kg·cm` rated continuous** |
| Max Robot Sled Recoil | `0.00 mm / 0.00°` | `61.54 mm / 7.82°` | `61.88 mm / 6.95°` | Physical unconstrained planar recoil |
| Max Target Sled Recoil | `0.00 mm` | `0.01 mm` | `14.04 mm` | Dual-floating coupling captured |
| Min Air-Pad `Fz` | **`10.63 N`** | **`10.61 N`** | **`10.59 N`** | **7.06× margin** above `1.5 N` tipping floor |
| Worst Penetration | `0.59 mm` | `0.59 mm` | `0.58 mm` | `<= 2.0 mm` (jaw-pad micro-compliance) |
| Max Knock (unintended) | **`0.00 mm`** | **`0.00 mm`** | **`0.00 mm`** | `<= 3.0 mm` (`0.00 mm` across all 3!) |
| Wall Time (`render=MP4`) | `268.4 s` | `299.2 s` | `298.3 s` | `1567` replay frames @ `25 Hz` |

### Per-Module Final Dock Accuracy
| Module | S1 (`xy / z / tilt`) | S2 (`xy / z / tilt`) | S3 (`xy / z / tilt`) | Pinch `F/M` (S3) |
|---|---|---|---|---|
| `solar_left` | `5.20 mm / -0.01 mm / 0.00°` | `4.19 mm / -0.01 mm / 0.00°` | `3.31 mm / -0.01 mm / 0.00°` | `18.2 / 18.1 N` |
| `solar_right` | `2.99 mm / -0.01 mm / 0.00°` | `1.99 mm / -0.01 mm / 0.00°` | `2.10 mm / -0.01 mm / 0.00°` | `18.1 / 17.9 N` |
| `truss_left` | `3.41 mm / -0.01 mm / 0.00°` | `2.90 mm / -0.01 mm / 0.00°` | `3.86 mm / -0.01 mm / 0.00°` | `18.2 / 18.1 N` |
| **`truss_right` (!)** | `7.78 mm / -0.01 mm / 0.00°` | **`7.56 mm / +4.20 mm / 4.02°`** | **`9.62 mm / +4.23 mm / 4.04°`** | **`4.2 / 1.9 N`** |

> [!WARNING]
> **Honest Physical Finding on `truss_right` (S2 & S3, `00:50`–`00:58` in both MP4s):**
> `truss_right` sits cleanly upright on the rail and passes the `dock_ok` bounds (`<12 mm XY`, `<10° tilt`, `<8 mm z`), **but** is pinched near the collar flange (`4.2 / 1.9 N`) rather than centered on the stem (`18 N`). Root cause observed directly in the video HUD: during the far-right reach, the floating robot sled recoiled `−41 mm / +12 mm` before jaw closure while relying on delayed/noisy overhead AprilTag estimates. It self-settled at `z=+4.23 mm`, `tilt=4.04°` leaning slightly on the slot lip.

---

## 4. Hardware Readiness — Recommendations Before Machining / Ordering

**Decision: `CONDITIONAL GO` on the ₹3,58,000 ($4,264) locked BOM (`bom/bom_procurement.json`)** — proceed with Day-1 procurement of critical-path **`BOM-03` (New Way S102501 Ø25 mm porous carbon air bearings, 21-day lead)** and incorporate these 3 low-cost bench refinements before live hardware runs:

1. **Chamfered `±6 mm` Dock Funnels + `5.0 mm/side` Cassette Lead-Ins (`BOM-07`):**
   3D-print `35°` sloped entry chamfers around all 4 rail slots (`±6 mm` capture → `±2 mm` latch) to self-center modules arriving with `4°` cant / `7–10 mm` floating-sled error like `truss_right`.
2. **Optional `+1.0 kg` C36000 Brass Ballast & Tether Dress (`BOM-04` / `BOM-05`):**
   `4.0 kg` already achieves `10.59 N` min pad load for `120–140 g` ORUs (`7×` margin), but bumping robot sled mass to **`5.0 kg`** cuts transient recoil by ~20% and keeps pad load positive (`+2.96 N`) even with a `400 g` calibration cube at full `440.6 mm` reach. Route untethered HPA onboard (no umbilical drag) to keep effective tether stiffness well below `1.2 N/m`.
3. **Closed-Loop Eye-in-Hand or Velocity-Scaled Pre-Grasp Pause (`BOM-08` / Software):**
   On `truss_right`, add a `0.4 s` pre-grasp settle pause triggered when overhead AprilTag velocity `< 2 mm/s` (or mount a lightweight USB wrist camera near `gripper_link`) to close the final `±41 mm` recoil offset before jaw pinch, restoring symmetric `~18 N` clamping on all 4 modules.

### Physical Margin Checklist (Locked Hardware)
- **Actuator Thermal / Duty (`BOM-06`):** `ST-3215-C047` RMS `5.22 kg·cm` (`52%` of `10.0 kg·cm` rated continuous) — **GO**. Keep `12.0 kg·cm` firmware current limit enabled.
- **Backlash Tolerance (`±0.5°`):** At `350 mm` reach, `±0.5°` = `±3.05 mm` TCP uncertainty — comfortably absorbed by `±6 mm` funnel chamfers — **GO**.
- **Granite Leveling (`BOM-01` / `BOM-02`):** Target **`<= 0.005 mm/m`** using M16×1.0 leveling jacks (`<3.84 mm` drift over `30 s`).
- **Air-Bearing Mounting Studs (`BOM-03`):** Explicitly verify `13 mm` Grade 25 SS spherical ball studs on the PO.

---

## 5. Browser QA & Visual Artifacts
- **HTML5 Digital-Twin Workbench:** [staride_so101_workbench.html](file:///R:/Star_Ride/staride-so101-testbed/workbench/staride_so101_workbench.html) (`REPLAY S1/S2/S3`, `ASSETS: BLENDER GLB`, `27/27 HTTP 200`, `0` console errors, `wrist_roll` 1:1 visual parity with MuJoCo).
- **Verified MP4 Videos:**
  - `reports/renders/bench_stage1_4mod.mp4` (`12.0 MB`)
  - `reports/renders/bench_stage2_4mod.mp4` (`15.6 MB`)
  - `reports/renders/bench_stage3_4mod.mp4` (`16.3 MB`)
- **Full-Precision `staride_replay_v2` JSONs:**
  - `reports/trajectories/staride_replay_v2_stage1.json` (`1.55 MB`)
  - `reports/trajectories/staride_replay_v2_stage2.json` (`1.58 MB`)
  - `reports/trajectories/staride_replay_v2_stage3.json` (`1.59 MB`)
- **Gate Board:** [docs/TASK_GATES.md](file:///R:/Star_Ride/staride-so101-testbed/docs/TASK_GATES.md) (`G0`–`G7` all `[x] PASS`).
