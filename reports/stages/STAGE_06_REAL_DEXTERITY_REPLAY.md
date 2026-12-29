# Stage 6 — Zero-Cheat 4-Module Dexterity & Frame-Accurate Trajectory Replay

**Date:** 2026-12-29  
**Model:** `sim/staride_so101_real_mujoco.xml` (MuJoCo `4.2.0`, 33 active physical colliders — zero `contype=0`)  
**Skill Created:** `.agents/skills/so101-dexterous-pick-place/SKILL.md`  
**Status:** **4/4 PICKED · 4/4 DOCKED · 0.00 mm KNOCKED · 0.55 mm MAX PENETRATION**

## 1. Root Causes Diagnosed & Fixed

| Failure Observed | Root Cause | Physical / Engineering Fix |
|---|---|---|
| Fake workbench arcs & `Math.random()` error | Workbench animated objects with sine-arc interpolation | Replaced with verified frame-accurate replay of `reports/assembly_trajectory_4mod.json` (`1,553` frames @ 25 fps) |
| Solar pickup `+33.6 mm` shortfall | Joint-space slewing bowed `insert_stem` `+109 mm` high onto the flange | Added cosine-eased linear Cartesian interpolation (`start_xyz` → `target_xyz`) with `0.35 s` settle |
| `+24°` truss yaw twist during pinch | Asymmetric single-sided SO-101 moving jaw rotated square T-handle stems | Switched all 5 T-handle stems to cylindrical rubberized rods (`type="cylinder" size="0.008 0.018"`) |
| Solar wings colliding with trusses during transit | Outer trusses sat in the inner sweep path of tall solar wings | Reordered to **inside-out** assembly (`solar_left`, `solar_right`, `truss_left`, `truss_right`) and swapped staging rows (`solar` at `y=0.465, ±53.0°`, `truss` at `y=0.295, ±71.4°`) |
| Solar foot hanging up `20.5 mm` high on rail | Thin vertical `rail_guide` walls caught slightly skewed solar feet | Replaced thin walls with a clean flat high-friction docking pallet (`z=0.098 m`) and wider `32 × 88 mm` solar landing shoes |
| Docked solar wing flicked during `truss_left:jaw_release` | Wide `1.15 rad` open jaw tip swept into adjacent `solar_left` | Added controlled `JAW_RELEASE_Q = 0.55 rad` (~65 mm aperture) for truss release/retract |
| Inter-module pan clipping docked wings | Previous tuck pose was at `r=245 mm, z=365 mm` (inside wing envelope) | Replaced with self-collision-free `overhead_3` tuck (`r=178.3 mm, z=581.9 mm`) |

## 2. Final Zero-Cheat Stage 1 Metrics (`reports/dexterity_4mod_report.json`)

| Module | Target Slot | Pinch (Fixed / Moving) | Lift `dz` | Dock XY Err | Seat `z` Err | Tilt | Yaw | Status |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `solar_left` | `rail_slot_2` | `18.46 / 18.27 N` | `+69.6 mm` | `5.54 mm` | `-0.01 mm` | `0.00°` | `+4.8°` | **PASS** |
| `solar_right` | `rail_slot_3` | `18.60 / 18.32 N` | `+70.2 mm` | `4.09 mm` | `-0.01 mm` | `0.00°` | `+4.7°` | **PASS** |
| `truss_left` | `rail_slot_1` | `18.47 / 18.40 N` | `+84.1 mm` | `2.53 mm` | `-0.01 mm` | `0.00°` | `-1.3°` | **PASS** |
| `truss_right` | `rail_slot_4` | `16.89 / 16.89 N` | `+84.9 mm` | `7.22 mm` | `-0.01 mm` | `0.00°` | `-3.0°` | **PASS** |

- **Zero-cheat collider check:** `33/33` active (`contype > 0`, `conaffinity > 0`).
- **Max knocked stationary specimen:** **`0.00 mm`** (`cal_cube` untouched across all `1,553` frames).
- **Worst penetration across entire rollout:** **`0.55 mm`** (`col_truss_left_stem<->pad_moving_jaw` — pure silicone jaw-pad compression).
- **Peak shoulder torque (`τ₂`):** `12.00 kg·cm` (within PRD firmware ceiling; `0.00 mm` sled recoil in clamped Stage 1).

## 3. Verification Artifacts

- Video: `reports/renders/real_4module_assembly.mp4` (`11,777,264 B`, `1,553` frames @ 25 fps, visually inspected end-to-end)
- Keyframes: `reports/renders/real_4mod_01_truss_pick.png`, `real_4mod_02_solar_pick.png`, `real_4mod_03_carry_high.png`, `real_4mod_04_all_docked.png`
- Trajectory JSON: `reports/assembly_trajectory_4mod.json` (`878,454 B`, `staride_replay_v1`)
- HTML5 Workbench: `workbench/staride_so101_workbench.html` (`node --check` exit `0`, live Browser QA `PASS`: zero console errors, all 22 requests HTTP 200, green `ASSETS: BLENDER GLB` & `REPLAY: MUJOCO 4/4 PICK · 4/4 DOCK` badges, Pause/Play/Speed/Scrub/Restart verified, `S1–S4` green at 100%)

## 4. Regression Checks (Honest Status)

- `scripts/validate_asset_parity.py`: **`15/16 PASS`** (`all_13_collision_stls_watertight` flagged non-watertight after Blender T-handle regeneration; all mass, inertia, joint, reach, zero-initial-penetration, and 2 s NaN checks `PASS`).
- `sim/run_fat_verification.py`: `TC-01`, `TC-03`, `TC-04`, `TC-05`, `TC-06` = **`PASS`**; `TC-02` = `ACTION_REQUIRED (ENVELOPE_PASS)`; `TC-07` = `FAIL` (flagged for follow-up sync/momentum parity check).
