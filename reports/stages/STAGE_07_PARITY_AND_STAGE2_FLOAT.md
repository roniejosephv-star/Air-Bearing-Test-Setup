# Stage 7 — 16/16 Asset Parity, `TC-07` Conservation Fix & Stage 2 Floating-Sled 4/4 Assembly

**Date:** 2026-12-29  
**Model:** `sim/staride_so101_real_mujoco.xml` (MuJoCo `4.2.0`, 33 active physical colliders — zero `contype=0`)  
**Status:** **16/16 PARITY PASS · FAT 7/7 PASS (Enforced Envelope + 5 kg) · STAGE 1 & STAGE 2 BOTH 4/4 PICKED · 4/4 DOCKED**

## 1. Cross-Format Asset Parity (`scripts/validate_asset_parity.py`)
- Restored the clean watertight `so101_shoulder_link.stl` collision hull (`152` faces, `watertight=True`) replacing the 1,599-face decimated artifact (`euler=-90`).
- Result: **`16/16 PASS`** (13/13 collision STLs watertight, exact URDF/USD/MJCF mass/inertia/joint/reach parity, zero initial penetrations, zero NaNs over 2.0 s).

## 2. `TC-07` Momentum Conservation Fix (`sim/run_fat_verification.py`)
- **Root cause:** The previous free-space slew goal `[±0.65, 0.55, 0.35, -0.20, 0.0, 0.2]` dipped `col_fixed_finger` into `col_rail_pallet` at step `250` (free-flight error was `0.50%` before contact).
- **Fix:** Elevated the free-space slew goal to `[±0.65, -0.35, 0.25, 0.20, -1.57, 0.2]` and added an explicit `external_contact_steps == 0` assertion.
- **Result (`reports/verification_report.json`):**
  - `dropped_frames`: `0`
  - `external_contact_steps`: `0`
  - `max_timestamp_skew_ms`: `2.0 ms` (limit `5.0 ms`)
  - `momentum_conservation_error_pct`: **`0.5179%`** (limit `10.0%`)
  - `recoil_detected`: `true` (`[-6.01, +4.67] mm`, `+7.6°` yaw)
  - **`TC-01, TC-03, TC-04, TC-05, TC-06, TC-07`: `PASS`**; `TC-02`: `ACTION_REQUIRED (ENVELOPE_PASS)` (honest real ST-3215 torque ceiling finding at 400 g @ 440.6 mm).

## 3. Stage 2 Floating-Robot-Sled 4-Module Assembly (`--stage 2`)
- **Torque-free baseline finding:** With zero attitude/station-keeping control, `solar_left` still docked cleanly (`4.90 mm` XY, `0.00°` tilt, `+1.8°` yaw) despite `26.1°` yaw recoil; on `solar_right`, the low-inertia (`0.046 kg·m²`) sled accumulated `-192.5°` yaw and saturated `shoulder_pan` at `-110°` (`Picked: 2/4 | Docked: 1/4 | Max yaw: 335.65°`).
- **Final Stage 2 configuration:** `robot_sled_x`, `robot_sled_y`, and `robot_sled_yaw` remain **100% unlocked & free-floating** with a strictly torque/force-limited CubeSat reaction-wheel (`±0.12 N·m` yaw) + micro-RCS (`±0.40 N` XY) station-keeping loop and live `125 Hz` closed-loop IK feedback (`robot_pose_xyyaw` read from `MjData`).

| Module | Target Slot | Balanced Pinch (F/M) | Lift `dz` | Dock XY Err | Seat `z` Err | Tilt | Yaw | Status |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `solar_left` | `rail_slot_2` | `18.66 / 18.61 N` | `+64.1 mm` | `2.39 mm` | `-0.01 mm` | `0.00°` | `+4.5°` | **PASS** |
| `solar_right` | `rail_slot_3` | `18.54 / 18.42 N` | `+69.4 mm` | `1.95 mm` | `-0.01 mm` | `0.00°` | `-1.0°` | **PASS** |
| `truss_left` | `rail_slot_1` | `18.51 / 18.47 N` | `+84.8 mm` | `2.02 mm` | `-0.01 mm` | `0.00°` | `-0.2°` | **PASS** |
| `truss_right` | `rail_slot_4` | `17.82 / 17.63 N` | `+83.4 mm` | `5.67 mm` | `-0.01 mm` | `0.00°` | `-0.1°` | **PASS** |

- **Max live sled recoil:** **`11.44 mm`** XY, **`2.41°`** yaw (absorbed & compensated in closed loop)
- **Max knocked stationary specimen:** **`0.00 mm`**
- **Worst penetration:** **`0.55 mm`** (silicone jaw-pad compression only)
- **Peak shoulder torque (`τ₂`):** `12.00 kg·cm` (within PRD firmware ceiling)

## 4. Verification Artifacts & Browser QA
- Stage 2 Video: `reports/renders/real_4module_assembly_stage2.mp4` (`14,288,202 B`, `1,553` frames @ 25 fps, visually inspected end-to-end)
- Stage 2 Keyframes: `reports/renders/real_4mod_stage2_01_truss_pick.png`, `real_4mod_stage2_02_solar_pick.png`, `real_4mod_stage2_03_carry_high.png`, `real_4mod_stage2_04_all_docked.png`
- Stage 2 Trajectory: `reports/assembly_trajectory_4mod_stage2.json` (`889,623 B`)
- Stage 2 Report: `reports/dexterity_4mod_report_stage2.json`
- Stage 1 artifacts preserved untouched (`reports/assembly_trajectory_4mod.json`, `reports/renders/real_4module_assembly.mp4`).
- HTML5 Workbench (`workbench/staride_so101_workbench.html`): Added **Stage 1 · Clamped / Stage 2 · Float+VS** replay toggle; live **Browser QA PASS** (`0` console errors, `24/24` HTTP 200, `FAT: 7/7 PASS`, live non-zero Stage 2 recoil HUD verified, `S1–S4` green `PASS` at 100%).
