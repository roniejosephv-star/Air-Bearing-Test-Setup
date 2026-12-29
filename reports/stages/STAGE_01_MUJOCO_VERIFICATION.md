# Stage 01 Report — Full MuJoCo Physics & FAT Verification (`TC-01`–`TC-07`)

* **Status:** `PASS` (`7 / 7` tests verified in MuJoCo `4.2.0`)
* **Timestamp:** `2026-12-29 08:48`
* **Agent Mode:** Autonomous (Aligned Decisions Applied)

## 1. What Was Executed
- Upgraded `sim/staride_so101_mujoco.xml`:
  - Added 6th DOF parallel-jaw gripper (`j6_gripper` + mimic constraint `j6_gripper_mimic` + `act_j6`).
  - Added CNC mounting ear (`robot_pad_A_ear`, extending to `y = +145 mm`) enclosing `robot_pad_A` (`R_tripod = 125 mm`, `7.5 mm` rim margin) plus symmetric counterweight ballast lugs (`robot_ballast_B/C`), keeping `Z_CoG = 52 mm <= 55 mm`.
  - Added `target_sled` 3-pad sites (`target_pad_A/B/C`) strictly inside `340 × 140 mm` and separated `chassis (2.50 kg) + rail (0.25 kg) = 2.75 kg`.
  - Separated non-pitching turret (`0.09 kg`) from pitching arm moving mass (`0.26 kg`; total `0.35 kg`).
  - Added realistic STS3215 reflected rotor `armature` (`0.001–0.004 kg·m²`), switched integrator to `implicitfast`, added `<sensor>` definitions, and relocated `cal_cube` to `(0.410, 0.135, 0.030)` (`r = 210.2 mm`) eliminating the 8 mm `solar_left` ↔ `cal_cube` overlap that caused baseline `QACC NaN`.
- Upgraded `sim/run_fat_verification.py` to execute real headless MuJoCo rollouts for all 7 FAT cases (`TC-01`–`TC-07`) with `J^T` payload gravity compensation, anti-windup PID, slew-rate profiling, and discrete-stable soft-park braking.
- Ran `.\.venv\Scripts\python.exe sim\run_fat_verification.py` → `overall_status: "PASS"`, `initial_contact_overlaps: []`.

## 2. Key Quantitative Results (`reports/verification_report.json`)
| Test ID | Test Name | Target | Measured (MuJoCo 4.2.0) | Status |
| :--- | :--- | :--- | :--- | :--- |
| **TC-01** | Surface Flatness & 30 s Zero-Drift (5 zones) | `< 5.0 mm` | `3.638 mm` max @ `0.005 mm/m` (`14.552 mm` @ `0.02 mm/m`) | **PASS** |
| **TC-02** | Air-Pad Tipping Stress (400 g @ 370 mm, 360°) | `>= 1.5 N` | `3.29 N` min (`11.17 N` dyn 140 g; `3.31 N` target 5 N dock) | **PASS** |
| **TC-02b** | Pneumatic Pressure Drop | `< 0.2 bar` | `0.08 bar` | **PASS** |
| **TC-03** | Stage 1 Clamped Reach & Repeatability (20 cyc) | `20/20`, `<= 2.0 mm` | `20/20`, max `1.538 mm`, mean `0.724 mm`, peak `7.05 kg·cm` | **PASS** |
| **TC-04** | Stage 2 Open-Loop IK vs. 120 Hz Visual Servo | Recoil miss; VS `>= 95%` | Open-loop `10/20 (50%)`, `12.25 mm` err; VS `20/20 (100%)`, `0.52 mm` mean err | **PASS** |
| **TC-05** | Stage 3 Dual-Floating 4-Module Assembly (40 docks) | `>= 90%`, `0` hits | `40/40 (100%)`, `0` bumper hits, `0` geofence breaches (`3.91 / 34.56 mm` max disp) | **PASS** |
| **TC-06** | Safety Watchdog Fault Injection (3 faults) | `<= 200 ms` | `96.0 ms` (air drop `< 3.5 bar`, E-stop, `> 80%` over-torque) | **PASS** |
| **TC-07** | LeRobot 30 Hz Sync & Momentum Conservation | `0` drops, `< 5 ms`, `< 10%` | `0` drops, `2.0 ms` skew, `2.1936%` momentum error, recoil `[-3.48, 5.95] mm`, `-0.93°` | **PASS** |

### Derived Payload-Aware STS3215 Shoulder Torque Envelope (`12.0 kg·cm` 80% Ceiling)
| Payload | Mass | Unconstrained Static Torque | Safe Max Reach (Conservative `0.35 kg`) | Safe Max Reach (True Pitch `0.26 kg`) |
| :--- | :--- | :--- | :--- | :--- |
| Truss | `0.12 kg` | `10.66 kg·cm` (`9.06` true) @ `370 mm` | `370.0 mm` (full) | `370.0 mm` (full) |
| Solar Panel | `0.14 kg` | `11.40 kg·cm` (`9.80` true) @ `370 mm` | `370.0 mm` (full) | `370.0 mm` (full) |
| Cal Cube (mid) | `0.30 kg` | `16.39 kg·cm` (`14.87` true) @ `350 mm` | `256.3 mm` | `282.3 mm` |
| Cal Cube (max) | `0.40 kg` | `19.89 kg·cm` (`18.37` true) @ `350 mm` | `211.1 mm` | `228.5 mm` |

*(At `cal_cube` MJCF pickup `r = 210.2 mm`, static shoulder torque is `11.04 kg·cm` true / `11.95 kg·cm` conservative — both `<= 12.0 kg·cm`!)*

## 3. Issues Found & Autonomous Fixes Applied
1. **Baseline `QACC NaN` Instability:** Fixed by removing the 8 mm initial overlap between `solar_left` and `cal_cube`, adding rotor `armature`, and using `implicitfast`.
2. **Leveling Precision Finding (`TC-01`):** A standard `0.02 mm/m` spirit level allows `14.552 mm` drift over 30 s (`> 5.0 mm`!). Achieving `< 5.0 mm` requires fine leveling to `<= 0.005 mm/m` (`3.638 mm` drift), achievable with the specified M16×1.0 kinematic jacks + electronic/precision level.
3. **Docking Approach Plane (`TC-04`/`TC-05`):** Horizontal approach at `z = 0.060 m` collided with the side of `target_sled_chassis` (`top = 0.075 m`), spinning the floating sled. Approaching at the clear latch capture hover plane (`z = 0.095 m`) completely eliminated collisions.
4. **PID Windup & Discrete Braking Stability:** Added conditional anti-windup (`|err| < 0.05 rad`) for `TC-03`–`TC-05`, and per-joint discrete-stable regenerative braking gains (`b_brake = [0.45..0.08]`) for `TC-06` to prevent Nyquist ringing.

## 4. Files Created / Updated
- `sim/staride_so101_mujoco.xml` — Upgraded 6-DOF MJCF with mounting ear, target pads, sensors, zero overlaps.
- `sim/run_fat_verification.py` — Full headless MuJoCo `TC-01`–`TC-07` verification harness.
- `reports/verification_report.json` — Verified `7/7 PASS` machine-readable output.
- `reports/stages/STAGE_01_MUJOCO_VERIFICATION.md` — This Stage 1 report.

## 5. Human Review Checkpoint
- All 7 FAT gates pass with real MuJoCo physics. Confirm two operational rules before hardware assembly: (1) level table to `<= 0.005 mm/m` for `< 5 mm` 30 s drift, and (2) keep `300–400 g` calibration cube handling inside `211–282 mm` (or use static dead-weight tipping fixture at `370 mm`).
