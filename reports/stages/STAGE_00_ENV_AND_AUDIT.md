# Stage 00 Report — Windows Environment Setup & Baseline Audit

* **Status:** `PASS` (Environment Ready — Baseline Issues Captured for Stage 1)
* **Timestamp:** `2026-12-29 08:40`
* **Agent Mode:** Autonomous (with Pre-Flight Alignment)

## 1. What Was Executed
- Initialized `git` repository with `.gitignore` and baseline commit (`6c9ce4d`).
- Fixed literal `\r` (`0x0D`) path corruption on line 34 of `scripts/bootstrap_windows.ps1` (`sim\run_fat_verification.py`).
- Renamed `assets/staride_quote_drawing.png` → `assets/staride_quote_drawing.jpg` to match its raw JPEG encoding and updated `README.md` / `AGENTS.md`.
- Ran `powershell -ExecutionPolicy Bypass -File scripts\bootstrap_windows.ps1` to create `.venv`, install `requirements.txt`, verify imports, and run the unmodified baseline `sim/run_fat_verification.py`.

## 2. Key Quantitative Results
| Metric / Test | Target | Measured (Baseline) | Status |
| :--- | :--- | :--- | :--- |
| Host Python | >= 3.10 | `3.13.0` | PASS |
| MuJoCo Install & Import | >= 3.1.0 | `4.2.0` | PASS |
| NumPy / SciPy / Pandas / OpenCV | requirements.txt | `2.6.0 / 1.18.1 / 3.1.2 / 5.1.0` | PASS |
| `TC-02` Tipping Stress (400 g @ 350 mm) | >= 1.5 N | `3.89 N` (`M = 2.182 N·m`) | PASS |
| STS3215 Shoulder Torque (300 g @ 350 mm) | <= 15.0 cont / <= 12.0 ceil | `16.39 kg·cm` | ACTION_REQUIRED |
| Baseline MuJoCo Recoil Check | `recoil_detected: true` | `QACC NaN` at `t = 0.0060 s` → `[0.0, 0.0] mm` | FAIL |
| Overall Baseline Report | `PASS` | `ACTION_REQUIRED` | ACTION_REQUIRED |

## 3. Issues Found & Autonomous Fixes Applied
1. **Bootstrap Path Corruption (Fixed):** `scripts/bootstrap_windows.ps1` contained `sim<CR>un_fat_verification.py`. Fixed and added `$LASTEXITCODE` guards.
2. **Drawing Extension Mismatch (Fixed):** `staride_quote_drawing.png` contained JPEG bytes; renamed via `git mv` to `.jpg` and aligned doc references.
3. **Baseline MuJoCo Instability (Queued for Stage 1):** Unmodified MJCF blew up to `NaN` in `QACC` at `t = 0.0060 s` (zero `armature`, low inertia / contact blow-up, and no `ctrl` soft-ramping). Stage 1 will add realistic rotor `armature`, fix geom overlaps/masses, and validate numerical stability.
4. **STS3215 Shoulder Torque Margin (Queued for Stage 1):** `300 g @ 350 mm` = `16.39 kg·cm`, `400 g @ 350 mm` = `19.89 kg·cm`. Resolved via agreed payload-aware reach envelope (stock STS3215, ₹0 BOM delta).
5. **Air-Pad Overhang (`robot_pad_A`, Queued for Stage 1):** `y = +125 mm` extends 15 mm beyond the `300 × 220 mm` plate (`±110 mm`). Resolved via CNC mounting ears (`R_tripod = 125 mm` retained).
6. **Model/Doc Gaps (Queued for Stages 1–2):** Only 5 arm joints (no gripper), missing `target_sled` air-pad sites, `target_sled` mass `2.75 kg` vs `2.50 kg`, `arm_moving_mass_kg` includes non-pitching turret (`0.09 kg`), `370` vs `380 mm` max reach, `INR`/`USD` rounding drift (`₹358,000` = `$4,261.90` vs `$4,290`), and `TC-01`/`TC-03`–`TC-07` unimplemented.

## 4. Files Created / Updated
- `.gitignore` — Created for Python/OS/scratch hygiene.
- `scripts/bootstrap_windows.ps1` — Fixed corrupted path + exit-code checks.
- `assets/staride_quote_drawing.jpg` — Renamed from `.png` (`git mv`).
- `README.md`, `AGENTS.md` — Updated drawing filename references.
- `reports/verification_report.json` — Overwritten by real baseline run with `mujoco_installed: true`.
- `reports/stages/STAGE_00_ENV_AND_AUDIT.md` — This Stage 0 report.

## 5. Human Review Checkpoint
- Environment is healthy on Python 3.13 + MuJoCo 4.2.0. All baseline failures are real and reproducible — proceeding to Stage 1 to fix MJCF stability, add 6-DOF gripper & CNC mounting ears, and run full `TC-01`–`TC-07` physics verification.
