---
description: Run the complete 5-stage autonomous Staride SO-101 simulation, verification, BOM optimization, and HTML5 workbench build with staged review reports.
---

# Workflow: `/build-and-verify` — Staride SO-101 Autonomous Build

Execute the following 5 stages sequentially. Do not skip any stage. Write each stage report and update `reports/MASTER_REVIEW_DASHBOARD.md` before moving to the next stage.

## Stage 0: Windows Environment Bootstrap & Baseline Audit
1. Run `powershell -ExecutionPolicy Bypass -File scripts/bootstrap_windows.ps1` (or create `.venv` and install `requirements.txt` via `.\.venv\Scripts\pip.exe`).
2. Verify `mujoco` imports cleanly in `.\.venv\Scripts\python.exe`.
3. Run `.\.venv\Scripts\python.exe sim/run_fat_verification.py` and inspect `reports/verification_report.json`.
4. Audit `docs/STR-SO101-PRD-SPEC-001.md`, `config/staride_agent_manifest.json`, and `bom/bom_procurement.json`.
5. Write `reports/stages/STAGE_00_ENV_AND_AUDIT.md` listing environment status, baseline physics results, and every flagged issue (including the shoulder torque margin).
6. Update `reports/MASTER_REVIEW_DASHBOARD.md`.

## Stage 1: Full MuJoCo Physics Simulation & FAT Suite (`TC-01`..`TC-07`)
1. Upgrade `sim/staride_so101_mujoco.xml` to include:
   - Accurate inertia tensors, 3-pad contact/site geometry (`robot_pad_A/B/C` and target pads), and stage-locking support (clamped vs floating sleds).
   - Realistic SO-101 kinematic chain (`Base-to-Shoulder=65 mm`, `L1=145 mm`, `L2=145 mm`, `Wrist-to-TCP=80 mm`), parallel gripper, and STS3215 torque limits.
   - 340 mm assembly rail with 4 indexed slots (`80 mm` pitch) and magnetic capture zone sites.
2. Expand `sim/run_fat_verification.py` to execute **real headless MuJoCo rollouts** for all 7 FAT cases:
   - `TC-01`: Surface flatness & 30 s zero-drift test (`< 5.0 mm` across 5 zones).
   - `TC-02`: 400 g Calibration Cube tipping stress sweep (`min F_z >= 1.5 N` on every air pad).
   - `TC-03`: Stage 1 clamped reach & 20-cycle placement repeatability (`<= +/- 2.0 mm`).
   - `TC-04`: Stage 2 open-loop IK baseline recoil miss vs. 120 Hz closed-loop visual servoing (`>= 95%` dock success).
   - `TC-05`: Stage 3 dual-floating 4-module assembly (`>= 90%` dock success, zero bumper hits, sled inside 50 mm geofence).
   - `TC-06`: Safety watchdog fault injection (`< 3.5 bar` air drop, E-stop, `> 80%` over-torque -> soft-park `<= 200 ms`).
   - `TC-07`: LeRobot 30 Hz observation/action sync & sim-to-real momentum parity check.
3. **Solve Engineering Margins:** Resolve the flagged STS3215 shoulder torque issue (`16.39 kg·cm` @ 300 g / 350 mm) by evaluating and implementing the cleanest engineering fix (e.g., defining safe reach envelope for 300–400 g stress cube vs 120–140 g operational specimens, OR upgrading shoulder servo to a higher-torque Feetech/Hiwonder bus servo) and proving `100% PASS` across `TC-01`..`TC-07`.
4. Re-run `.\.venv\Scripts\python.exe sim/run_fat_verification.py` and confirm `reports/verification_report.json` shows `overall_status: "PASS"`.
5. Write `reports/stages/STAGE_01_MUJOCO_VERIFICATION.md` with full numerical tables, peak torques, pad loads, recoil displacements, and design decisions.
6. Update `reports/MASTER_REVIEW_DASHBOARD.md`.

## Stage 2: Closed-Loop BOM Optimization & Procurement Lock
1. Update `config/staride_agent_manifest.json` with any finalized masses, reach bounds, or actuator specs from Stage 1.
2. Update `bom/bom_procurement.json` and regenerate `bom/bom_procurement.csv` to reflect verified hardware (ballast mass, shoulder actuator, air bearings, granite vs float glass option, HPA pneumatics, 120 Hz camera).
3. Calculate total build cost in **INR ₹** and **USD $**, critical-path lead time (longest lead item), and recommended local/India + global sourcing split.
4. Write `reports/stages/STAGE_02_BOM_AND_COSTING.md` including a clear **Physics-Driven BOM Diff** table (what changed from baseline and why).
5. Update `reports/MASTER_REVIEW_DASHBOARD.md`.

## Stage 3: Build 5-Tab Interactive HTML5 Engineering Workbench
1. Generate `workbench/staride_so101_workbench.html` strictly following all 5 tabs and quality guardrails in `ANTIGRAVITY_MASTER_PROMPT.md`.
2. Embed the live, synchronized `<script type="application/json" id="staride-agent-manifest">` populated with the **verified Stage 1/2 values** (not stale defaults!).
3. Verify HTML/JS syntax integrity (no broken imports, no `window.onload` inside `<script type="module">`, responsive layout, working 1-click downloads in Tab 5).
4. Write `reports/stages/STAGE_03_WORKBENCH_BUILD.md` documenting how to open and demo every tab and confirming all self-checks pass.
5. Update `reports/MASTER_REVIEW_DASHBOARD.md`.

## Stage 4: Final Review & Founding Engineer Demo Pack
1. Run one final end-to-end validation pass of `sim/run_fat_verification.py` to confirm zero regressions.
2. Write `reports/stages/STAGE_04_FINAL_REVIEW_PACK.md` containing:
   - Executive Pass/Fail Summary (`TC-01`..`TC-07`)
   - Final Locked BOM Cost & Procurement Timeline
   - 3-Minute Live Demo Script for Staride's Founders (what to click in `workbench/staride_so101_workbench.html` + how to show the MuJoCo verification logs)
   - Next Physical Build Steps (Week 1–3 procurement & assembly sequence)
3. Mark all 5 stages `COMPLETE` in `reports/MASTER_REVIEW_DASHBOARD.md` and present the final review summary to the user.
