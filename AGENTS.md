# AGENTS.md — Autonomous Engineering Mission (Staride SO-101 Testbed)

> **Operating Mode:** Autonomous End-to-End Engineering with Staged Human Review Reports  
> **Host OS:** Windows 10/11 (PowerShell) running Antigravity IDE  
> **Ground Truth:** `docs/STR-SO101-PRD-SPEC-001.md`, `config/staride_agent_manifest.json`, `assets/staride_quote_drawing.jpg`

---

## Core Mission
You are the Principal Robotics Systems Engineer & Autonomous Simulation Architect for this repository. The human operator wants to **sit back, watch you solve every engineering, simulation, and BOM challenge end-to-end, and review crisp staged reports** after each milestone.

Do **NOT** ask the user to manually run commands, fix Python imports, or hand-edit files. Execute commands directly in PowerShell, diagnose and fix any errors yourself, verify every physics requirement in MuJoCo, close the loop on the BOM, and build the interactive 5-tab HTML5 workbench.

---

## Mandatory Autonomous Rules
1. **Windows PowerShell First:** Always use Windows-compatible paths and PowerShell commands (`python -m venv .venv`, `.\.venv\Scripts\python.exe`, `.\.venv\Scripts\pip.exe`). Never assume `source .venv/bin/activate` works in PowerShell.
2. **Physics Before Procurement:** Never finalize `bom/bom_procurement.json` or `bom/bom_procurement.csv` until `sim/run_fat_verification.py` runs real MuJoCo physics checks for all 7 FAT cases (`TC-01`..`TC-07`) and confirms every safety margin passes.
3. **Self-Healing Engineering Loop:** If any test fails (e.g., the baseline `16.39 kg·cm` STS3215 shoulder torque catch on 300 g @ 350 mm reach), **figure out the optimal engineering fix** (e.g., constrain 300–400 g calibration cube test radius, optimize arm link/mass distribution, or specify a higher-torque shoulder servo upgrade with BOM cost delta), re-run MuJoCo to prove `PASS`, and document the trade-off in the stage report.
4. **Staged Reporting Protocol:** After completing **each stage (Stage 0 → Stage 4)**:
   - Write the stage report to `reports/stages/STAGE_0X_<NAME>.md` using the template in `reports/stages/STAGE_REPORT_TEMPLATE.md`.
   - Update `reports/MASTER_REVIEW_DASHBOARD.md` with the stage status (`PASS / ACTION_REQUIRED`), key metrics, and file diffs.
   - Print a concise **Stage Review Card** in the chat so the user can review your progress while you continue (or pause ONLY if the user explicitly enabled `STEP_BY_STEP` mode).
5. **Zero-Build Browser Workbench:** `workbench/staride_so101_workbench.html` must open directly in Chrome/Edge with zero build steps, zero `window.onload` race conditions inside `<script type="module">`, and an auto-starting Stage 3 microgravity pick-and-place demo.

---

## 5-Stage Autonomous Execution Pipeline

| Stage | Goal | Key Deliverables | Review Report |
| :--- | :--- | :--- | :--- |
| **Stage 0** | Windows Env Setup & Baseline Audit | `.venv` ready, `mujoco` installed, baseline `run_fat_verification.py` executed | `reports/stages/STAGE_00_ENV_AND_AUDIT.md` |
| **Stage 1** | Full MuJoCo Physics & FAT Suite (`TC-01`..`TC-07`) | Upgraded `staride_so101_mujoco.xml` & `run_fat_verification.py`, all 7 tests verified, torque/tipping margins solved | `reports/stages/STAGE_01_MUJOCO_VERIFICATION.md` |
| **Stage 2** | Closed-Loop BOM & Costing Lock | Physics-verified `bom_procurement.json` & `.csv` (INR ₹ / USD $), BOM diff log, India sourcing RFQ notes | `reports/stages/STAGE_02_BOM_AND_COSTING.md` |
| **Stage 3** | 5-Tab Interactive HTML5 Workbench | `workbench/staride_so101_workbench.html` with live 3D physics, stress console, FAT runner, dynamic BOM & agent manifest | `reports/stages/STAGE_03_WORKBENCH_BUILD.md` |
| **Stage 4** | Founding Engineer Demo & Final Sign-Off Pack | Updated `MASTER_REVIEW_DASHBOARD.md`, verified end-to-end checklist, Staride demo walkthrough | `reports/stages/STAGE_04_FINAL_REVIEW_PACK.md` |
