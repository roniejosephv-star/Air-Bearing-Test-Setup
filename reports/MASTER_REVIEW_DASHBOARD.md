# Staride SO-101 Testbed — Master Autonomous Review Dashboard

Open this file in Antigravity IDE to track live progress as the agent completes each stage.

| Stage | Milestone | Status | Report Link | Key Outcome |
| :--- | :--- | :--- | :--- | :--- |
| **Stage 0** | Windows Env Setup & Baseline Audit | `PENDING` | `reports/stages/STAGE_00_ENV_AND_AUDIT.md` | Awaiting bootstrap |
| **Stage 1** | MuJoCo Physics & FAT Suite (`TC-01`..`TC-07`) | `PENDING` | `reports/stages/STAGE_01_MUJOCO_VERIFICATION.md` | Baseline caught `16.39 kg·cm` shoulder torque @ 300g/350mm |
| **Stage 2** | Closed-Loop BOM & Costing Lock | `PENDING` | `reports/stages/STAGE_02_BOM_AND_COSTING.md` | Pending Stage 1 physics lock |
| **Stage 3** | 5-Tab Interactive HTML5 Workbench | `PENDING` | `reports/stages/STAGE_03_WORKBENCH_BUILD.md` | Pending Stage 2 BOM sync |
| **Stage 4** | Final Review & Founding Engineer Demo Pack | `PENDING` | `reports/stages/STAGE_04_FINAL_REVIEW_PACK.md` | Pending Stage 3 verification |

---

## Baseline Physics Snapshot (Pre-Run)
* **TC-02 Air-Pad Tipping (400 g @ 350 mm):** `3.89 N` min pad normal force (`>= 1.5 N` required) — **PASS**
* **STS3215 Shoulder Torque (300 g @ 350 mm):** `16.39 kg·cm` (`<= 15.0 kg·cm` continuous / `<= 12.0 kg·cm` 80% ceiling) — **ACTION_REQUIRED (Agent to solve in Stage 1)**
