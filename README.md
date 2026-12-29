# Staride Air-Bearing Assembly Test Jig (LeRobot SO-101)

**Document ID:** `STR-SO101-PRD-SPEC-001`  
**Host Environment:** Windows 10/11 + Antigravity IDE (also works on macOS/Linux)  
**Mode:** Hands-Off Autonomous Agent Pipeline with Staged Review Reports

---

## Sit-Back-and-Watch Quick Start (Windows + Antigravity)

1. **Unzip** `staride-so101-testbed-v2.zip` and open the `staride-so101-testbed/` folder in **Antigravity IDE**.
2. **Open `reports/MASTER_REVIEW_DASHBOARD.md`** in a side tab so you can watch each stage flip from `PENDING` → `PASS`.
3. **Kick off the Autonomous Agent** by typing `/build-and-verify` in Antigravity chat (or pasting the 1-line trigger below):
   > *"Follow `AGENTS.md` and `.agent/workflows/build-and-verify.md`. Run Stages 0 through 4 autonomously on this Windows machine, fix any physics or BOM issues you find, write each staged review report in `reports/stages/`, update `reports/MASTER_REVIEW_DASHBOARD.md`, and build `workbench/staride_so101_workbench.html`."*
4. **Review the Staged Reports** as the agent finishes each milestone:
   - `reports/stages/STAGE_00_ENV_AND_AUDIT.md` — Environment & baseline check
   - `reports/stages/STAGE_01_MUJOCO_VERIFICATION.md` — MuJoCo physics & `TC-01`–`TC-07` pass/fail proof
   - `reports/stages/STAGE_02_BOM_AND_COSTING.md` — Physics-locked BOM (INR ₹ / USD $) & RFQ diff
   - `reports/stages/STAGE_03_WORKBENCH_BUILD.md` — Interactive 5-tab HTML5 3D workbench verification
   - `reports/stages/STAGE_04_FINAL_REVIEW_PACK.md` — Founding Engineer demo script & build plan

*(Want the agent to pause after every stage for your sign-off? Just add: `"Pause after each stage report for my review before continuing."`)*

---

## Repository Map

```text
staride-so101-testbed/
├── AGENTS.md                              # Autonomous engineering rules (auto-read by agents)
├── ANTIGRAVITY_MASTER_PROMPT.md           # Detailed 5-tab HTML5 workbench & sim specification
├── README.md                              # This quick-start guide
├── requirements.txt                       # Python dependencies (MuJoCo, NumPy, SciPy, Pandas, OpenCV)
├── .agent/
│   ├── rules/staride-autonomous-mission.md # Antigravity always-on workspace rules
│   └── workflows/build-and-verify.md      # `/build-and-verify` 5-stage autonomous workflow
├── scripts/
│   └── bootstrap_windows.ps1              # 1-click Windows PowerShell venv + MuJoCo setup
├── assets/
│   └── staride_quote_drawing.jpg          # Original Staride air-bearing supplier drawing
├── docs/
│   └── STR-SO101-PRD-SPEC-001.md          # Full PRD & Product Specification
├── config/
│   └── staride_agent_manifest.json        # Machine-readable ground truth for all agents
├── bom/
│   ├── bom_procurement.json               # Structured BOM (INR/USD, physics-coupled)
│   └── bom_procurement.csv                # Spreadsheet-ready RFQ BOM
├── sim/
│   ├── staride_so101_mujoco.xml           # MuJoCo MJCF model of table, sleds & SO-101
│   └── run_fat_verification.py            # Headless FAT/SAT verification harness (TC-01..TC-07)
├── workbench/
│   └── README_WORKBENCH.md                # Output folder for staride_so101_workbench.html
└── reports/
    ├── MASTER_REVIEW_DASHBOARD.md         # Live 5-stage review tracker
    ├── verification_report.json           # Machine-readable physics verification output
    └── stages/
        └── STAGE_REPORT_TEMPLATE.md       # Standard template for Stage 00–04 reports
```
