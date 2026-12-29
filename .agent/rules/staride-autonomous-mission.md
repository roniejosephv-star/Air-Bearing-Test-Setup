---
trigger: always_on
description: Autonomous execution, Windows PowerShell safety, MuJoCo physics verification, and staged reporting rules for the Staride SO-101 Air-Bearing Testbed.
---

# Staride SO-101 Autonomous Engineering Rules

1. **Always follow `AGENTS.md` and `ANTIGRAVITY_MASTER_PROMPT.md`.**
2. **Environment:** The user is on Windows running Antigravity IDE. Use `.\.venv\Scripts\python.exe` directly for all Python executions so PowerShell execution policy issues never block progress.
3. **Staged Transparency:** Never run silently for 20 steps without updating the user. After each of the 5 stages (`Stage 0` to `Stage 4`), write the corresponding markdown report in `reports/stages/`, update `reports/MASTER_REVIEW_DASHBOARD.md`, and emit a short structured review summary.
4. **Engineering Rigor:**
   - Never fake or hardcode `PASS` results in `sim/run_fat_verification.py` or `reports/verification_report.json`. Every number must come from actual MuJoCo simulation or verified rigid-body equilibrium math.
   - Always resolve the baseline STS3215 shoulder torque warning (`16.39 kg·cm` vs `15.0 kg·cm` continuous / `12.0 kg·cm` 80% ceiling) with a real engineering fix verified in MuJoCo.
   - Keep `config/staride_agent_manifest.json`, `bom/bom_procurement.json`, `bom/bom_procurement.csv`, `sim/staride_so101_mujoco.xml`, and `workbench/staride_so101_workbench.html` 100% synchronized.
