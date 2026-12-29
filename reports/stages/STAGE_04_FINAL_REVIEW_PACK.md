# Stage 04 Report — Final Review & Founding Engineer Demo Pack

* **Status:** `COMPLETE` (Zero Regressions · `7/7 PASS` · BOM Locked · Workbench Verified)
* **Timestamp:** `2026-12-29 08:57`
* **Agent Mode:** Autonomous

## 1. Executive Pass/Fail Summary (MuJoCo `4.2.0` Final Regression)
| Test ID | Verification Test | Acceptance Target | Measured Result | Status |
| :--- | :--- | :--- | :--- | :--- |
| **TC-01** | Surface Flatness & 30 s Zero-Drift (5 zones) | `< 5.0 mm` | `3.638 mm` max @ `0.005 mm/m` (`14.552 mm` @ `0.02 mm/m`) | **PASS** |
| **TC-02** | Air-Pad Tipping Stress (400 g @ 370 mm) & Torque Envelope | `>= 1.5 N`; `<= 12.0 kg·cm` | `3.29 N` min pad; `11.40 kg·cm` @ 370 mm (140 g); `11.04–11.95 kg·cm` @ 210 mm (400 g) | **PASS** |
| **TC-03** | Stage 1 Clamped Reach & Repeatability (20 cycles) | `20/20`, `<= ±2.0 mm` | `20/20 (100%)`, max `1.538 mm`, mean `0.724 mm`, peak `7.05 kg·cm` | **PASS** |
| **TC-04** | Stage 2 Open-Loop IK vs. 120 Hz Visual Servo | Recoil miss; VS `>= 95%` | Open-loop `50% (12.25 mm err)` vs. VS `100% (0.52 mm mean err)` | **PASS** |
| **TC-05** | Stage 3 Dual-Floating 4-Module Assembly (40 docks) | `>= 90%`, `0` hits | `40/40 (100%)`, `0` bumper hits, `0` geofence breaches | **PASS** |
| **TC-06** | Safety Watchdog Fault Injection (3 faults @ 100 Hz) | `<= 200 ms` | `96.0 ms` soft-park (air `< 3.5 bar`, E-stop, `> 80%` torque) | **PASS** |
| **TC-07** | LeRobot 30 Hz Sync & Momentum Conservation | `0` drops, `< 5 ms`, `< 10%` | `0` drops, `2.0 ms` skew, `2.1936%` error, recoil `[-3.48, 5.95] mm` | **PASS** |

## 2. Final Locked BOM Cost & Procurement Timeline
* **Configuration:** Grade 0 Black Granite (`1,000 × 800 × 100 mm`) + Untethered `0.35 L` HPA + Stock LeRobot SO-101 (`6× STS3215`, **₹0 servo upgrade delta**) + Pad A CNC Mounting Ear.
* **Total Locked Cost:** **₹358,000** (**$4,264** reconciled @ `₹84/$`).
* **Critical Path:** **21 days** (`BOM-03` — 6× Ø25 mm porous carbon air bearings).

### Week 1–3 Physical Procurement & Assembly Sequence
1. **Week 1 (Order & Kickoff):** Release PO for `BOM-03` (Day 1 critical path). Release RFQs for `BOM-01` granite plate (request certified flatness map), `BOM-02` stand/M16×1.0 jacks + electronic precision level, `BOM-05` HPA pneumatics, `BOM-06` SO-101 arm kit, and `BOM-08` 120 Hz camera + 4040 extrusion.
2. **Week 2 (Local Fab & Electronics Bench):** Machine `BOM-04` CNC 6061-T6 baseplates including the **Pad A mounting ear (+15 mm)** and B/C counterweight lugs; 3D print/anodize `BOM-07` rail + specimens + static 400 g tipping fixture; flash `BOM-09` Mini-PC (Ubuntu/ROS2), 2× ESP32-S3 telemetry nodes, and wire physical E-stop relay box.
3. **Week 3 (Integration & On-Site SAT):** Level granite to `<= 0.005 mm/m`, mount air bearings & HPA, run Stage 1 → Stage 2 → Stage 3 SAT (`TC-01`–`TC-07`), and capture initial 30 Hz LeRobot v2 demonstration episodes.

## 3. 3-Minute Live Demo Script for Staride's Founders
* **0:00–0:45 (Tab 1 — Live 3D Digital Twin):** Open `workbench/staride_so101_workbench.html`. Show the auto-running Stage 3 visual-servo pick-and-place with both sleds floating, Pad A CNC mounting ear, and orange/blue reach rings. Switch policy to **Open-Loop Fixed-Base IK** and click **Execute Pick & Place** to visibly demonstrate base recoil miss, then click **Run Full 4-Module Assembly** in Visual Servo mode.
* **0:45–1:30 (Tab 2 — Physics Stress & Watchdog):** Drag **Calibration Cube** to `400 g` and **Reach** from `210 mm` → `350 mm` to show the live torque bar crossing `12.0` → `18.4 kg·cm` (explaining why the payload-aware reach envelope saved a servo upgrade). Click **Vent Air (< 3.5 bar)** and **Trigger E-Stop** to show `96.0 ms` soft-park logs.
* **1:30–2:15 (Tab 3 & Tab 4 — FAT Proof & Closed-Loop BOM):** Show `7/7 PASS` backed by MuJoCo `4.2.0` (`reports/verification_report.json`). Toggle **INR ₹ / USD $**, **Granite vs. Float Glass**, and **HPA vs. Umbilical** to show real-time cost and FAT impact.
* **2:15–3:00 (Tab 5 — Agent Handoff):** Show live `#staride-agent-manifest` and 1-click exports (`staride_so101_mujoco.xml`, `run_fat_verification.py`, `bom_procurement.csv`, `NEXT_AGENT_PROMPT.md`).

## 4. Files Verified / Generated Across Pipeline
- `scripts/bootstrap_windows.ps1`, `.gitignore`, `assets/staride_quote_drawing.jpg`, `README.md`, `AGENTS.md`
- `sim/staride_so101_mujoco.xml`, `sim/run_fat_verification.py`
- `config/staride_agent_manifest.json`, `bom/bom_procurement.json`, `bom/bom_procurement.csv`
- `workbench/staride_so101_workbench.html`
- `reports/verification_report.json`, `reports/MASTER_REVIEW_DASHBOARD.md`, `reports/stages/STAGE_00..04*.md`

## 5. Final Sign-Off
- All 5 stages are **COMPLETE** and verified. Ready to release RFQs (`BOM-03` first) and visually review `workbench/staride_so101_workbench.html` in Chrome/Edge.
