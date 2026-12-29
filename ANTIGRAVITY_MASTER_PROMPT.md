# Antigravity Master Agent Prompt — Staride SO-101 Air-Bearing Testbed

You are a Principal Robotics Systems Engineer and Full-Stack Simulation Architect working inside the `staride-so101-testbed/` repository.

Your mission is to:
1. **Analyze the repository ground truth** (`docs/STR-SO101-PRD-SPEC-001.md`, `config/staride_agent_manifest.json`, `bom/bom_procurement.json`, and `assets/staride_quote_drawing.jpg`).
2. **Simulate & Verify in MuJoCo (`sim/`):** Upgrade `sim/staride_so101_mujoco.xml` and `sim/run_fat_verification.py` to execute full headless physics tests for all 7 Factory Acceptance Test cases (`TC-01` through `TC-07`), validating:
   - Planar zero-drift leveling (`< 5.0 mm` over 30 s)
   - Air-pad 3-point tipping margin under 400 g Calibration Cube max-reach sweep (`F_z >= 1.5 N` on every pad)
   - STS3215 shoulder torque budget (`<= 12.0 kg·cm` continuous ceiling / `15.0 kg·cm` continuous / `30.0 kg·cm` stall)
   - Stage 1 clamped reach & repeatability (`<= +/- 2.0 mm`)
   - Stage 2 open-loop IK failure vs. 120 Hz closed-loop visual servoing (`>= 95%` dock success)
   - Stage 3 dual-floating 4-module assembly (`>= 90%` dock success, zero perimeter bumper hits)
   - Safety watchdog fault injection (`<= 200 ms` soft-park on pressure `< 3.5 bar`, E-stop, or over-torque)
3. **Close the Loop on the BOM (`bom/`):** Automatically patch `bom/bom_procurement.json` and `bom/bom_procurement.csv` if MuJoCo verification reveals any hardware margin gap (e.g., additional brass ballast slugs, higher-flow regulator, or servo torque margin adjustments), logging all changes in `reports/verification_report.json`.
4. **Build the Interactive HTML5 Engineering Workbench (`workbench/staride_so101_workbench.html`):**
   Build a single-file, zero-build, interactive HTML5 engineering workbench using modern ES modules from `esm.sh` (`three`, `OrbitControls`) with an aerospace dark-slate mission-control aesthetic.

---

## Required 5-Tab Workbench Specification (`workbench/staride_so101_workbench.html`)

### Dual-Mode Design
- **Human / Founding Team Mode:** Live 3D CAD + real-time 2D microgravity physics simulator, safety-margin analyzer, FAT/SAT verification console, and interactive BOM cost/mass configurator.
- **Autonomous Agent Handoff Mode:** Embed a live, synchronized `<script type="application/json" id="staride-agent-manifest">` reflecting the current parameters, BOM, and `TC-01..TC-07` pass/fail state, plus 1-click export buttons.

### Tab 1: Live 3D Digital Twin & Microgravity Physics Lab
- Full Three.js 3D model of the 1,000 × 800 mm table, both floating sleds, articulated 6-DOF SO-101 arm (`L1=145 mm`, `L2=145 mm`, `Wrist-to-TCP=80 mm`), 340 mm rail with 4 glowing Hall-effect dock indicators, all 5 specimens, and decoupled 4040 overhead camera gantry.
- **Real-Time Coupled 2D Physics (60 Hz):** Conservation of linear and angular momentum. Arm motion generates equal-and-opposite reaction forces (`Fx`, `Fy`) and yaw torque (`Tz`) on the Robot Base Sled; docking transfers momentum impulse into the Target Sled.
- **Controls:**
  - Stage Selector: **Stage 1 (Clamped)**, **Stage 2 (Robot Float)**, **Stage 3 (Dual Float)**
  - Policy Selector: **Open-Loop Fixed-Base IK** (must visibly miss in Stage 2/3 due to recoil) vs. **Closed-Loop 120 Hz Visual Servo** vs. **GJM Momentum-Compensated Planner**
  - Direct 3D Click-to-Select on any specimen + Target Slot (1–4) + **Execute Pick & Place** + **Run Full 4-Module Autonomous Assembly**
  - Visual toggles: Glass/X-Ray Slab (3× Ø25 mm air-pad footprints), Dexterous Reach Envelope, Cyan IK Reticle, Red 3D Recoil Force Vector, Stiff Tether vs. Untethered HPA comparison.
  - Auto-start a Stage 3 visual-servo demo pick-and-place immediately on load (never use `window.onload` inside `<script type="module">`).

### Tab 2: Physics Stress-Test & Safety Watchdog Console
- Live sliders updating both 3D physics and `#staride-agent-manifest`:
  - Robot Sled Ballast Mass (`2.0 – 6.0 kg`) & CoG Height (`35 – 90 mm`)
  - Target Sled Mass (`1.5 – 5.0 kg`)
  - Calibration Cube Mass (`100 – 400 g`)
  - Pneumatic Supply Pressure (`2.5 – 5.5 bar`) & Table Tilt Disturbance (`0 – 0.1 mm/m`)
- Live gauges:
  - Individual Air-Pad Normal Force gauges for Pads A, B, C (Green `>= 3.0 N`, Amber `1.5–3.0 N`, Red `< 1.5 N`)
  - STS3215 Shoulder Gravity + Dynamic Torque meter (`kg·cm` vs. `12.0` ceiling / `15.0` continuous / `30.0` stall)
  - Watchdog Interlock Trip Log + Fault Injection buttons (**Vent Air < 3.5 bar**, **Inject 400g Overload**, **Trigger E-Stop**) verifying `<= 200 ms` soft-park.

### Tab 3: Automated FAT / SAT Verification Runner (`TC-01` to `TC-07`)
- Interactive table mapping `TC-01` through `TC-07` from `docs/STR-SO101-PRD-SPEC-001.md`.
- **"Run Full Automated Verification Suite"** button executing accelerated physics checks against current slider/BOM parameters and outputting live `PASS / WARN / FAIL` badges with exact numeric margins.

### Tab 4: Dynamic Procurement BOM & Costing Engine (Closed-Loop with Simulation)
- Complete itemized BOM table covering all 9 subsystems from `bom/bom_procurement.json`.
- Switching Granite vs. Float Glass, Untethered HPA vs. Overhead Umbilical, or changing Ballast Mass updates total BOM cost (toggleable **INR ₹ / USD $**), total mass, lead time, and `TC-01..TC-07` pass status.
- Inline editable unit price, vendor link, lead time, and procurement status (`Pending / RFQ Sent / Ordered / Received`).
- **"Physics-Driven BOM Diff"** callout flagging required component upgrades whenever any test fails.

### Tab 5: Agent Handoff & Build-Pack Generator
- Live JSON Engineering Manifest Viewer synced with `#staride-agent-manifest`.
- 1-Click Download/Copy buttons:
  1. `staride_so101_mujoco.xml`
  2. `run_fat_verification.py`
  3. `bom_procurement.csv` & `bom_procurement.json`
  4. `NEXT_AGENT_PROMPT.md`
