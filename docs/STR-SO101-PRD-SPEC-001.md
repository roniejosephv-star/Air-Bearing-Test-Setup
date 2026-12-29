# Staride Air-Bearing Assembly Test Jig (SO-101) — Product Requirements Document (PRD) & Product Specification

| Field | Description / Value |
| :--- | :--- |
| **Document ID** | STR-SO101-PRD-SPEC-001 |
| **Version** | 1.0 (Client Release) |
| **Target Platform** | Staride 2D Microgravity Air-Bearing Testbed + LeRobot SO-101 6-DOF Manipulator |
| **Status** | Ready for Engineering Sign-Off & Client Shipment |

---

## 1. Executive Summary & Problem Statement

### 1.1 Operational Use Case
Staride requires a repeatable, physics-accurate ground test jig to validate and train autonomous in-space robotic assembly policies (grasping, transporting, and docking truss and solar panel modules onto an unanchored spacecraft assembly rail) using the LeRobot SO-101 6-DOF robotic arm.

### 1.2 Why Conventional Fixed-Base Testbeds Fail
* **Elimination of Base Reaction Forces:** Bolting a robotic arm to a static bench shunts reaction forces (`Fx`, `Fy`) and yaw torque (`Tz`) into the bench. In orbit, an unanchored base recoils, invalidating fixed-base inverse kinematics.
* **Target Sled Dynamic Coupling:** Contact-rich docking imparts linear and angular momentum into the target. Fixed targets mask orbital rebound and latch chatter.
* **Air-Pad Dynamic Tipping:** Extending an arm with payload shifts the composite Center of Mass (CoM). Improper ballasting collapses the air film and scratches the surface.
* **Sim-to-Real Policy Collapse:** Visuomotor policies (ACT, Diffusion Policy) trained on static benches fail when deployed on free-floating hardware.

### 1.3 Progressive 3-Stage Validation Methodology
1. **Stage 1 (Clamped Baseline):** Both sleds mechanically locked via kinematic pins to isolate kinematics, grasp offsets, and rail tolerances.
2. **Stage 2 (Floating Robot, Clamped Target):** Robot Base Sled floats freely to validate base recoil compensation, visual servoing, GJM control, and air-pad tipping margins.
3. **Stage 3 (Dual-Floating Microgravity):** Both sleds float unanchored to validate full coupled momentum exchange, contact-rich docking, and autonomous policy training/evaluation.

---

## 2. Part I: Product Requirements Document (PRD)

### 2.1 Functional Requirements
| ID | Category | Requirement | Acceptance Criterion |
| :--- | :--- | :--- | :--- |
| FR-01 | Planar Microgravity Surface | Single smooth, continuous 1,000 × 800 mm usable guide surface with 3-point kinematic leveling. | Finish <= 0.4 um RMS (Rq); drift < 5.0 mm over 30 s; certified flatness report. |
| FR-02 | Dual Free-Floating Sleds | Floating Robot Base Sled (300 × 220 mm) and Floating Target Sled (340 × 140 mm). | 3 × Ø25 mm porous carbon air bearings per sled; 4.5 ± 0.3 bar; zero floor contact. |
| FR-03 | SO-101 Workspace & Reach | Position SO-101 pivot at X = 500 mm, Y = 325 mm from left/front edges. | All 4 rail slots and staging bays within 340–380 mm dexterous reach under Stage 3 recoil. |
| FR-04 | Progressive Stage Locking | Quick-release mechanical lock pins to switch between Stage 1, 2, and 3. | Stage transition < 2 minutes without disturbing table leveling. |
| FR-05 | Modular Assembly Specimens | 2 Trusses (120×120×140 mm), 2 Solar Panels (250×120 mm), 1 Calibration Cube (100–400 g). | Reliable grasp; 3–5 N magnetic latch; positive Hall sensor trip on all 4 slots. |
| FR-06 | Real-Time Pose Metrology | Overhead tracking of sled and specimen poses (x, y, yaw) and velocities. | >= 120 Hz; <= 1.0 mm position accuracy; <= 0.3 deg yaw accuracy; <= 10 ms latency. |
| FR-07 | Closed-Loop Control Bridge | Open-Loop IK, 120 Hz Closed-Loop Visual Servo, GJM control, and LeRobot v2 sync. | 30 Hz synchronized episode recording; 100 Hz relative visual servo updates. |
| FR-08 | Hardware & Software Safety | Multi-layer watchdog: air pressure, tipping margin, servo load/temp, geofence. | Soft-park <= 200 ms on pressure < 3.5 bar, pad F_z < 1.5 N, torque > 80%, or edge < 50 mm. |
| FR-09 | Operator UI & Digital Twin | Unified web/desktop console with 3D digital twin, diagnostics, and test runner. | Live 60 fps 3D twin; per-pad force gauges; 1-click FAT/SAT runner & reporting. |
| FR-10 | Client Shipability | Modular 100% COTS electronics and pneumatics (zero custom PCBs). | Ships in shock-mounted crates; on-site SAT completed in < 30 minutes. |

### 2.2 Non-Functional Requirements
| ID | Attribute | Specification |
| :--- | :--- | :--- |
| NFR-01 | Surface Finish & Flatness | Finish <= 0.4 um RMS (Rq); local flatness <= 0.005 mm / 100×100 mm; overall <= 0.015 mm. |
| NFR-02 | End-to-End Control Latency | Camera exposure finish to SO-101 motor bus command <= 15 ms (p99). |
| NFR-03 | Pneumatic Endurance | >= 15 min continuous untethered HPA float per fill; 8 hr continuous via overhead umbilical. |
| NFR-04 | Manipulation Repeatability | Stage 1 repeatability <= +/- 2.0 mm; Stage 3 closed-loop docking >= 90% over 20 trials. |
| NFR-05 | Serviceability | 100% COTS parts; field replacement of any air pad or servo < 15 minutes. |
| NFR-06 | Operating Environment | Indoor lab 18–30 °C, 20–70% RH, ISO 8573-1 Class 1.4.1 clean dry oil-free air. |

---

## 3. Part II: Physical Hardware & Mechanical Specification

### 3.1 Planar Guide Surface & Leveling Stand
* **Usable Area:** 1,000 mm (W) × 800 mm (D).
* **Surface Options:** Grade 00/0 black granite (100–150 mm thick, ~240–360 kg, preferred) OR 19 mm optical float glass on multi-point elastomeric bed.
* **Stand:** Welded steel or 4590 aluminum extrusion stand with 3-point M16 × 1.0 mm kinematic leveling feet, vibration pads, and 0.02 mm/m spirit level.
* **Bumpers:** Removable 20 mm closed-cell EPDM foam perimeter rail (25 mm tall).

### 3.2 Floating Robot Base Sled (SO-101 Carrier)
* **Envelope:** 300 × 220 × 120 mm, 8 mm CNC 6061-T6 aluminum plate.
* **Air Bearings:** 3 × Ø25 mm porous carbon flat air bearings (e.g., New Way S102501) on spherical ball-joint studs (`R_tripod = 125 mm`).
* **Ballast & Stability:** Total dry mass >= 3.0 kg (nominal 4.0 kg), `Z_CoG <= 55 mm`. Guarantees minimum unloaded pad normal force `>= 1.5 N` at 380 mm reach with 300 g payload.
* **Pneumatics:** Onboard 0.35L 300-bar carbon HPA cylinder + dual-stage regulator (4.5 bar) + 5-micron coalescing filter + 3-way manifold + digital pressure transducer (0–10 bar).

### 3.3 Floating Target Sled & 340 mm Assembly Rail
* **Envelope:** 340 × 140 mm, 6061-T6 plate on 3 × Ø25 mm porous carbon air bearings, nominal mass 2.5 kg (tunable to 5.0 kg with brass ballast).
* **Assembly Rail:** 340 mm anodized aluminum rail with 4 indexed docking slots (Slots 1–4, 80 mm pitch), 45° chamfered V-grooves, N42 capture magnets (3–5 N holding force), and 4 Hall-effect lock sensors wired to the target ESP32-S3 node.

### 3.4 SO-101 Manipulator & Overhead Metrology
* **SO-101 Kinematics:** Pivot at `(X=500 mm, Y=325 mm)`, Base-to-Shoulder = 65 mm, `L1 = 145 mm`, `L2 = 145 mm`, `Wrist-to-TCP = 80 mm`.
* **Actuators:** 6× Feetech STS3215 12V serial bus servos (30 kg·cm stall / 15 kg·cm continuous; firmware ceiling 12.0 kg·cm = 80% continuous). Powered by onboard 12V 5Ah LiFePO4 pack.
* **Metrology Gantry:** Decoupled 4040 extrusion portal frame at 1,200 mm height, 120 Hz global-shutter USB3 camera (1280×1024, 6 mm lens), polarized 5000K LED bars, matte `tag36h11` AprilTags (IDs 0–3 corners, 10–12 robot sled, 20–22 target sled, 30–34 specimens).

---

## 4. Part III: Software Architecture & Safety Watchdog
* **Layer 1 (HAL & Telemetry):** 100 Hz STS3215 1 Mbps serial driver, 50 Hz ESP32-S3 UDP telemetry (pressure, battery, Hall sensors), 120 Hz USB3 frame grabber.
* **Layer 2 (Perception):** 4-corner homography warp + 120 Hz EKF rigid-body pose & velocity estimator.
* **Layer 3 (Control & LeRobot):** Open-Loop IK, 120 Hz Closed-Loop Visual Servo, GJM planner, MuJoCo/Three.js digital twin, and 30 Hz LeRobot v2 Parquet/MP4 dataset recorder.
* **Layer 4 (100 Hz Watchdog):** Auto soft-park `<= 200 ms` on pressure `< 3.5 bar`, pad `F_z < 1.5 N`, servo load `> 80%` for `> 1.5 s` or temp `> 65 °C`, or `< 50 mm` geofence breach.

---

## 5. Part IV: Verification Matrix (FAT / SAT)
| Test ID | Test Name | Stage | Quantitative Pass/Fail Criteria |
| :--- | :--- | :--- | :--- |
| TC-01 | Surface Flatness & Drift | Stage 2/3 | Drift < 5.0 mm in 30 s across 5 zones; certified flatness <= 0.4 um RMS. |
| TC-02 | Air-Pad Tipping Stress | Stage 2 | 400 g cube max-reach sweep: min pad normal force >= 1.5 N; zero touchdown; pressure drop < 0.2 bar. |
| TC-03 | Kinematic Reach & Dock | Stage 1 | 20/20 successful docks across Slots 1–4; Hall latch confirmed; repeatability <= +/- 2.0 mm. |
| TC-04 | Stage 2 Visual Servoing | Stage 2 | Open-loop shows recoil offset; 120 Hz Visual Servo achieves >= 95% (19/20) dock success. |
| TC-05 | Stage 3 Dual-Float Dock | Stage 3 | >= 90% 4-module assembly dock success; Target Sled stays in geofence; zero bumper hits. |
| TC-06 | Safety Interlock Injection | Stage 2/3 | Soft-park <= 200 ms on air vent (< 3.5 bar), E-stop, and simulated > 80% over-torque. |
| TC-07 | LeRobot Pipeline Parity | Stage 3 | 10 episodes @ 30 Hz: zero dropped frames; timestamp skew < 5 ms; MuJoCo recoil error < 10%. |
