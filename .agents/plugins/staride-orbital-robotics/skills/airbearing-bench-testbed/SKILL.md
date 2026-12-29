---
name: airbearing-bench-testbed
description: >-
  Builds and executes the 3-stage Earth 1-G granite air-bearing POC bench
  scenarios (Stage 1 clamped, Stage 2 robot sled floating, Stage 3 dual
  floating) with real overhead AprilTag vision (pupil-apriltags / cv2.aruco
  DICT_APRILTAG_36h11), table micro-slope, umbilical tether drag, chamfered
  lead-in dock funnels, and Go/No-Go hardware build readiness audits.
---

# Air-Bearing Bench Testbed & Vision Loop Skill (Gates G3–G6)

## Physical Test-Bench Fidelity
- Single unified `air_film_damping_ns_m` constant across MJCF and all test scripts.
- Real perturbations parameterized from SSOT: granite micro-slope (`0.00°–0.02°`), umbilical tether spring/drag, `±0.5°` ST-3215 backlash, payload `120–400 g`, sled mass `4.0` vs `5.0 kg`.
- Overhead gantry camera (`Z = 1.157 m`) renders frames into real `tag36h11` detector (`pupil-apriltags` or `cv2.aruco.DICT_APRILTAG_36h11`), feeding pose + latency ring buffer to Stage 2/3 closed-loop IK (zero noiseless oracle!).
- Docking rail slots use chamfered HOTDOCK/SIROM-inspired lead-in funnels (`±6 mm / ±6°` capture → `±2 mm` seated latch).

## Mandatory Exit Metrics (Every Stage)
- `4/4 PICKED · 4/4 DOCKED`
- `worst_penetration_mm <= 2.0` (silicone pad compression only)
- `max_knock_mm <= 3.0`
- `min(pad_fz) >= 1.5 N`
- Direct `read_file` visual inspection of `.mp4` and keyframes.
