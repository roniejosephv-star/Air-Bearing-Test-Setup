---
name: so101-dexterous-pick-place
description: >-
  Top-level orchestrator for zero-cheat, real-contact 4-module pick-and-place
  and assembly on the Staride Earth 1-G SO-101 air-bearing POC test bench.
  Delegates specialized layers to the 5 building-block skills bundled in
  .agents/plugins/staride-orbital-robotics/.
---

# SO-101 Air-Bearing POC Pick-and-Place Orchestrator

This skill orchestrates the **strictly gated `G0` → `G7` pipeline** defined in `docs/TASK_GATES.md` by composing the 5 skills inside `.agents/plugins/staride-orbital-robotics/`:

1. **`kinematics-format-parity`** (`G1`) — SSOT `spec/staride_ssot.yaml`, URDF/USD/MJCF/Blender sync, 6-DOF non-zero FK parity (`<0.05 mm / 0.05°`).
2. **`actuator-sysid-st3215`** (`G2`) — `third_party/so101-sim2real` ST-3215 servo twin, torque-speed droop, `4096`-tick quantization, latency, `±0.5°` backlash, `implicit` vs `implicitfast`.
3. **`airbearing-bench-testbed`** (`G3`–`G6`) — Real gantry `tag36h11` detector (`cv2.aruco`), micro-slope/tether drag, chamfered HOTDOCK/SIROM-inspired dock funnels, Stages 1→2→3 exit checks.
4. **`freefloat-airbearing-gjm`** (`G5`–`G6`) — Planar `SE(2)` GJM, RNS projector, dynamic singularities, 3-pad `Fz >= 1.5 N` tipping check (no fake thrusters or pinned sleds!).
5. **`threejs-digital-twin-viewer`** (`G7`) — `urdf-loader` / `staride_replay_v2` viewer (all 6 joints including `wrist_roll`!), Node FK sweep, live Browser QA.

## Non-Negotiable Zero-Cheat Rules
- Zero `contype=0` / `conaffinity=0` on active colliders.
- Zero `qpos` specimen teleporting after `t = 0`.
- Zero `Math.random()` fake errors or hardcoded `PASS`.
- Always verify gates with `scripts/check_gate.py --gate <Gx>` and inspect every recorded `.mp4` directly with `read_file`.
