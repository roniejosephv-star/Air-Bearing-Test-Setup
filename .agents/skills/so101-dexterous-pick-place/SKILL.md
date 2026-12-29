---
name: so101-dexterous-pick-place
description: >-
  Engineers, verifies, and visualizes ZERO-CHEAT contact-rich pick-and-place
  and multi-module assembly for the LeRobot SO-101 (SO-ARM100) 6-DOF arm on
  floating air-bearing testbeds in MuJoCo, Blender, URDF, OpenUSD, and Three.js.
  Enforces real micro-grapple affordances, upright cassette staging for thin
  panels, 5-DOF pose-constrained DLS IK, true friction/form-closure grasping
  (zero contype=0, zero teleporting, zero Math.random()), every-step collision
  and superimposition auditing, MP4 video inspection, and frame-accurate
  MuJoCo-to-Three.js trajectory replay.
---

# SO-101 Dexterous Real-World Pick-and-Place Skill

Use this skill whenever designing, auditing, simulating, or visualizing real-world
pick-and-place manipulation with the **official `TheRobotStudio/SO-ARM100` SO-101**
manipulator (6× Feetech `ST-3215-C047` servos, single moving revolute jaw).

## Non-Negotiable Zero-Cheat Rules
1. **NEVER disable collisions** (`contype=0, conaffinity=0`) on carried or target objects.
2. **NEVER teleport `qpos`** of a specimen during lift, transit, or docking (no sine-arc lerps, no snapping to slot coordinates).
3. **NEVER fake errors or telemetry** (`Math.random()`, hardcoded `PASS`, synthetic offsets). Every error, force, torque, and clearance metric MUST come from `MjData`.
4. **ALWAYS inspect the recorded `.mp4` video** directly via `read_file` before claiming any pick-and-place run works.

---

## 1. Real-World Spatial & Kinematic Ground Truth
Always verify exact values directly from `sim/staride_so101_real_mujoco.xml`:
- **SO-101 masses:** total `0.632006 kg`, moving `0.485006 kg`, pitching `0.385000 kg`.
- **Max horizontal reach (`shoulder_pan -> gripperframe`):** `~440.8 mm`.
- **Joint limits (rad):**
  - `shoulder_pan`: `[-1.91986, +1.91986]` (`±110°`)
  - `shoulder_lift`: `[-1.74533, +1.74533]` (`±100°`)
  - `elbow_flex`: `[-1.69000, +1.69000]` (`±96.8°`)
  - `wrist_flex`: `[-1.65806, +1.65806]` (`±95°`)
  - `wrist_roll`: `[-2.74385, +2.84121]` (`[-157°, +163°]`)
  - `gripper` (1 moving revolute jaw): `[-0.174533, +1.74533]` (`[-10°, +100°]`)
- **Real jaw tip-to-tip aperture:**
  - `-10°`: `6.1 mm` | `0°`: `19.9 mm` | `15°`: `41.4 mm` | `30°`: `62.4 mm` | `60°`: `100.7 mm` | `100°`: `140.8 mm`
- **Rated continuous torque (`ST-3215-C047`):** `10.0 kg·cm` (`0.981 N·m`); PRD firmware ceiling `12.0 kg·cm` (`1.177 N·m`); stall `30.0 kg·cm` (`2.942 N·m`).
- **Frame Parity (critical!):**
  - Blender / URDF / USD / MuJoCo: **Z-up** (`1 unit = 1 m`).
  - glTF 2.0 / Three.js: **Y-up** (`glTF (x, y, z) = Blender (x, z, -y)`).
  - Inside Three.js, **NEVER overwrite `g.quaternion` with `g.rotation.z = q`!** Always store `baseQuat = g.quaternion.clone()` and compute `g.quaternion.copy(baseQuat).multiply(q_Z(angle))`.

---

## 2. Grasp Affordance & Fixture Engineering
A smooth `120 mm` box or an `8 mm` flat slab lying on granite **cannot** be top-pinched by a 1-DOF revolute jaw. Always add real, physically modeled grasp fixtures:

1. **Micro-Grapple T-Handle (all specimens):**
   - **Neck/stem:** `16–18 mm` thick in jaw pinch axis × `34 mm` wide × `24 mm` tall (centered symmetrically inside the jaw pinch throat — comfortably gripped around `gripper ≈ 0°..12°`).
   - **Top catch flange:** `28–32 mm` wide × `36 mm` long × `6 mm` thick (creates **form closure** so the jaw resists slip even under transient acceleration!).
   - **Contact friction:** `condim="4"` (torsional friction resists twist!), `friction="1.6 0.02 0.01"`, stiff clean contact `solref="0.004 1" solimp="0.95 0.99 0.001"`.
   - **SO-101 jaw grip pads:** add high-friction silicone/TPU inner pad geoms (`condim="4"`, `friction="1.6 0.02 0.01"`) mounted directly on `gripper_link` (fixed jaw) and `moving_jaw_so101_v1_link` (moving jaw), verified clear of adjacent links at `t = 0`.
2. **Thin Solar Panels (`250 × 120 × 8 mm`):**
   - Stage **upright** inside low-profile **edge-cradle cassettes** matching their docked wing orientation — eliminates awkward mid-air 90° re-grasps and keeps the T-handle vertically aligned for pure top-down pick → lift → transit → vertical insertion.
3. **Clearance & Non-Superimposition Assertion (MUST run before simulation):**
   - Assert **zero AABB overlap** between all bodies at staging (`t = 0`).
   - Assert **zero AABB overlap** between all 4 modules when docked at `rail_slot_1..4` (`80 mm` pitch: trusses `120 mm` at Slots 1/4, upright `8 mm`-thin solar wings at Slots 2/3 → `≥ 20 mm` air gap between every neighbor!).
   - Assert every staging handle lies inside **`±105°` pan** and **`≤ 320 mm` horizontal reach**, with an **obstacle-free radial approach corridor** from the robot pivot.

---

## 3. 5-DOF Pose-Constrained DLS IK & Transit State Machine
Never use position-only 3-DOF IK for grasping — it bends the arm sideways and knocks adjacent modules.

- **Cost vector:** `e = [p_des - p_tcp, w_ori * (tool_axis × desired_axis)]` (5-DOF/6-DOF damped-least-squares Jacobian using `mj_jacSite` positional + rotational Jacobians, damped `λ² = 0.005..0.02`, clamped strictly to real joint limits).
- **Desired grasp orientation:** wrist/gripper approach axis pointed cleanly downward (`world -Z`) or horizontally inward, with jaw opening axis perpendicular to the T-handle stem (`wrist_roll` aligned to the handle!).
- **State Machine per Module (strictly progress-gated on real `MjData`, NOT blind timers!):**
  1. `OPEN_JAW` → drive `gripper` open (`~1.0–1.2 rad`).
  2. `HIGH_HOVER` → move above handle (`Z_handle + 0.09 m`).
  3. `VERTICAL_DESCEND` → drop straight vertically onto handle neck (`|ΔXY| ≤ 3 mm`).
  4. `JAW_PINCH` → close jaw with real torque limit (`~0.8–1.2 N·m`); verify real contact force on **both** fixed and moving jaw pads!
  5. `LIFT_CHECK` → lift vertically `+0.10 m`; **verify `specimen.z` ACTUALLY rose with TCP** (abort/fail honestly if dropped!).
  6. `HIGH_TRANSIT` → transit at obstacle-clearing altitude (`Z_bottom ≥ 0.28 m` over table and rail).
  7. `SLOT_HOVER` → align vertically directly above target `rail_slot_k`.
  8. `VERTICAL_INSERT` → lower smoothly until specimen foot seats into slot cradle.
  9. `JAW_RELEASE` → open jaw smoothly; wait for gravity settle on rail.
  10. `VERTICAL_RETRACT` → retract cleanly upward before moving to next module!

---

## 4. Collision, Superimposition & Video Audit Protocol
On **every simulation step**:
1. Track every contact with `c.dist < -0.002 m` (excluding permitted static resting contacts on `table_top`, cassettes, or rail slots). Print sorted worst-case penetration pairs (`mm`).
2. Track unintended displacement of every non-active specimen (`must stay ≤ 3.0 mm`).
3. Measure actual **final pose** of all 4 docked modules: `slot_xy_err_mm`, `seat_z_mm`, and `upright_tilt_deg`.
4. Render **`reports/renders/real_4module_assembly.mp4`** (`960×640`, 20–25 fps, HUD bar with active phase, live TCP err, real `min_dist_mm`, `ncon`, and `τ₂`), plus 4 keyframe PNGs.
5. **Inspect the `.mp4` directly using `read_file`** — check every transition visually for clipping, floating, dropped modules, jaw slip, or superimposition!

---

## 5. Exact MuJoCo → Three.js Trajectory Replay Contract
Export **`reports/assembly_trajectory_4mod.json`** sampled at `25–30 Hz` directly from `MjData`:
```json
{
  "schema": "staride_replay_v1",
  "fps": 25,
  "model": "sim/staride_so101_real_mujoco.xml",
  "summary": { "picked": 4, "docked": 4, "max_penetration_mm": 0.0, "max_knock_mm": 0.0 },
  "frames": [
    {
      "t": 0.0,
      "phase": "truss_left:high_hover",
      "robot_sled": [0.0, 0.0, 0.0],
      "target_sled": [0.0, 0.0, 0.0],
      "arm_q": [0, 0, 0, 0, 0, 0],
      "specimens": {
        "truss_left": [0.26, 0.45, 0.0, 1, 0, 0, 0],
        "solar_left": [0.23, 0.295, 0.0, 1, 0, 0, 0],
        "solar_right": [0.77, 0.295, 0.0, 1, 0, 0, 0],
        "truss_right": [0.74, 0.45, 0.0, 1, 0, 0, 0],
        "cal_cube": [0.32, 0.36, 0.0, 1, 0, 0, 0]
      },
      "tcp_xyz": [0.5, 0.55, 0.24],
      "tcp_err_mm": 0.0,
      "tau2_kgcm": 3.4,
      "ncon": 8,
      "min_dist_mm": 0.0,
      "jaw_contact_n": 0.0
    }
  ]
}
```
The HTML5 workbench MUST play back these exact recorded poses (zero sine arcs, zero `Math.random()`, zero detached overlays!) with **Play/Pause**, **Speed (`0.5× / 1× / 2×`)**, **Timeline Scrubber**, and a live **Collision / Clearance HUD**.
