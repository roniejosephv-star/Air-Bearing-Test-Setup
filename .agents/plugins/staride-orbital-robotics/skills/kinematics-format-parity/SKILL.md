---
name: kinematics-format-parity
description: >-
  Owns the single-source-of-truth parametric spec (spec/staride_ssot.yaml),
  upstream converter wrappers (newton-physics urdf-usd-converter and
  mujoco-usd-converter), Z-up to Y-up coordinate contract, and automated
  6-DOF non-zero FK + bounding-box parity gate across URDF, OpenUSD, MuJoCo
  MJCF, Blender GLB/STL, and Three.js.
---

# Kinematics & Format Parity Skill (Gate G1)

## Core Contract
- **Single Source of Truth:** `spec/staride_ssot.yaml` + upstream `TheRobotStudio/SO-ARM100/Simulation/SO101/so101_new_calib.urdf`.
- **No Hand-Written USD Builders:** Invoke `mujoco_usd_converter` / `urdf_usd_converter` directly from `scripts/generate_from_ssot.py`.
- **Frame & Quaternion Parity:**
  - SSOT / Blender / URDF / OpenUSD (`upAxis="Z"`) / MuJoCo: right-handed **`+Z` up**, meters, **`[w, x, y, z]`**.
  - glTF / Three.js: right-handed **`+Y` up**, **`[x, y, z, w]`** via `mjQuatToThree(w, x, y, z) = (x, z, -y, w)`.
  - Verify **all 6 joints** including `wrist_roll` and `gripper`, plus `sled_yaw = ±0.3 rad`.

## Mandatory Checks (`scripts/validate_asset_parity.py`)
1. `13/13+` collision STLs watertight; `mesh_manifest.json` face counts match disk.
2. Non-zero FK sweep (`-0.5, 0, +0.5 rad`; gripper `-0.1745, 0, +0.55, +1.15, +1.7453`) matches across URDF, USD, MJCF, and Node-parsed HTML within **`< 0.05 mm` and `< 0.05°`**.
3. World poses for all specimens, cassettes, bumpers, gantry, AprilTags, and dock slots agree within **`< 0.5 mm / 0.1°`**.
4. `cassette_inner_gap >= foot_width + 2.0 mm` and `max(|vis_bbox - col_bbox|) <= 2.0 mm` (excluding intentional rubber grip pads).
