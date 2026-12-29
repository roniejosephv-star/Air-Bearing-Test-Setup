---
name: threejs-digital-twin-viewer
description: >-
  Owns the HTML5/Three.js digital-twin viewer powered by gkjohnson/urdf-loaders
  (up="+Z"), canonical config/generated/scene_descriptor.json, and exact
  zero-duplication staride_replay_v2 playback for all 6 SO-101 joints
  (including wrist_roll!), split jaw forces, pad Fz, AprilTag residual, GJM
  sigma_min, and contact vectors, verified by Node FK sweep + live Browser QA.
---

# Three.js Digital-Twin Viewer Skill (Gate G7)

## Exact Parity Rules
1. Never duplicate hand-coded joint trees or sine-arc lerps — load frames directly via `urdf-loader` (`up="+Z"`) or preserve exact `baseQuat` multiplying `R_z(q)` for **all 6 joints (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`)**.
2. Never forget `setJointZ(glbJointGroups.roll, sim.qRoll)` (omitting it causes `90.01°` gripper / `39.03 mm` jaw error!).
3. Consume `config/generated/scene_descriptor.json` directly — zero hardcoded specimen/cassette/bumper coords.
4. `staride_replay_v2` must carry full 6-decimal `arm_q[6]`, `arm_dq[6]`, `arm_tau[6]`, `sled_vel`, `pad_fz[3]`, `jaw_fixed_n`, `jaw_moving_n`, `apriltag_err_mm`, `gjm_sigma_min`, `tcp_site_name`, `ncon`, `min_dist_mm`.
5. Gate check: Node headless FK sweep `< 0.05 mm / 0.05°` vs MuJoCo + `node --check` exit `0` + live Browser QA (`0` console errors, side-by-side PNG visual match).
