# Staride Air-Bearing POC Testbed — Always-On Engineering Rules

1. **Earth 1-G Physical Bench First:** Model only hardware that physically sits on the granite air-bearing bench (`Stage 1` clamped → `Stage 2` robot sled floating → `Stage 3` dual-floating). Do NOT invent 0-G orbital propagators, fake cold-gas thrusters, or unphysical base pinning in Stage 2/3.
2. **Adopt, Don't Reinvent:** Reuse pinned upstream packages recorded in `third_party/LOCK.md` (`urdf-usd-converter`, `mujoco-usd-converter`, `Aron0709/so101-sim2real`, `ashBabu/SMASHe` / `pinocchio`, `cv2.aruco` / `pupil-apriltags`, `urdf-loader`). Write thin glue only.
3. **Zero-Cheat Simulation Integrity:** Never use `contype=0`/`conaffinity=0` on active colliders, never teleport specimen `qpos` after `t=0`, never fake errors with `Math.random()`, and never hardcode `PASS`. Every metric must come from live `MjData`.
4. **Single Coordinate-Frame Contract:** SSOT / Blender / URDF / OpenUSD (`upAxis="Z"`) / MuJoCo use right-handed `+Z` up and `[w, x, y, z]` quaternions. Three.js/glTF uses right-handed `+Y` up and `[x, y, z, w]` quaternions via one named helper (`mjQuatToThree(w,x,y,z) => [x,z,-y,w]`).
5. **Hard Gate Discipline:** Track `G0`–`G7` in `docs/TASK_GATES.md` (and GitHub Issues once a remote repo is linked). Never advance past a failing gate.
6. **Visual Verification Mandatory:** Always inspect recorded `.mp4` videos and keyframe PNGs directly via `read_file`, and verify HTML5 changes with `node --check` + Node FK tests + live Browser QA.
