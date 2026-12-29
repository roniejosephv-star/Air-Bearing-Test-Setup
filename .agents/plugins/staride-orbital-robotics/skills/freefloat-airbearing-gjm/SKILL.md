---
name: freefloat-airbearing-gjm
description: >-
  Computes planar SE(2) coupled base-arm dynamics (H_b, H_bm, H_m),
  Generalized Jacobian Matrix (GJM), Reaction Null-Space (RNS) projector,
  dynamic singularity index, and 3-pad New Way S102501 tipping normal forces
  for floating air-bearing sleds in MuJoCo, cross-checked against
  ashBabu/SMASHe and SPART analytical equations.
---

# Air-Bearing Planar GJM & RNS Dynamics Skill (Gate G5)

## Coupled Equations (`SE(2)` Air-Bearing Sled: `x_b = [x, y, yaw]`)
- Extract full mass matrix via `mujoco.mj_fullM(model, data, M)`.
- Partition into `H_b` (`3×3`), `H_bm` (`3×n`), `H_m` (`n×n`).
- Zero-momentum GJM: `J_g = J_m - J_b @ inv(H_b) @ H_bm`.
- RNS projector: `N_rns = I - pinv(H_bm) @ H_bm` (minimizes sled reaction wrench).
- Dynamic singularity metric: `sigma_min(J_g)` (abort/reroute before `det(J_g) -> 0`).

## Physical Bench Rules
- **No fake thrusters or pinned sleds** in Stage 2/3!
- Always compute live 3-pad normal forces `F_z[A, B, C]` from total weight + pitching/rolling reaction moments; enforce `min(F_z) >= 1.5 N` (zero pad lift-off/scraping).
- Cross-check analytical conservation: during zero-contact free-slew with zero drag, linear/angular momentum error must stay **`< 1.0%`**.
