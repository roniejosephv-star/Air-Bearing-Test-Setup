"""Planar SE(2) Air-Bearing GJM, RNS Projector & 3-Pad Tipping Force Monitor (Gate G5)."""
from __future__ import annotations

import math

import mujoco
import numpy as np

G = 9.81


def compute_planar_gjm_and_rns(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    sled_dofs: list[int],
    arm_dofs: list[int],
    tcp_site_id: int,
) -> dict:
    """Compute coupled SE(2) inertia blocks (H_b, H_bm, H_m), GJM J_g, RNS projector & sigma_min."""
    nv = model.nv
    M = np.zeros((nv, nv), dtype=float)
    mujoco.mj_fullM(model, data, M)

    idx_b = np.array(sled_dofs, dtype=int)
    idx_m = np.array(arm_dofs, dtype=int)
    H_b = M[np.ix_(idx_b, idx_b)]
    H_bm = M[np.ix_(idx_b, idx_m)]
    H_m = M[np.ix_(idx_m, idx_m)]

    jacp = np.zeros((3, nv), dtype=float)
    jacr = np.zeros((3, nv), dtype=float)
    mujoco.mj_jacSite(model, data, jacp, jacr, tcp_site_id)
    # Task-space 3-DOF planar Jacobian (x, y, z) for end-effector
    J_b = jacp[:, idx_b]
    J_m = jacp[:, idx_m]

    # Zero-momentum Generalized Jacobian Matrix: J_g = J_m - J_b * H_b^-1 * H_bm
    H_b_inv_bm = np.linalg.solve(H_b + 1e-12 * np.eye(3), H_bm)
    J_g = J_m - J_b @ H_b_inv_bm

    # Reaction Null-Space projector: N_rns = I - pinv(H_bm) * H_bm
    n_arm = len(idx_m)
    N_rns = np.eye(n_arm) - np.linalg.pinv(H_bm) @ H_bm

    sv = np.linalg.svd(J_g, compute_uv=False)
    return {
        "H_b": H_b,
        "H_bm": H_bm,
        "H_m": H_m,
        "J_g": J_g,
        "N_rns": N_rns,
        "sigma_min": float(np.min(sv)),
        "cond_num": float(np.max(sv) / max(np.min(sv), 1e-9)),
    }


def compute_tripod_pad_normal_forces(
    total_mass_kg: float,
    moment_x_nm: float,
    moment_y_nm: float,
    pad_xy_m: np.ndarray,
) -> np.ndarray:
    """Solve exact static equilibrium for 3 New Way S102501 air-bearing pads: [sum Fz, Mx, My]."""
    A = np.array([
        [1.0, 1.0, 1.0],
        [pad_xy_m[0, 1], pad_xy_m[1, 1], pad_xy_m[2, 1]],
        [-pad_xy_m[0, 0], -pad_xy_m[1, 0], -pad_xy_m[2, 0]],
    ], dtype=float)
    b = np.array([total_mass_kg * G, moment_x_nm, moment_y_nm], dtype=float)
    return np.linalg.solve(A, b)


def estimate_sled_pad_fz(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    sled_body_id: int,
    arm_body_ids: list[int],
    pad_xy_m: np.ndarray,
    extra_payload_kg: float = 0.0,
    extra_payload_pos_world: np.ndarray | None = None,
) -> tuple[np.ndarray, float]:
    """Compute live 3-pad normal forces Fz[A,B,C] from current robot sled + arm + payload CoM."""
    origin = data.xpos[sled_body_id]
    R_sled = data.xmat[sled_body_id].reshape(3, 3)

    m_tot = float(model.body_mass[sled_body_id])
    p_com_sum = m_tot * (R_sled.T @ (data.xipos[sled_body_id] - origin))

    for bid in arm_body_ids:
        mb = float(model.body_mass[bid])
        m_tot += mb
        p_com_sum += mb * (R_sled.T @ (data.xipos[bid] - origin))

    if extra_payload_kg > 0.0 and extra_payload_pos_world is not None:
        m_tot += extra_payload_kg
        p_com_sum += extra_payload_kg * (R_sled.T @ (extra_payload_pos_world - origin))

    com_local = p_com_sum / max(m_tot, 1e-9)
    # Gravity force (0, 0, -m*g) produces torque r x F = (-m*g*y, +m*g*x, 0) balanced by pad moments
    mx = m_tot * G * com_local[1]
    my = -m_tot * G * com_local[0]
    fz = compute_tripod_pad_normal_forces(m_tot, mx, my, pad_xy_m)
    return fz, float(np.min(fz))
