"""Gate G2 — ST-3215 ServoBank (Aron0709/so101-sim2real) & implicit/implicitfast parity."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))

from bench.st3215_adapter import compute_dynamic_pinch_tcp_local, make_st3215_bank
from so101_sim2real.servo import rad_to_ticks, ticks_to_rad

MJCF = ROOT / "sim" / "generated" / "staride_bench_1g.xml"
NM_TO_KGCM = 1.0 / 0.0980665


def test_passive_drag_no_longer_double_counts_back_emf():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "shoulder_lift")
    damp = float(model.dof_damping[model.jnt_dofadr[jid]])
    passive_drag_kgcm_at_2rads = damp * 2.0 * NM_TO_KGCM
    assert passive_drag_kgcm_at_2rads < 1.5, f"Passive drag too high: {passive_drag_kgcm_at_2rads:.2f} kg·cm"


def test_st3215_torque_speed_droop_and_quantization():
    bank = make_st3215_bank(dt=0.002, use_backlash=False, use_latency=False)
    bank.reset(np.zeros(6))
    bank.command(np.array([1.0, 0, 0, 0, 0, 0]))
    tau_stall = bank.torque(np.zeros(6), np.zeros(6))[0]
    assert abs(tau_stall * NM_TO_KGCM - 30.0) < 0.2

    # At half no-load speed (4.717 / 2), available torque must drop to ~50% (15 kg·cm)
    bank.reset(np.zeros(6))
    bank.command(np.array([1.0, 0, 0, 0, 0, 0]))
    tau_half = bank.torque(np.zeros(6), np.array([4.717 / 2.0, 0, 0, 0, 0, 0]))[0]
    assert abs(tau_half * NM_TO_KGCM - 15.0) < 0.8

    # 4096-tick quantization check (0.0879 deg/tick)
    q_rnd = ticks_to_rad(rad_to_ticks(0.1234))
    assert abs(q_rnd - 0.1234) <= (2 * math.pi / 4096.0) / 2.0 + 1e-9


def test_st3215_backlash_deadband_and_latency():
    bank = make_st3215_bank(dt=0.002, use_backlash=True, use_latency=True)
    bank.reset(np.zeros(6))
    bank.command(np.array([0.4, 0, 0, 0, 0, 0]))
    # Latency = 0.010 s = 5 steps -> torque is 0 before step 5
    taus = [float(bank.torque(np.zeros(6), np.zeros(6))[0]) for _ in range(10)]
    assert all(abs(t) < 1e-9 for t in taus[:4]), f"Latency ignored: {taus[:5]}"
    # Backlash traversal yields zero initial torque, then engages cleanly
    assert max(abs(t) for t in taus[5:]) > 0.5


def test_dynamic_pinch_tcp_matches_mujoco_pad_midpoint():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    g_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_link")
    pfix_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_fixed_jaw")
    pmov_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_moving_jaw")
    gq_adr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "gripper")]

    for gq in (-0.1745, 0.0, 0.55, 1.15, 1.7453):
        data.qpos[:] = 0.0
        data.qpos[gq_adr] = gq
        mujoco.mj_forward(model, data)
        mj_mid = 0.5 * (data.geom_xpos[pfix_id] + data.geom_xpos[pmov_id])
        R = data.xmat[g_bid].reshape(3, 3)
        an_mid = data.xpos[g_bid] + R @ compute_dynamic_pinch_tcp_local(gq)
        err_mm = float(np.linalg.norm(mj_mid - an_mid) * 1000.0)
        assert err_mm < 0.05, f"Dynamic pinch TCP mismatch at gripper={gq}: {err_mm:.4f} mm"


def test_implicit_vs_implicitfast_freefloat_momentum_parity():
    def run_integrator(int_enum: int) -> tuple[float, np.ndarray]:
        model = mujoco.MjModel.from_xml_path(str(MJCF))
        model.opt.integrator = int_enum
        rq = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("robot_sled_x", "robot_sled_y", "robot_sled_yaw")]
        rd = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("robot_sled_x", "robot_sled_y", "robot_sled_yaw")]
        tq = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("target_sled_x", "target_sled_y", "target_sled_yaw")]
        td = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("target_sled_x", "target_sled_y", "target_sled_yaw")]
        aq = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")]
        ad = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")]
        model.dof_damping[rd] = 0.0  # pure zero-drag conservation test

        data = mujoco.MjData(model)
        data.qpos[aq] = [0.0, -0.35, 0.25, 0.20, -1.57, 0.2]
        mujoco.mj_forward(model, data)

        sys_bodies = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in (
            "robot_base_sled", "base_link", "shoulder_link", "upper_arm_link",
            "lower_arm_link", "wrist_link", "gripper_link", "moving_jaw_so101_v1_link",
        )]
        def mom_xy():
            p = np.zeros(2)
            for b in sys_bodies:
                vel = np.zeros(6)
                mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, b, vel, 0)
                p += model.body_mass[b] * vel[3:5]
            return p

        p0 = mom_xy()
        peak_err = 0.0
        q_goal = np.array([0.65, -0.35, 0.25, 0.20, -1.57, 0.2])
        for _ in range(300):
            data.qpos[tq] = 0.0; data.qvel[td] = 0.0
            tau = 20.0 * (q_goal - data.qpos[aq]) - 1.5 * data.qvel[ad] + data.qfrc_bias[ad]
            data.ctrl[:6] = np.clip(tau, -1.18, 1.18)
            mujoco.mj_step(model, data)
            peak_err = max(peak_err, float(np.linalg.norm(mom_xy() - p0)))
        return peak_err, data.qpos[rq].copy()

    err_if, q_if = run_integrator(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
    err_im, q_im = run_integrator(mujoco.mjtIntegrator.mjINT_IMPLICIT)
    assert err_im < 0.005, f"Implicit momentum drift too large: {err_im:.5f} N·s"
    assert float(np.linalg.norm(q_if[:2] - q_im[:2]) * 1000.0) < 0.5, "implicitfast vs implicit diverged >0.5 mm"
