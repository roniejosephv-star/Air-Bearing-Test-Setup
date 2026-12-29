"""Thin ST-3215-C047 adapter wrapping upstream Aron0709/so101-sim2real ServoBank."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml
from so101_sim2real.servo import ServoBank, ServoParams

ROOT = Path(__file__).resolve().parent.parent.parent
SSOT_PATH = ROOT / "spec" / "staride_ssot.yaml"


def load_st3215_params(
    kp: float = 34.0,
    kd: float = 1.6,
    use_backlash: bool = True,
    use_latency: bool = True,
    gripper_limit_fraction: float = 0.45,
) -> list[ServoParams]:
    """Build 6-joint ST-3215-C047 ServoParams anchored strictly to spec/staride_ssot.yaml."""
    ssot = yaml.safe_load(SSOT_PATH.read_text(encoding="utf-8"))
    act = ssot["actuators"]["st3215_c047"]
    tau_stall = float(act["stall_torque_nm"])
    v_noload = float(act["no_load_speed_rad_s"])
    lash = math.radians(float(act["backlash_deg"])) if use_backlash else 0.0
    lat = float(act["latency_s"]) if use_latency else 0.0
    db = int(act["deadband_ticks"])

    arm_p = ServoParams(
        kp=kp,
        kd=kd,
        torque_limit=tau_stall,
        max_speed=v_noload,
        latency=lat,
        deadband_ticks=db,
        backlash=lash,
    )
    grip_p = ServoParams(
        kp=16.0,
        kd=0.55,
        torque_limit=tau_stall * gripper_limit_fraction,
        max_speed=v_noload,
        latency=lat,
        deadband_ticks=db,
        backlash=lash,
    )
    return [arm_p] * 5 + [grip_p]


def make_st3215_bank(dt: float = 0.002, use_backlash: bool = True, use_latency: bool = True) -> ServoBank:
    return ServoBank(load_st3215_params(use_backlash=use_backlash, use_latency=use_latency), n=6, dt=dt)


def compute_dynamic_pinch_tcp_local(gripper_q_rad: float) -> np.ndarray:
    """Analytic midpoint between fixed & moving jaw pads in gripper_link frame (fixes 36.2 mm open drift!)."""
    # Exact pad centers verified from sim/generated/staride_bench_1g.xml:
    # pad_fixed_jaw: [-0.0085, 0.0, -0.088] in gripper_link
    # pad_moving_jaw: [-0.0117, -0.0646, 0.0188] in moving_jaw frame
    p_fix = np.array([-0.0085, 0.0, -0.088], dtype=float)
    # moving_jaw frame pos=[0.0202, 0.0188, -0.0234], quat=[0.7071055, 0.7071081, 0, 0] (+90 deg about X)
    c, s = math.cos(gripper_q_rad), math.sin(gripper_q_rad)
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    Rx90 = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
    t_jaw = np.array([0.0202, 0.0188, -0.0234])
    p_mov_local = np.array([-0.0117, -0.0646, 0.0188])
    p_mov = t_jaw + Rx90 @ (Rz @ p_mov_local)
    return 0.5 * (p_fix + p_mov)
