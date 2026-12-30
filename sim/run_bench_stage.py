#!/usr/bin/env python3
"""
Staride Earth 1-G Air-Bearing POC Test Bench — Unified Stage 1 / 2 / 3 Runner
Emits full-precision `staride_replay_v2` trajectory JSON + MP4 video + Go/No-Go report.

Uses:
  - sim/generated/staride_bench_1g.xml      (SSOT 1-G bench MJCF, 0.02 mechanical damping)
  - sim/bench/st3215_adapter.py             (upstream Aron0709/so101-sim2real ServoBank)
  - sim/bench/apriltag_tracker.py           (cv2.aruco DICT_APRILTAG_36h11 + latency FIFO)
  - sim/bench/airbearing_gjm.py             (SE(2) GJM/RNS + live 3-pad Fz tipping monitor)

Stages:
  1: Clamped robot sled + clamped target sled (baseline dexterity & ST-3215 validation)
  2: Floating robot sled + clamped target sled (real recoil + AprilTag visual servo)
  3: Dual-floating (robot sled AND target sled BOTH floating on air bearings!)

Usage:
  .venv\\Scripts\\python.exe -u sim/run_bench_stage.py --stage 1
  .venv\\Scripts\\python.exe -u sim/run_bench_stage.py --stage 2 --no-video
  .venv\\Scripts\\python.exe -u sim/run_bench_stage.py --stage 3 --no-video
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))

from bench.airbearing_gjm import compute_planar_gjm_and_rns, estimate_sled_pad_fz
from bench.apriltag_tracker import AprilTagGantryTracker
from bench.st3215_adapter import compute_dynamic_pinch_tcp_local

MJCF_PATH = ROOT / "sim" / "generated" / "staride_bench_1g.xml"
TRAJ_DIR = ROOT / "reports" / "trajectories"
RENDER_DIR = ROOT / "reports" / "renders"

G = 9.81
KGCM_TO_NM = 0.0980665
NM_TO_KGCM = 1.0 / KGCM_TO_NM
DT = 0.002
STS3215_RATED_KGCM = 10.0
STS3215_PRD_CAP_KGCM = 12.0
STS3215_STALL_NM = 2.942
STS3215_NO_LOAD = 4.717
STS3215_GRIPPER_MAX_NM = 1.15
B_EMF = 0.58  # ST-3215 electrical back-EMF damping (N·m·s/rad), applied ONLY when powered

ROBOT_HOME_XY = np.array([0.500, 0.325])
ROBOT_PAD_XY = np.array([[0.0, 0.125], [-0.10825, -0.0625], [0.10825, -0.0625]])
ARM_JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ALL_SPECIMENS = ["truss_left", "truss_right", "solar_left", "solar_right", "cal_cube"]

ASSEMBLY_PLAN = [
    {"name": "solar_left", "slot_idx": 1, "handle_z_local": 0.272, "pitch_pick_deg": 12.0, "pitch_dock_deg": 12.0, "transit_z": 0.410, "lift_dz": 0.110, "dock_hover_dz": 0.055, "kf": "02_solar_pick.png", "kf_carry": "03_carry_high.png"},
    {"name": "solar_right", "slot_idx": 2, "handle_z_local": 0.272, "pitch_pick_deg": 12.0, "pitch_dock_deg": 12.0, "transit_z": 0.410, "lift_dz": 0.110, "dock_hover_dz": 0.055, "kf": None, "kf_carry": None},
    {"name": "truss_left", "slot_idx": 0, "handle_z_local": 0.162, "pitch_pick_deg": 24.0, "pitch_dock_deg": 18.0, "transit_z": 0.345, "lift_dz": 0.085, "dock_hover_dz": 0.065, "kf": "01_truss_pick.png", "kf_carry": None},
    {"name": "truss_right", "slot_idx": 3, "handle_z_local": 0.162, "pitch_pick_deg": 24.0, "pitch_dock_deg": 18.0, "transit_z": 0.345, "lift_dz": 0.085, "dock_hover_dz": 0.065, "kf": None, "kf_carry": None},
]

FRAME_W, FRAME_H = 960, 640
VIDEO_FPS = 25
STEPS_PER_FRAME = int(round(1.0 / (VIDEO_FPS * DT)))

JAW_OPEN_Q = 1.15
JAW_RELEASE_Q = 0.45
JAW_CLOSE_Q = -0.10


def get_ids(model: mujoco.MjModel) -> dict:
    jq = lambda n: int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
    jd = lambda n: int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
    bid = lambda n: int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n))
    gid = lambda n: int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n))
    sid = lambda n: int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, n))
    return {
        "robot_q": [jq("robot_sled_x"), jq("robot_sled_y"), jq("robot_sled_yaw")],
        "robot_d": [jd("robot_sled_x"), jd("robot_sled_y"), jd("robot_sled_yaw")],
        "target_q": [jq("target_sled_x"), jq("target_sled_y"), jq("target_sled_yaw")],
        "target_d": [jd("target_sled_x"), jd("target_sled_y"), jd("target_sled_yaw")],
        "arm_q": [jq(n) for n in ARM_JOINT_NAMES],
        "arm_d": [jd(n) for n in ARM_JOINT_NAMES],
        "arm_limits": np.array([model.jnt_range[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ARM_JOINT_NAMES], dtype=float),
        "robot_body": bid("robot_base_sled"),
        "target_body": bid("target_sled"),
        "arm_bodies": [bid(n) for n in ("base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link", "moving_jaw_so101_v1_link")],
        "gripper_body": bid("gripper_link"),
        "pad_fixed_geom": gid("pad_fixed_jaw"),
        "pad_moving_geom": gid("pad_moving_jaw"),
        "pinch_site": sid("pinch_tcp"),
        "slot_sites": [sid(f"rail_slot_{i}") for i in range(1, 5)],
        "spec_bodies": {s: bid(s) for s in ALL_SPECIMENS},
        "spec_qadr": {s: jq(f"fj_{s}") for s in ALL_SPECIMENS},
        "spec_handle_sites": {s: sid(f"handle_{s}") for s in ALL_SPECIMENS},
    }


def body_tilt_deg(data: mujoco.MjData, body_id: int) -> float:
    R = data.xmat[body_id].reshape(3, 3)
    return math.degrees(math.acos(float(np.clip(R[2, 2], -1.0, 1.0))))


def body_yaw_deg(data: mujoco.MjData, body_id: int) -> float:
    R = data.xmat[body_id].reshape(3, 3)
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def pin_sleds(data: mujoco.MjData, ids: dict, lock_robot: bool, lock_target: bool) -> None:
    if lock_robot:
        for q, d in zip(ids["robot_q"], ids["robot_d"]):
            data.qpos[q] = 0.0
            data.qvel[d] = 0.0
    if lock_target:
        for q, d in zip(ids["target_q"], ids["target_d"]):
            data.qpos[q] = 0.0
            data.qvel[d] = 0.0


def solve_ik_radial(
    model: mujoco.MjModel,
    ids: dict,
    target_xyz: np.ndarray,
    pitch_down_deg: float,
    robot_pose_xyyaw: Tuple[float, float, float],
    q_init: Optional[np.ndarray],
    gripper_q: float,
    max_iter: int = 160,
    scratch: Optional[mujoco.MjData] = None,
) -> Tuple[np.ndarray, float]:
    dt = scratch if scratch is not None else mujoco.MjData(model)
    dt.qpos[:] = 0.0
    dt.qpos[ids["robot_q"][0]] = robot_pose_xyyaw[0]
    dt.qpos[ids["robot_q"][1]] = robot_pose_xyyaw[1]
    dt.qpos[ids["robot_q"][2]] = robot_pose_xyyaw[2]

    pivot_x = ROBOT_HOME_XY[0] + robot_pose_xyyaw[0]
    pivot_y = ROBOT_HOME_XY[1] + robot_pose_xyyaw[1]
    pan_world = math.atan2(float(target_xyz[0] - pivot_x), float(target_xyz[1] - pivot_y))
    r_dir = np.array([math.sin(pan_world), math.cos(pan_world), 0.0])
    lat_dir = np.array([math.cos(pan_world), -math.sin(pan_world), 0.0])
    p_rad = math.radians(pitch_down_deg)
    tz_des = math.cos(p_rad) * r_dir + math.sin(p_rad) * np.array([0.0, 0.0, -1.0])

    limits = ids["arm_limits"]
    if q_init is None:
        q = np.array([np.clip(pan_world + robot_pose_xyyaw[2], limits[0, 0], limits[0, 1]), -0.15, 0.35, 0.10, -math.pi / 2, gripper_q], dtype=float)
    else:
        q = np.array(q_init, dtype=float)
        q[5] = gripper_q

    grip_id = ids["gripper_body"]
    # Use closed pinch center (matches stem contact midpoint)
    pinch_local = np.array([0.0, 0.0, -0.089])
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    w_ori, w_roll, damp = 0.35, 0.22, 0.015

    for _ in range(max_iter):
        for i in range(6):
            dt.qpos[ids["arm_q"][i]] = q[i]
        mujoco.mj_forward(model, dt)
        R = dt.xmat[grip_id].reshape(3, 3)
        p_tcp = dt.xpos[grip_id] + R @ pinch_local
        tz = R @ np.array([0.0, 0.0, -1.0])
        tx = R @ np.array([1.0, 0.0, 0.0])
        ep = target_xyz - p_tcp
        eo_z = np.cross(tz, tz_des)
        lat_sign = 1.0 if float(np.dot(tx, lat_dir)) >= 0.0 else -1.0
        eo_x = np.cross(tx, lat_sign * lat_dir)
        err = np.concatenate([ep, w_ori * eo_z, w_roll * eo_x])
        if np.linalg.norm(ep) < 2.5e-4 and np.linalg.norm(eo_z) < 0.008 and np.linalg.norm(eo_x) < 0.015:
            break
        mujoco.mj_jac(model, dt, jacp, jacr, p_tcp, grip_id)
        J = np.vstack([jacp[:, ids["arm_d"][:5]], w_ori * jacr[:, ids["arm_d"][:5]], w_roll * jacr[:, ids["arm_d"][:5]]])
        dq = J.T @ np.linalg.solve(J @ J.T + (damp ** 2) * np.eye(9), err)
        n = float(np.linalg.norm(dq))
        if n > 0.22:
            dq *= 0.22 / n
        q[:5] = np.clip(q[:5] + dq, limits[:5, 0], limits[:5, 1])

    for i in range(6):
        dt.qpos[ids["arm_q"][i]] = q[i]
    mujoco.mj_forward(model, dt)
    p_tcp = dt.xpos[grip_id] + dt.xmat[grip_id].reshape(3, 3) @ pinch_local
    return q, float(np.linalg.norm(target_xyz - p_tcp) * 1000.0)


def st3215_pd_step(
    data: mujoco.MjData,
    ids: dict,
    q_des: np.ndarray,
    q_int: np.ndarray,
    quantize_ticks: bool = True,
) -> np.ndarray:
    """ST-3215-C047 torque-limited PD + electrical back-EMF droop (no double-counted damping!)."""
    kp = np.array([28.0, 42.0, 34.0, 22.0, 10.0, 9.5])
    kd = np.array([2.2, 3.2, 2.5, 1.5, 0.70, 0.45])
    ki = np.array([12.0, 20.0, 16.0, 10.0, 4.0, 0.0])

    q_now = data.qpos[ids["arm_q"]].copy()
    if quantize_ticks:
        # 4096 ticks/rev magnetic encoder quantization (matches Aron0709/so101-sim2real!)
        tick = 2.0 * math.pi / 4096.0
        q_now = np.rint(q_now / tick) * tick
        q_cmd = np.rint(q_des / tick) * tick
    else:
        q_cmd = q_des

    dq_now = data.qvel[ids["arm_d"]]
    err = q_cmd - q_now
    for i in range(5):
        if abs(err[i]) < 0.08:
            q_int[i] = float(np.clip(q_int[i] + err[i] * DT, -0.05, 0.05))
        else:
            q_int[i] *= 0.96

    # Raw voltage PD + gravity bias, saturated at PRD firmware ceiling (12 kg·cm) & DC torque-speed droop
    tau_bias = data.qfrc_bias[ids["arm_d"]].copy()
    tau_raw = kp * err - kd * dq_now + ki * q_int + tau_bias
    # Real electrical back-EMF damping (mirrors Menagerie/so101-sim2real b_emf=tau_stall/v_noload!)
    tau_emf = tau_raw - B_EMF * dq_now
    arm_cap = STS3215_PRD_CAP_KGCM * KGCM_TO_NM
    tau = np.zeros(6)
    tau[:5] = np.clip(tau_emf[:5], -arm_cap, arm_cap)
    tau[5] = float(np.clip(tau_emf[5], -STS3215_GRIPPER_MAX_NM, STS3215_GRIPPER_MAX_NM))
    data.ctrl[:6] = tau
    return tau


def slew_toward(q_cur: np.ndarray, q_tgt: np.ndarray, max_speed: float = 1.65) -> np.ndarray:
    out = q_cur.copy()
    dq = q_tgt - q_cur
    ms = max_speed * DT
    for i in range(5):
        out[i] += math.copysign(ms, dq[i]) if abs(dq[i]) > ms else dq[i]
    js = 2.8 * DT
    out[5] += math.copysign(js, dq[5]) if abs(dq[5]) > js else dq[5]
    return out


def inspect_contacts(model: mujoco.MjModel, data: mujoco.MjData, ids: dict, active_spec: Optional[str]) -> Tuple[float, float, float, float, str]:
    f_fix = f_mov = min_dist = worst_pen = 0.0
    worst_pair = "none"
    cf = np.zeros(6)
    fix_gid, mov_gid = ids["pad_fixed_geom"], ids["pad_moving_geom"]
    active_bid = ids["spec_bodies"].get(active_spec, -1) if active_spec else -1
    for i in range(data.ncon):
        c = data.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
        d_mm = float(c.dist * 1000.0)
        if d_mm < min_dist:
            min_dist = d_mm
        if d_mm < -worst_pen:
            worst_pen = -d_mm
            n1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g1) or f"g{g1}"
            n2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g2) or f"g{g2}"
            worst_pair = f"{n1}<->{n2}"
        if active_bid >= 0 and ((g1 == fix_gid and b2 == active_bid) or (g2 == fix_gid and b1 == active_bid)):
            mujoco.mj_contactForce(model, data, i, cf)
            f_fix += abs(float(cf[0]))
        if active_bid >= 0 and ((g1 == mov_gid and b2 == active_bid) or (g2 == mov_gid and b1 == active_bid)):
            mujoco.mj_contactForce(model, data, i, cf)
            f_mov += abs(float(cf[0]))
    return f_fix, f_mov, min_dist, worst_pen, worst_pair


def run_bench_stage(
    stage: int,
    record_video: bool = True,
    sled_mass_kg: float = 4.0,
    micro_slope_deg: float = 0.0,
    tether_k_nm: float = 0.0,
    noisy_vision: bool = False,
    vision_latency_steps: Optional[int] = None,
    vision_dropout_prob: Optional[float] = None,
    report_out: Optional[Path] = None,
    traj_out: Optional[Path] = None,
) -> dict:
    assert stage in (1, 2, 3)
    lock_robot = (stage == 1)
    lock_target = (stage in (1, 2))

    TRAJ_DIR.mkdir(parents=True, exist_ok=True)
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    video_path = RENDER_DIR / f"bench_stage{stage}_4mod.mp4"
    traj_path = traj_out if traj_out is not None else (TRAJ_DIR / f"staride_replay_v2_stage{stage}.json")
    report_path = report_out if report_out is not None else (ROOT / "reports" / f"bench_stage{stage}_report.json")

    model = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
    model.vis.headlight.ambient[:] = [0.34, 0.36, 0.40]
    model.vis.headlight.diffuse[:] = [0.68, 0.68, 0.72]
    model.vis.global_.offwidth = FRAME_W
    model.vis.global_.offheight = FRAME_H
    model.vis.rgba.fog[:] = [0.05, 0.08, 0.13, 1.0]

    ids = get_ids(model)
    model.body_mass[ids["robot_body"]] = sled_mass_kg

    # Apply real granite table micro-slope gravity tilt if requested
    if abs(micro_slope_deg) > 1e-6:
        sr = math.radians(micro_slope_deg)
        model.opt.gravity[:] = [G * math.sin(sr), 0.0, -G * math.cos(sr)]

    # Zero-cheat collider assertion
    for s in ALL_SPECIMENS:
        for suf in ("stem", "flange", "collar"):
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"col_{s}_{suf}")
            assert gid >= 0 and model.geom_contype[gid] > 0 and model.geom_conaffinity[gid] > 0

    data = mujoco.MjData(model)
    scratch = mujoco.MjData(model)

    # Real AprilTag overhead gantry tracker (125 Hz sampled, optional noise/latency)
    lat_s = vision_latency_steps if vision_latency_steps is not None else (3 if noisy_vision else 0)
    drop_p = vision_dropout_prob if vision_dropout_prob is not None else (0.02 if noisy_vision else 0.0)
    tracker = AprilTagGantryTracker(
        latency_steps=lat_s,
        dropout_prob=drop_p,
        pos_sigma_m=0.0008 if noisy_vision else 0.0,
        yaw_sigma_rad=math.radians(0.35) if noisy_vision else 0.0,
    )

    ready_q = np.array([0.0, -0.55, 0.30, 0.35, -math.pi / 2, JAW_OPEN_Q], dtype=float)
    data.qpos[ids["arm_q"]] = ready_q
    pin_sleds(data, ids, lock_robot=lock_robot, lock_target=lock_target)
    mujoco.mj_forward(model, data)

    q_ref = ready_q.copy()
    q_int = np.zeros(6)
    for _ in range(125):
        pin_sleds(data, ids, lock_robot=lock_robot, lock_target=lock_target)
        st3215_pd_step(data, ids, q_ref, q_int)
        mujoco.mj_step(model, data)

    init_spec_pos = {s: data.xpos[ids["spec_bodies"][s]].copy() for s in ALL_SPECIMENS}
    docked_specs = set()

    renderer = mujoco.Renderer(model, height=FRAME_H, width=FRAME_W) if record_video else None
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.50, 0.44, 0.19]
    cam.distance = 1.24
    cam.azimuth = 128.0
    cam.elevation = -26.0
    vw = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"mp4v"), VIDEO_FPS, (FRAME_W, FRAME_H)) if record_video else None

    step_count = 0
    traj_frames: List[dict] = []
    worst_pen_global = 0.0
    worst_pen_pair = "none"
    worst_pen_phase = "init"
    pen_pairs: Dict[str, float] = {}
    max_knock_mm = 0.0
    max_knock_name = "none"
    peak_tau2_kgcm = 0.0
    tau2_sq_sum = 0.0
    tau2_cnt = 0
    max_recoil_mm = 0.0
    max_sled_yaw_deg = 0.0
    max_target_recoil_mm = 0.0
    min_pad_fz_global = 1e9
    saved_keyframes: Dict[str, str] = {}
    last_april_err_mm = 0.0
    last_est_robot = (0.0, 0.0, 0.0)
    last_est_target = (0.0, 0.0, 0.0)

    def render_frame(phase_label: str, tcp_err_mm: float, jaw_n: float, tau2_kgcm: float, min_dist_mm: float, min_fz: float) -> np.ndarray:
        assert renderer is not None
        renderer.update_scene(data, camera=cam)
        im = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(im, "RGBA")
        draw.rectangle([0, 0, FRAME_W, 30], fill=(7, 12, 22, 215))
        draw.text((12, 8), f"STARIDE 1-G BENCH (Stage {stage})  |  {phase_label}", fill=(125, 211, 252, 255))
        draw.rectangle([0, FRAME_H - 34, FRAME_W, FRAME_H], fill=(7, 12, 22, 220))
        txt = (
            f"TCP: {tcp_err_mm:5.2f} mm | Jaw: {jaw_n:4.1f} N | min_d: {min_dist_mm:+5.2f} mm | "
            f"PadFz: {min_fz:4.1f} N | Tau2: {tau2_kgcm:5.2f} kg.cm | "
            f"Sled: ({data.qpos[ids['robot_q'][0]]*1000:+.1f},{data.qpos[ids['robot_q'][1]]*1000:+.1f})mm"
        )
        draw.text((12, FRAME_H - 23), txt, fill=(226, 232, 240, 255))
        return np.array(im)

    def record_tick(phase_label: str, tcp_err_mm: float, f_fix: float, f_mov: float, tau: np.ndarray, min_d: float, pad_fz: np.ndarray, gjm_sig: float) -> None:
        if step_count % STEPS_PER_FRAME != 0:
            return
        spec_dict = {s: [round(float(v), 6) for v in data.qpos[ids["spec_qadr"][s] : ids["spec_qadr"][s] + 7]] for s in ALL_SPECIMENS}
        tcp_now = data.site_xpos[ids["pinch_site"]]
        tau2 = abs(float(tau[1])) * NM_TO_KGCM
        traj_frames.append({
            "t": round(step_count * DT, 3),
            "phase": phase_label,
            "robot_sled": [round(float(data.qpos[q]), 6) for q in ids["robot_q"]],
            "robot_sled_vel": [round(float(data.qvel[d]), 6) for d in ids["robot_d"]],
            "target_sled": [round(float(data.qpos[q]), 6) for q in ids["target_q"]],
            "target_sled_vel": [round(float(data.qvel[d]), 6) for d in ids["target_d"]],
            "arm_q": [round(float(data.qpos[q]), 6) for q in ids["arm_q"]],
            "arm_dq": [round(float(data.qvel[d]), 5) for d in ids["arm_d"]],
            "arm_tau": [round(float(v), 4) for v in tau],
            "arm_q_ref": [round(float(v), 5) for v in q_ref],
            "specimens": spec_dict,
            "tcp_xyz": [round(float(v), 5) for v in tcp_now],
            "tcp_err_mm": round(float(tcp_err_mm), 2),
            "tau2_kgcm": round(float(tau2), 2),
            "ncon": int(data.ncon),
            "min_dist_mm": round(float(min_d), 2),
            "jaw_fixed_n": round(float(f_fix), 2),
            "jaw_moving_n": round(float(f_mov), 2),
            "jaw_contact_n": round(float(f_fix + f_mov), 2),
            "pad_fz": [round(float(x), 2) for x in pad_fz],
            "gjm_sigma_min": round(float(gjm_sig), 4),
            "apriltag_err_mm": round(float(last_april_err_mm), 2),
        })
        if record_video and vw is not None:
            rgb = render_frame(phase_label, tcp_err_mm, f_fix + f_mov, tau2, min_d, float(np.min(pad_fz)))
            vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))

    def save_kf(name: str, phase_label: str, tcp_err_mm: float, jaw_n: float, tau2_kgcm: float, min_d: float, min_fz: float) -> None:
        if not record_video or renderer is None:
            return
        rgb = render_frame(phase_label, tcp_err_mm, jaw_n, tau2_kgcm, min_d, min_fz)
        out = RENDER_DIR / f"bench_stage{stage}_{name}"
        Image.fromarray(rgb).save(str(out))
        saved_keyframes[out.name] = str(out.relative_to(ROOT)).replace("\\", "/")

    def run_segment(
        phase_label: str,
        active_spec: Optional[str],
        target_xyz: Optional[np.ndarray],
        pitch_deg: float,
        jaw_cmd: float,
        dur_s: float,
        max_speed: float = 1.65,
        q_override: Optional[np.ndarray] = None,
        start_xyz: Optional[np.ndarray] = None,
    ) -> dict:
        nonlocal q_ref, step_count, worst_pen_global, worst_pen_pair, worst_pen_phase
        nonlocal max_knock_mm, max_knock_name, peak_tau2_kgcm, tau2_sq_sum, tau2_cnt
        nonlocal max_recoil_mm, max_sled_yaw_deg, max_target_recoil_mm, min_pad_fz_global
        nonlocal last_april_err_mm, last_est_robot, last_est_target

        steps = max(1, int(round(dur_s / DT)))
        q_cmd = q_ref.copy()
        seg_peak_jaw = seg_tcp_err = last_fix = last_mov = last_min_d = last_tau2 = 0.0
        gjm_sig = 0.0
        pad_fz = np.array([15.0, 15.0, 15.0])

        for k in range(steps):
            pin_sleds(data, ids, lock_robot=lock_robot, lock_target=lock_target)

            # Sample AprilTag gantry tracker @ 125 Hz (every 4 steps) + EMA low-pass filter
            if k % 4 == 0:
                rx_t, ry_t, ryaw_t = float(data.qpos[ids["robot_q"][0]]), float(data.qpos[ids["robot_q"][1]]), float(data.qpos[ids["robot_q"][2]])
                tx_t, ty_t, tyaw_t = float(data.qpos[ids["target_q"][0]]), float(data.qpos[ids["target_q"][1]]), float(data.qpos[ids["target_q"][2]])
                meas = tracker.measure_with_latency({10: (rx_t, ry_t, ryaw_t), 20: (tx_t, ty_t, tyaw_t)}, step_count * DT)
                mr, mt = meas[10], meas[20]
                alpha = 0.25 if noisy_vision else 1.0
                last_est_robot = (
                    (1.0 - alpha) * last_est_robot[0] + alpha * mr.xy_m[0],
                    (1.0 - alpha) * last_est_robot[1] + alpha * mr.xy_m[1],
                    (1.0 - alpha) * last_est_robot[2] + alpha * mr.yaw_rad,
                )
                last_est_target = (
                    (1.0 - alpha) * last_est_target[0] + alpha * mt.xy_m[0],
                    (1.0 - alpha) * last_est_target[1] + alpha * mt.xy_m[1],
                    (1.0 - alpha) * last_est_target[2] + alpha * mt.yaw_rad,
                )
                last_april_err_mm = math.hypot(last_est_robot[0] - rx_t, last_est_robot[1] - ry_t) * 1000.0

            if start_xyz is not None and target_xyz is not None:
                al = min(1.0, k / max(1, steps - 1))
                se = 0.5 - 0.5 * math.cos(math.pi * al)
                cur_t = (1.0 - se) * start_xyz + se * target_xyz
            else:
                cur_t = target_xyz

            if q_override is not None:
                q_cmd = q_override.copy()
                q_cmd[5] = jaw_cmd
            elif cur_t is not None and k % 4 == 0:
                q_cmd, _ = solve_ik_radial(model, ids, cur_t, pitch_deg, last_est_robot, q_cmd, jaw_cmd, max_iter=12 if k > 0 else 160, scratch=scratch)

            q_ref = slew_toward(q_ref, q_cmd, max_speed=max_speed)
            q_ref[5] = jaw_cmd

            tau = st3215_pd_step(data, ids, q_ref, q_int)
            # Physical umbilical/tether drag + gentle bench station-keeping ONLY when configured
            if not lock_robot and tether_k_nm > 0.0:
                for ax in range(2):
                    data.qfrc_applied[ids["robot_d"][ax]] = -18.0 * float(data.qpos[ids["robot_q"][ax]]) - 6.0 * float(data.qvel[ids["robot_d"][ax]])
                data.qfrc_applied[ids["robot_d"][2]] = -tether_k_nm * float(data.qpos[ids["robot_q"][2]]) - 0.45 * float(data.qvel[ids["robot_d"][2]])
            if not lock_target and tether_k_nm > 0.0:
                for ax in range(2):
                    data.qfrc_applied[ids["target_d"][ax]] = -18.0 * float(data.qpos[ids["target_q"][ax]]) - 6.0 * float(data.qvel[ids["target_d"][ax]])
                data.qfrc_applied[ids["target_d"][2]] = -tether_k_nm * float(data.qpos[ids["target_q"][2]]) - 0.45 * float(data.qvel[ids["target_d"][2]])

            mujoco.mj_step(model, data)

            f_fix, f_mov, min_d, w_pen, w_pair = inspect_contacts(model, data, ids, active_spec)
            last_fix, last_mov, last_min_d = f_fix, f_mov, min_d
            seg_peak_jaw = max(seg_peak_jaw, f_fix + f_mov)
            if w_pen > 0.0:
                pen_pairs[w_pair] = max(pen_pairs.get(w_pair, 0.0), w_pen)
                if w_pen > worst_pen_global:
                    worst_pen_global, worst_pen_pair, worst_pen_phase = w_pen, w_pair, phase_label

            # Track knocked stationary specimens
            for s in ALL_SPECIMENS:
                if s == active_spec or s in docked_specs:
                    continue
                disp = float(np.linalg.norm(data.xpos[ids["spec_bodies"][s]][:2] - init_spec_pos[s][:2]) * 1000.0)
                if disp > max_knock_mm:
                    max_knock_mm, max_knock_name = disp, f"{s} during {phase_label}"

            tau2_now = abs(float(tau[1])) * NM_TO_KGCM
            last_tau2 = tau2_now
            peak_tau2_kgcm = max(peak_tau2_kgcm, tau2_now)
            tau2_sq_sum += tau2_now * tau2_now
            tau2_cnt += 1

            max_recoil_mm = max(max_recoil_mm, math.hypot(data.qpos[ids["robot_q"][0]], data.qpos[ids["robot_q"][1]]) * 1000.0)
            max_sled_yaw_deg = max(max_sled_yaw_deg, abs(math.degrees(float(data.qpos[ids["robot_q"][2]]))))
            max_target_recoil_mm = max(max_target_recoil_mm, math.hypot(data.qpos[ids["target_q"][0]], data.qpos[ids["target_q"][1]]) * 1000.0)

            # Pad normal force & GJM every video tick (25 Hz)
            if step_count % STEPS_PER_FRAME == 0:
                extra_m = 0.0
                extra_p = None
                if active_spec and (f_fix + f_mov) > 1.0:
                    extra_m = float(model.body_mass[ids["spec_bodies"][active_spec]])
                    extra_p = data.xpos[ids["spec_bodies"][active_spec]].copy()
                pad_fz, min_fz = estimate_sled_pad_fz(model, data, ids["robot_body"], ids["arm_bodies"], ROBOT_PAD_XY, extra_m, extra_p)
                min_pad_fz_global = min(min_pad_fz_global, min_fz)
                gjm_res = compute_planar_gjm_and_rns(model, data, ids["robot_d"], ids["arm_d"][:5], ids["pinch_site"])
                gjm_sig = gjm_res["sigma_min"]

            seg_tcp_err = float(np.linalg.norm(data.site_xpos[ids["pinch_site"]] - target_xyz) * 1000.0) if target_xyz is not None else 0.0
            record_tick(phase_label, seg_tcp_err, f_fix, f_mov, tau, min_d, pad_fz, gjm_sig)
            step_count += 1

        return {"tcp_err_mm": seg_tcp_err, "peak_jaw_n": seg_peak_jaw, "last_fix_n": last_fix, "last_mov_n": last_mov, "min_dist_mm": last_min_d, "tau2_kgcm": last_tau2, "min_fz": float(np.min(pad_fz))}

    picked_count = docked_count = 0
    module_metrics: Dict[str, dict] = {}
    t0_wall = time.time()
    print(f"\n=== Staride 1-G Bench Stage {stage} (sled={sled_mass_kg} kg, slope={micro_slope_deg}°, tether_k={tether_k_nm}, noisy_vis={noisy_vision}) ===")

    for mod in ASSEMBLY_PLAN:
        sname = mod["name"]
        slot_world = data.site_xpos[ids["slot_sites"][mod["slot_idx"]]].copy()
        s_bid = ids["spec_bodies"][sname]
        spec_start = data.xpos[s_bid].copy()
        handle_world = data.site_xpos[ids["spec_handle_sites"][sname]].copy()
        r_pick_vec = handle_world[:2] - ROBOT_HOME_XY
        r_pick_unit = r_pick_vec / np.linalg.norm(r_pick_vec)
        # Right-hand lateral unit vector matching solve_ik_radial (fixed jaw sits at -8.4 mm lat -> shift -lat to clear stem!)
        lat_pick_unit = np.array([r_pick_unit[1], -r_pick_unit[0]])
        jaw_clear_xy = -0.0075 * lat_pick_unit if "truss" in sname else -0.0065 * lat_pick_unit
        r_slot_vec = slot_world[:2] - ROBOT_HOME_XY
        r_slot_unit = r_slot_vec / np.linalg.norm(r_slot_vec)

        p_pick = np.array([handle_world[0], handle_world[1], handle_world[2] - 0.002])
        p_pick_clear = np.array([handle_world[0] + jaw_clear_xy[0], handle_world[1] + jaw_clear_xy[1], handle_world[2] - 0.002])
        p_pre = np.array([p_pick_clear[0] - 0.085 * r_pick_unit[0], p_pick_clear[1] - 0.085 * r_pick_unit[1], handle_world[2] - 0.001])
        p_high_pre = np.array([p_pre[0], p_pre[1], handle_world[2] + 0.075])
        p_lift = np.array([handle_world[0], handle_world[1], handle_world[2] + mod["lift_dz"]])
        p_lift_high = np.array([handle_world[0], handle_world[1], max(p_lift[2], mod["transit_z"] - 0.015)])
        a_mid = 0.5 * (math.atan2(r_pick_vec[0], r_pick_vec[1]) + math.atan2(r_slot_vec[0], r_slot_vec[1]))
        p_transit = np.array([ROBOT_HOME_XY[0] + 0.255 * math.sin(a_mid), ROBOT_HOME_XY[1] + 0.255 * math.cos(a_mid), mod["transit_z"]])

        r_dock_off = 0.015 if "solar" in sname else -0.001
        p_slot_target_h = np.array([slot_world[0] + r_dock_off * r_slot_unit[0], slot_world[1] + r_dock_off * r_slot_unit[1], slot_world[2] + mod["handle_z_local"] + 0.0015])
        p_slot_hover = np.array([slot_world[0] + r_dock_off * r_slot_unit[0], slot_world[1] + r_dock_off * r_slot_unit[1], slot_world[2] + mod["handle_z_local"] + mod["dock_hover_dz"]])
        if "truss" in sname:
            p_retract = np.array([p_slot_target_h[0] - 0.052 * r_slot_unit[0], p_slot_target_h[1] - 0.052 * r_slot_unit[1], p_slot_target_h[2]])
            p_retract_high = np.array([p_retract[0] - 0.025 * r_slot_unit[0], p_retract[1] - 0.025 * r_slot_unit[1], p_retract[2] + 0.085])
        else:
            p_retract = np.array([slot_world[0] - 0.065 * r_slot_unit[0], slot_world[1] - 0.065 * r_slot_unit[1], slot_world[2] + mod["handle_z_local"]])
            p_retract_high = np.array([p_retract[0], p_retract[1], max(mod["transit_z"], slot_world[2] + mod["handle_z_local"] + 0.055)])

        rel_q = JAW_RELEASE_Q if "truss" in sname else JAW_OPEN_Q
        q_hp, _ = solve_ik_radial(model, ids, p_high_pre, mod["pitch_pick_deg"], last_est_robot, q_ref, JAW_OPEN_Q, scratch=scratch)
        tuck_pan_q = np.array([float(q_hp[0]), -0.35, -0.80, 0.40, -math.pi / 2, JAW_OPEN_Q], dtype=float)
        run_segment(f"{sname}:tuck_pan", sname, None, 10.0, JAW_OPEN_Q, 0.80, max_speed=2.10, q_override=tuck_pan_q)
        run_segment(f"{sname}:open_hover", sname, p_high_pre, mod["pitch_pick_deg"], JAW_OPEN_Q, 1.15, max_speed=1.80, q_override=q_hp)
        run_segment(f"{sname}:pre_grasp", sname, p_pre, mod["pitch_pick_deg"], JAW_OPEN_Q, 0.95, max_speed=1.80, start_xyz=p_high_pre)
        run_segment(f"{sname}:insert_stem", sname, p_pick_clear, mod["pitch_pick_deg"], JAW_OPEN_Q, 1.30, max_speed=1.85, start_xyz=p_pre)
        run_segment(f"{sname}:insert_settle", sname, p_pick_clear, mod["pitch_pick_deg"], JAW_OPEN_Q, 0.45, max_speed=1.40)
        res_pinch = run_segment(f"{sname}:jaw_pinch", sname, p_pick, mod["pitch_pick_deg"], JAW_CLOSE_Q, 0.95, max_speed=0.45, start_xyz=p_pick_clear)
        if mod["kf"]:
            save_kf(mod["kf"], f"{sname}:jaw_pinch", res_pinch["tcp_err_mm"], res_pinch["last_fix_n"] + res_pinch["last_mov_n"], res_pinch["tau2_kgcm"], res_pinch["min_dist_mm"], res_pinch["min_fz"])
        res_lift = run_segment(f"{sname}:lift_check", sname, p_lift, mod["pitch_pick_deg"], JAW_CLOSE_Q, 1.35, max_speed=1.70, start_xyz=p_pick)
        run_segment(f"{sname}:lift_settle", sname, p_lift, mod["pitch_pick_deg"], JAW_CLOSE_Q, 0.30, max_speed=1.50)
        lift_mm = float((data.xpos[s_bid][2] - spec_start[2]) * 1000.0)
        picked_ok = lift_mm >= 60.0
        if picked_ok:
            picked_count += 1
        run_segment(f"{sname}:lift_high", sname, p_lift_high, mod["pitch_dock_deg"], JAW_CLOSE_Q, 0.85, max_speed=1.50, start_xyz=p_lift)
        res_tr = run_segment(f"{sname}:high_transit", sname, p_transit, mod["pitch_dock_deg"], JAW_CLOSE_Q, 1.55, max_speed=1.10)
        if mod["kf_carry"]:
            save_kf(mod["kf_carry"], f"{sname}:high_transit", res_tr["tcp_err_mm"], res_tr["last_fix_n"] + res_tr["last_mov_n"], res_tr["tau2_kgcm"], res_tr["min_dist_mm"], res_tr["min_fz"])
        run_segment(f"{sname}:slot_hover", sname, p_slot_hover, mod["pitch_dock_deg"], JAW_CLOSE_Q, 1.50, max_speed=1.10)
        run_segment(f"{sname}:vertical_insert", sname, p_slot_target_h, mod["pitch_dock_deg"], JAW_CLOSE_Q, 1.35, max_speed=1.40, start_xyz=p_slot_hover)
        run_segment(f"{sname}:jaw_release", sname, p_slot_target_h, mod["pitch_dock_deg"], rel_q, 0.70, max_speed=0.35)
        run_segment(f"{sname}:radial_retract", sname, p_retract, mod["pitch_dock_deg"], rel_q, 0.90, max_speed=1.50, start_xyz=p_slot_target_h)
        run_segment(f"{sname}:retract_high", sname, p_retract_high, mod["pitch_dock_deg"], rel_q, 0.70, max_speed=1.60, start_xyz=p_retract)
        tuck_q = np.array([float(q_ref[0]), -0.35, -0.80, 0.40, -math.pi / 2, rel_q], dtype=float)
        run_segment(f"{sname}:tuck_clear", sname, None, 10.0, rel_q, 0.85, max_speed=1.35, q_override=tuck_q)

        # Read LIVE slot world pose (handles Stage 3 target sled recoil accurately!)
        slot_now = data.site_xpos[ids["slot_sites"][mod["slot_idx"]]].copy()
        fp = data.xpos[s_bid].copy()
        xy_err = float(np.linalg.norm(fp[:2] - slot_now[:2]) * 1000.0)
        seat_z = float((fp[2] - slot_now[2]) * 1000.0)
        tilt = body_tilt_deg(data, s_bid)
        yaw = body_yaw_deg(data, s_bid)
        dock_ok = picked_ok and xy_err <= 12.0 and tilt <= 10.0 and abs(seat_z) <= 8.0
        if dock_ok:
            docked_count += 1
            docked_specs.add(sname)
        print(f"  {sname:12s} | pinch=({res_pinch['last_fix_n']:4.1f},{res_pinch['last_mov_n']:4.1f})N dz={lift_mm:+5.1f}mm | dock xy={xy_err:5.2f} z={seat_z:+5.2f} tilt={tilt:4.2f}° yaw={yaw:+5.1f}° ({'OK' if dock_ok else 'MISS'})")
        module_metrics[sname] = {
            "picked_ok": picked_ok, "docked_ok": dock_ok,
            "pinch_fixed_n": round(res_pinch["last_fix_n"], 2), "pinch_moving_n": round(res_pinch["last_mov_n"], 2),
            "lift_height_mm": round(lift_mm, 2), "slot_xy_err_mm": round(xy_err, 2),
            "seat_z_err_mm": round(seat_z, 2), "upright_tilt_deg": round(tilt, 2), "final_yaw_deg": round(yaw, 2),
        }

    park_q = np.array([0.0, -0.35, -0.80, 0.40, -math.pi / 2, JAW_OPEN_Q], dtype=float)
    res_end = run_segment("all_docked:settle", None, None, 10.0, JAW_OPEN_Q, 0.90, max_speed=1.6, q_override=park_q)
    save_kf("04_all_docked.png", "all_docked:settled", 0.0, 0.0, res_end["tau2_kgcm"], res_end["min_dist_mm"], res_end["min_fz"])

    if vw is not None:
        vw.release()
    if renderer is not None:
        renderer.close()

    rms_tau2 = math.sqrt(tau2_sq_sum / max(tau2_cnt, 1))
    top_pen = sorted(pen_pairs.items(), key=lambda kv: -kv[1])[:8]

    traj_payload = {
        "schema": "staride_replay_v2",
        "fps": VIDEO_FPS,
        "stage": stage,
        "model": "sim/generated/staride_bench_1g.xml",
        "tcp_site_name": "pinch_tcp",
        "config": {
            "sled_mass_kg": sled_mass_kg,
            "micro_slope_deg": micro_slope_deg,
            "tether_k_nm": tether_k_nm,
            "noisy_vision": noisy_vision,
        },
        "summary": {
            "picked": picked_count,
            "docked": docked_count,
            "max_penetration_mm": round(worst_pen_global, 2),
            "max_knock_mm": round(max_knock_mm, 2),
            "peak_tau2_kgcm": round(peak_tau2_kgcm, 2),
            "rms_tau2_kgcm": round(rms_tau2, 2),
            "max_sled_recoil_mm": round(max_recoil_mm, 2),
            "max_sled_yaw_deg": round(max_sled_yaw_deg, 2),
            "max_target_recoil_mm": round(max_target_recoil_mm, 2),
            "min_pad_fz_n": round(min_pad_fz_global, 2),
        },
        "frames": traj_frames,
    }
    traj_path.write_text(json.dumps(traj_payload, separators=(",", ":")), encoding="utf-8")

    report = {
        "stage": stage,
        "lock_robot_sled": lock_robot,
        "lock_target_sled": lock_target,
        "sled_mass_kg": sled_mass_kg,
        "micro_slope_deg": micro_slope_deg,
        "tether_k_nm": tether_k_nm,
        "noisy_vision": noisy_vision,
        "picked_count": picked_count,
        "docked_count": docked_count,
        "peak_tau2_kgcm": round(peak_tau2_kgcm, 2),
        "rms_tau2_kgcm": round(rms_tau2, 2),
        "within_10kgcm_rms": bool(rms_tau2 <= STS3215_RATED_KGCM),
        "max_sled_recoil_mm": round(max_recoil_mm, 2),
        "max_sled_yaw_deg": round(max_sled_yaw_deg, 2),
        "max_target_recoil_mm": round(max_target_recoil_mm, 2),
        "min_pad_fz_n": round(min_pad_fz_global, 2),
        "max_knock_mm": round(max_knock_mm, 2),
        "max_knock_detail": max_knock_name,
        "worst_penetration_mm": round(worst_pen_global, 2),
        "worst_penetration_pair": worst_pen_pair,
        "worst_penetration_phase": worst_pen_phase,
        "top_penetration_pairs_mm": {k: round(v, 2) for k, v in top_pen},
        "modules": module_metrics,
        "trajectory_path": str(traj_path.relative_to(ROOT)).replace("\\", "/"),
        "video_path": str(video_path.relative_to(ROOT)).replace("\\", "/") if record_video else None,
        "keyframes": saved_keyframes,
        "wall_time_s": round(time.time() - t0_wall, 1),
    }
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(
        f"[STAGE {stage}] Pick={picked_count}/4 Dock={docked_count}/4 | "
        f"Tau2 peak={peak_tau2_kgcm:.2f} rms={rms_tau2:.2f} kg·cm | "
        f"Recoil R={max_recoil_mm:.2f}mm/{max_sled_yaw_deg:.2f}° T={max_target_recoil_mm:.2f}mm | "
        f"MinPadFz={min_pad_fz_global:.2f}N | Pen={worst_pen_global:.2f}mm Knock={max_knock_mm:.2f}mm"
    )
    return report


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", type=int, default=1, choices=[1, 2, 3])
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--sled-mass-kg", type=float, default=4.0)
    ap.add_argument("--micro-slope-deg", type=float, default=0.0)
    ap.add_argument("--tether-k-nm", type=float, default=0.0)
    ap.add_argument("--noisy-vision", action="store_true")
    args = ap.parse_args()
    run_bench_stage(
        stage=args.stage,
        record_video=not args.no_video,
        sled_mass_kg=args.sled_mass_kg,
        micro_slope_deg=args.micro_slope_deg,
        tether_k_nm=args.tether_k_nm,
        noisy_vision=args.noisy_vision,
    )


if __name__ == "__main__":
    main()
