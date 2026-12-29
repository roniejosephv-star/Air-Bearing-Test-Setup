"""Gate G3 — Real cv2.aruco DICT_APRILTAG_36h11 Overhead Camera Loop & GJM sanity tests."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))

from bench.airbearing_gjm import compute_planar_gjm_and_rns, estimate_sled_pad_fz
from bench.apriltag_tracker import AprilTagGantryTracker, render_synthetic_gantry_frame

MJCF = ROOT / "sim" / "generated" / "staride_bench_1g.xml"


def test_real_apriltag_36h11_detection_rate_and_accuracy():
    tracker = AprilTagGantryTracker(table_size_m=(1.0, 0.8), img_size_px=(1000, 800))
    rng = np.random.default_rng(7)
    detected_cnt = 0
    total_cnt = 0
    max_pos_err_mm = 0.0
    max_yaw_err_deg = 0.0

    # Sweep 50 real poses across the granite workspace
    for k in range(50):
        tx = 0.18 + 0.64 * ((k % 10) / 9.0)
        ty = 0.18 + 0.44 * ((k // 10) / 4.0)
        tyaw = math.radians(-40.0 + 80.0 * ((k % 7) / 6.0))
        img, _ = render_synthetic_gantry_frame({10: (tx, ty, tyaw)}, tag_size_m=0.056, noise_sigma_px=0.3, rng=rng)
        res = tracker.detect_image(img, k * 0.008)
        total_cnt += 1
        if 10 in res:
            detected_cnt += 1
            est = res[10]
            pos_err = math.hypot(est.xy_m[0] - tx, est.xy_m[1] - ty) * 1000.0
            dy = math.atan2(math.sin(est.yaw_rad - tyaw), math.cos(est.yaw_rad - tyaw))
            max_pos_err_mm = max(max_pos_err_mm, pos_err)
            max_yaw_err_deg = max(max_yaw_err_deg, abs(math.degrees(dy)))

    rate = detected_cnt / total_cnt
    assert rate >= 0.98, f"AprilTag detection rate too low: {rate*100:.1f}%"
    assert max_pos_err_mm < 1.5, f"AprilTag position error too high: {max_pos_err_mm:.2f} mm"
    assert max_yaw_err_deg < 0.5, f"AprilTag yaw error too high: {max_yaw_err_deg:.2f} deg"


def test_apriltag_latency_fifo_and_dropout_hold():
    tr = AprilTagGantryTracker(latency_steps=3, dropout_prob=0.0, pos_sigma_m=0.0, yaw_sigma_rad=0.0)
    seq = [(0.50, 0.30, 0.0), (0.52, 0.30, 0.1), (0.54, 0.30, 0.2), (0.56, 0.30, 0.3), (0.58, 0.30, 0.4)]
    outs = [tr.measure_with_latency({10: p}, i * 0.008)[10].xy_m[0] for i, p in enumerate(seq)]
    # With latency=3, sample 4 must report pose from step 1 (0.52), not step 4 (0.58)!
    assert abs(outs[4] - 0.52) < 1e-9, f"FIFO latency mismatch: {outs}"


def test_planar_gjm_rns_and_pad_normal_forces():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    sd = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("robot_sled_x", "robot_sled_y", "robot_sled_yaw")]
    ad = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")]
    tcp_sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "pinch_tcp")
    res = compute_planar_gjm_and_rns(model, data, sd, ad, tcp_sid)
    assert res["J_g"].shape == (3, 5)
    assert res["N_rns"].shape == (5, 5)
    assert res["sigma_min"] > 0.01

    sled_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "robot_base_sled")
    arm_bids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in (
        "base_link", "shoulder_link", "upper_arm_link", "lower_arm_link",
        "wrist_link", "gripper_link", "moving_jaw_so101_v1_link",
    )]
    pad_xy = np.array([[0.0, 0.125], [-0.10825, -0.0625], [0.10825, -0.0625]])
    fz, min_fz = estimate_sled_pad_fz(model, data, sled_bid, arm_bids, pad_xy)
    assert abs(float(np.sum(fz)) - 4.632006 * 9.81) < 1e-2
    assert min_fz >= 1.5, f"Unexpected rest-pose tipping: {fz}"
