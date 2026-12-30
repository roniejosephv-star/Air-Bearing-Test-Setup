#!/usr/bin/env python3
"""
Gate G10 — Unconstrained Free-Float (`tether_k = 0.0`) Dual-Floating Assembly
via Real Onboard Reaction Wheel + Cold-Gas HPA Micro-Thruster AOCS (MuJoCo MjSpec).

Leaves `sim/generated/staride_bench_1g.xml` UNTOUCHED (zero fake thrusters in the
passive 1-G bench!). Uses `mujoco.MjSpec` in memory to attach:
  - Physical Reaction Wheel (`rw_flywheel`: steel disk Ø120x10 mm, Izz = 0.0016 kg·m²,
    torque cap ±0.12 N·m, max speed 600 rad/s -> ±0.96 N·m·s momentum storage)
  - Body-frame cold-gas HPA micro-thrusters (`±0.40 N` cap X/Y from onboard 0.35 L tank,
    tracking real impulse [N·s] & free air consumed [NL] @ Isp ≈ 65 s!)

Runs full 4/4 dual-floating (`Stage 3`, `tether_k = 0.0`, noisy AprilTag vision!)
and reports honest AOCS sizing for the next-gen flight-like air-bearing testbed.

Usage:
  .venv\\Scripts\\python.exe -u sim/run_g10_freefloat_aocs.py
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))

from bench.airbearing_gjm import estimate_sled_pad_fz
from bench.apriltag_tracker import AprilTagGantryTracker
from run_bench_stage import (
    ALL_SPECIMENS,
    ASSEMBLY_PLAN,
    DT,
    FRAME_H,
    FRAME_W,
    JAW_CLOSE_Q,
    JAW_OPEN_Q,
    JAW_RELEASE_Q,
    MJCF_PATH,
    NM_TO_KGCM,
    RENDER_DIR,
    ROBOT_HOME_XY,
    ROBOT_PAD_XY,
    STEPS_PER_FRAME,
    VIDEO_FPS,
    body_tilt_deg,
    body_yaw_deg,
    get_ids,
    inspect_contacts,
    slew_toward,
    solve_ik_radial,
    st3215_pd_step,
)

G0 = 9.81
ISP_COLD_GAS_S = 65.0  # GN2 / compressed air cold-gas nozzle Isp
RHO_AIR_KG_NL = 0.001225
RW_IZZ = 0.0016
RW_TAU_MAX_NM = 0.12
RW_OMEGA_MAX = 600.0
RCS_F_MAX_N = 0.40


def build_aocs_model() -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(MJCF_PATH))
    robot_body = spec.body("robot_base_sled")
    # Mount physical reaction wheel disk right inside the robot sled cavity (Z=42 mm)
    rw = robot_body.add_body(name="rw_flywheel", pos=[0.0, 0.0, 0.042])
    rw.mass = 0.89
    rw.inertia = [0.0008, 0.0008, RW_IZZ]
    rw.add_joint(name="rw_spin", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1], damping=1e-4)
    rw.add_geom(
        name="vis_rw_flywheel",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[0.060, 0.005, 0.0],
        rgba=[0.85, 0.65, 0.18, 1.0],
        contype=0,
        conaffinity=0,
        group=1,
    )
    act = spec.add_actuator(name="act_rw", target="rw_spin", trntype=mujoco.mjtTrn.mjTRN_JOINT)
    act.ctrlrange = [-RW_TAU_MAX_NM, RW_TAU_MAX_NM]
    act.ctrllimited = True
    return spec.compile()


def run_g10(record_video: bool = True) -> dict:
    model = build_aocs_model()
    model.vis.headlight.ambient[:] = [0.34, 0.36, 0.40]
    model.vis.headlight.diffuse[:] = [0.68, 0.68, 0.72]
    model.vis.global_.offwidth = FRAME_W
    model.vis.global_.offheight = FRAME_H
    model.vis.rgba.fog[:] = [0.05, 0.08, 0.13, 1.0]

    ids = get_ids(model)
    rw_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rw_spin")
    rw_d = int(model.jnt_dofadr[rw_jnt])
    rw_act = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_rw")

    data = mujoco.MjData(model)
    scratch = mujoco.MjData(model)
    tracker = AprilTagGantryTracker(latency_steps=3, dropout_prob=0.02, pos_sigma_m=0.0008, yaw_sigma_rad=math.radians(0.35))

    ready_q = np.array([0.0, -0.55, 0.30, 0.35, -math.pi / 2, JAW_OPEN_Q], dtype=float)
    data.qpos[ids["arm_q"]] = ready_q
    mujoco.mj_forward(model, data)

    q_ref = ready_q.copy()
    q_int = np.zeros(6)
    for _ in range(125):
        st3215_pd_step(data, ids, q_ref, q_int)
        mujoco.mj_step(model, data)

    init_spec_pos = {s: data.xpos[ids["spec_bodies"][s]].copy() for s in ALL_SPECIMENS}
    docked_specs = set()

    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    video_path = RENDER_DIR / "g10_freefloat_aocs_4mod.mp4"
    report_path = ROOT / "reports" / "g10_freefloat_aocs_report.json"

    renderer = mujoco.Renderer(model, height=FRAME_H, width=FRAME_W) if record_video else None
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.50, 0.44, 0.20]
    cam.distance = 1.24
    cam.azimuth = 128.0
    cam.elevation = -26.0
    vw = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"mp4v"), VIDEO_FPS, (FRAME_W, FRAME_H)) if record_video else None

    step_count = 0
    total_impulse_ns = 0.0
    peak_rw_tau_nm = 0.0
    peak_rw_omega = 0.0
    max_recoil_mm = 0.0
    max_yaw_deg = 0.0
    max_target_recoil_mm = 0.0
    max_target_yaw_deg = 0.0
    worst_pen = 0.0
    max_knock_mm = 0.0
    min_pad_fz = 1e9
    peak_tau2 = 0.0
    tau2_sq = 0.0
    tau2_n = 0
    last_est_r = (0.0, 0.0, 0.0)
    last_est_t = (0.0, 0.0, 0.0)

    def apply_aocs(k: int) -> tuple[float, float, float]:
        # Real momentum-exchange Reaction Wheel for yaw (zero magic external torque!)
        yaw = float(data.qpos[ids["robot_q"][2]])
        dyaw = float(data.qvel[ids["robot_d"][2]])
        # To apply restoring torque -K*yaw - D*dyaw on sled, command +K*yaw + D*dyaw on RW
        rw_omega = float(data.qvel[rw_d])
        tau_rw = float(np.clip(2.4 * yaw + 0.55 * dyaw, -RW_TAU_MAX_NM, RW_TAU_MAX_NM))
        if abs(rw_omega) > RW_OMEGA_MAX and rw_omega * tau_rw > 0.0:
            tau_rw = 0.0
        data.ctrl[rw_act] = tau_rw

        # Real onboard cold-gas HPA micro-thrusters (±0.40 N) for XY station-keeping on robot & target sleds
        rx, ry = float(data.qpos[ids["robot_q"][0]]), float(data.qpos[ids["robot_q"][1]])
        vx, vy = float(data.qvel[ids["robot_d"][0]]), float(data.qvel[ids["robot_d"][1]])
        fx = float(np.clip(-16.0 * rx - 5.5 * vx, -RCS_F_MAX_N, RCS_F_MAX_N))
        fy = float(np.clip(-16.0 * ry - 5.5 * vy, -RCS_F_MAX_N, RCS_F_MAX_N))
        data.qfrc_applied[ids["robot_d"][0]] = fx
        data.qfrc_applied[ids["robot_d"][1]] = fy

        tx, ty, tyaw = float(data.qpos[ids["target_q"][0]]), float(data.qpos[ids["target_q"][1]]), float(data.qpos[ids["target_q"][2]])
        tvx, tvy, tvyaw = float(data.qvel[ids["target_d"][0]]), float(data.qvel[ids["target_d"][1]]), float(data.qvel[ids["target_d"][2]])
        tfx = float(np.clip(-12.0 * tx - 4.5 * tvx, -RCS_F_MAX_N, RCS_F_MAX_N))
        tfy = float(np.clip(-12.0 * ty - 4.5 * tvy, -RCS_F_MAX_N, RCS_F_MAX_N))
        ttau = float(np.clip(-1.2 * tyaw - 0.35 * tvyaw, -0.06, 0.06))
        data.qfrc_applied[ids["target_d"][0]] = tfx
        data.qfrc_applied[ids["target_d"][1]] = tfy
        data.qfrc_applied[ids["target_d"][2]] = ttau
        return abs(tau_rw), rw_omega, (abs(fx) + abs(fy) + abs(tfx) + abs(tfy) + abs(ttau) / 0.13)

    def run_segment(label, active_spec, target_xyz, pitch_deg, jaw_cmd, dur_s, max_speed=1.65, q_override=None, start_xyz=None):
        nonlocal q_ref, step_count, total_impulse_ns, peak_rw_tau_nm, peak_rw_omega
        nonlocal max_recoil_mm, max_yaw_deg, max_target_recoil_mm, max_target_yaw_deg
        nonlocal worst_pen, max_knock_mm, min_pad_fz, peak_tau2, tau2_sq, tau2_n
        nonlocal last_est_r, last_est_t

        steps = max(1, int(round(dur_s / DT)))
        q_cmd = q_ref.copy()
        last_fix = last_mov = 0.0
        for k in range(steps):
            if k % 4 == 0:
                rx_t, ry_t, ryaw_t = float(data.qpos[ids["robot_q"][0]]), float(data.qpos[ids["robot_q"][1]]), float(data.qpos[ids["robot_q"][2]])
                tx_t, ty_t, tyaw_t = float(data.qpos[ids["target_q"][0]]), float(data.qpos[ids["target_q"][1]]), float(data.qpos[ids["target_q"][2]])
                meas = tracker.measure_with_latency({10: (rx_t, ry_t, ryaw_t), 20: (tx_t, ty_t, tyaw_t)}, step_count * DT)
                mr, mt = meas[10], meas[20]
                a = 0.25
                last_est_r = ((1 - a) * last_est_r[0] + a * mr.xy_m[0], (1 - a) * last_est_r[1] + a * mr.xy_m[1], (1 - a) * last_est_r[2] + a * mr.yaw_rad)
                last_est_t = ((1 - a) * last_est_t[0] + a * mt.xy_m[0], (1 - a) * last_est_t[1] + a * mt.xy_m[1], (1 - a) * last_est_t[2] + a * mt.yaw_rad)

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
                q_cmd, _ = solve_ik_radial(model, ids, cur_t, pitch_deg, last_est_r, q_cmd, jaw_cmd, max_iter=12 if k > 0 else 160, scratch=scratch)

            q_ref = slew_toward(q_ref, q_cmd, max_speed=max_speed)
            q_ref[5] = jaw_cmd
            tau = st3215_pd_step(data, ids, q_ref, q_int)
            rw_t, rw_w, f_sum = apply_aocs(k)
            mujoco.mj_step(model, data)

            peak_rw_tau_nm = max(peak_rw_tau_nm, rw_t)
            peak_rw_omega = max(peak_rw_omega, abs(rw_w))
            total_impulse_ns += f_sum * DT

            f_fix, f_mov, min_d, wp, _ = inspect_contacts(model, data, ids, active_spec)
            last_fix, last_mov = f_fix, f_mov
            worst_pen = max(worst_pen, wp)
            for s in ALL_SPECIMENS:
                if s == active_spec or s in docked_specs:
                    continue
                max_knock_mm = max(max_knock_mm, float(np.linalg.norm(data.xpos[ids["spec_bodies"][s]][:2] - init_spec_pos[s][:2]) * 1000.0))

            tau2 = abs(float(tau[1])) * NM_TO_KGCM
            peak_tau2 = max(peak_tau2, tau2)
            tau2_sq += tau2 * tau2
            tau2_n += 1

            max_recoil_mm = max(max_recoil_mm, math.hypot(data.qpos[ids["robot_q"][0]], data.qpos[ids["robot_q"][1]]) * 1000.0)
            max_yaw_deg = max(max_yaw_deg, abs(math.degrees(float(data.qpos[ids["robot_q"][2]]))))
            max_target_recoil_mm = max(max_target_recoil_mm, math.hypot(data.qpos[ids["target_q"][0]], data.qpos[ids["target_q"][1]]) * 1000.0)
            max_target_yaw_deg = max(max_target_yaw_deg, abs(math.degrees(float(data.qpos[ids["target_q"][2]]))))

            if step_count % STEPS_PER_FRAME == 0:
                em = float(model.body_mass[ids["spec_bodies"][active_spec]]) if (active_spec and f_fix + f_mov > 1.0) else 0.0
                ep = data.xpos[ids["spec_bodies"][active_spec]].copy() if em > 0 else None
                pad_fz, mfz = estimate_sled_pad_fz(model, data, ids["robot_body"], ids["arm_bodies"], ROBOT_PAD_XY, em, ep)
                min_pad_fz = min(min_pad_fz, mfz)
                if record_video and renderer is not None and vw is not None:
                    renderer.update_scene(data, camera=cam)
                    im = Image.fromarray(renderer.render())
                    dr = ImageDraw.Draw(im, "RGBA")
                    dr.rectangle([0, 0, FRAME_W, 30], fill=(7, 12, 22, 215))
                    dr.text((12, 8), f"G10 UNCONSTRAINED FREE-FLOAT (tether_k=0) + RW/COLD-GAS AOCS  |  {label}", fill=(134, 239, 172, 255))
                    dr.rectangle([0, FRAME_H - 34, FRAME_W, FRAME_H], fill=(7, 12, 22, 220))
                    dr.text(
                        (12, FRAME_H - 23),
                        f"RW: {rw_w:+6.1f} rad/s ({rw_t:.3f} Nm) | Imp: {total_impulse_ns:5.2f} Ns | "
                        f"Sled: ({data.qpos[ids['robot_q'][0]]*1000:+.1f},{data.qpos[ids['robot_q'][1]]*1000:+.1f})mm {math.degrees(data.qpos[ids['robot_q'][2]]):+.2f}° | "
                        f"Jaw: {f_fix+f_mov:4.1f} N",
                        fill=(226, 232, 240, 255),
                    )
                    vw.write(cv2.cvtColor(np.array(im), cv2.COLOR_RGB2BGR))
            step_count += 1
        return last_fix, last_mov

    t0 = time.time()
    picked = docked = 0
    mods = {}
    print("\n=== G10 Unconstrained Free-Float (tether_k=0.0) + Physical RW & Cold-Gas AOCS ===")
    for mod in ASSEMBLY_PLAN:
        sname = mod["name"]
        slot_world = data.site_xpos[ids["slot_sites"][mod["slot_idx"]]].copy()
        s_bid = ids["spec_bodies"][sname]
        spec_start = data.xpos[s_bid].copy()
        handle_world = data.site_xpos[ids["spec_handle_sites"][sname]].copy()
        r_pick_vec = handle_world[:2] - ROBOT_HOME_XY
        r_pick_unit = r_pick_vec / np.linalg.norm(r_pick_vec)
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
        q_hp, _ = solve_ik_radial(model, ids, p_high_pre, mod["pitch_pick_deg"], last_est_r, q_ref, JAW_OPEN_Q, scratch=scratch)
        tuck_pan_q = np.array([float(q_hp[0]), -0.35, -0.80, 0.40, -math.pi / 2, JAW_OPEN_Q], dtype=float)
        run_segment(f"{sname}:tuck_pan", sname, None, 10.0, JAW_OPEN_Q, 0.80, max_speed=2.10, q_override=tuck_pan_q)
        run_segment(f"{sname}:open_hover", sname, p_high_pre, mod["pitch_pick_deg"], JAW_OPEN_Q, 1.15, max_speed=1.80, q_override=q_hp)
        run_segment(f"{sname}:pre_grasp", sname, p_pre, mod["pitch_pick_deg"], JAW_OPEN_Q, 0.95, max_speed=1.80, start_xyz=p_high_pre)
        run_segment(f"{sname}:insert_stem", sname, p_pick_clear, mod["pitch_pick_deg"], JAW_OPEN_Q, 1.30, max_speed=1.85, start_xyz=p_pre)
        run_segment(f"{sname}:insert_settle", sname, p_pick_clear, mod["pitch_pick_deg"], JAW_OPEN_Q, 0.45, max_speed=1.40)
        ff, fm = run_segment(f"{sname}:jaw_pinch", sname, p_pick, mod["pitch_pick_deg"], JAW_CLOSE_Q, 0.95, max_speed=0.45, start_xyz=p_pick_clear)
        run_segment(f"{sname}:lift_check", sname, p_lift, mod["pitch_pick_deg"], JAW_CLOSE_Q, 1.35, max_speed=1.70, start_xyz=p_pick)
        run_segment(f"{sname}:lift_settle", sname, p_lift, mod["pitch_pick_deg"], JAW_CLOSE_Q, 0.30, max_speed=1.50)
        lift_mm = float((data.xpos[s_bid][2] - spec_start[2]) * 1000.0)
        p_ok = lift_mm >= 60.0
        picked += int(p_ok)
        run_segment(f"{sname}:lift_high", sname, p_lift_high, mod["pitch_dock_deg"], JAW_CLOSE_Q, 0.85, max_speed=1.50, start_xyz=p_lift)
        run_segment(f"{sname}:high_transit", sname, p_transit, mod["pitch_dock_deg"], JAW_CLOSE_Q, 1.55, max_speed=1.10)
        run_segment(f"{sname}:slot_hover", sname, p_slot_hover, mod["pitch_dock_deg"], JAW_CLOSE_Q, 1.50, max_speed=1.10)
        run_segment(f"{sname}:vertical_insert", sname, p_slot_target_h, mod["pitch_dock_deg"], JAW_CLOSE_Q, 1.35, max_speed=1.40, start_xyz=p_slot_hover)
        run_segment(f"{sname}:jaw_release", sname, p_slot_target_h, mod["pitch_dock_deg"], rel_q, 0.70, max_speed=0.35)
        run_segment(f"{sname}:radial_retract", sname, p_retract, mod["pitch_dock_deg"], rel_q, 0.90, max_speed=1.50, start_xyz=p_slot_target_h)
        run_segment(f"{sname}:retract_high", sname, p_retract_high, mod["pitch_dock_deg"], rel_q, 0.70, max_speed=1.60, start_xyz=p_retract)
        tuck_q = np.array([float(q_ref[0]), -0.35, -0.80, 0.40, -math.pi / 2, rel_q], dtype=float)
        run_segment(f"{sname}:tuck_clear", sname, None, 10.0, rel_q, 0.85, max_speed=1.35, q_override=tuck_q)

        slot_now = data.site_xpos[ids["slot_sites"][mod["slot_idx"]]].copy()
        fp = data.xpos[s_bid].copy()
        xy_err = float(np.linalg.norm(fp[:2] - slot_now[:2]) * 1000.0)
        seat_z = float((fp[2] - slot_now[2]) * 1000.0)
        tilt = body_tilt_deg(data, s_bid)
        yaw = body_yaw_deg(data, s_bid)
        d_ok = p_ok and xy_err <= 12.0 and tilt <= 10.0 and abs(seat_z) <= 8.0
        if d_ok:
            docked += 1
            docked_specs.add(sname)
        print(f"  {sname:12s} | pinch=({ff:4.1f},{fm:4.1f})N dz={lift_mm:+5.1f}mm | dock xy={xy_err:5.2f} z={seat_z:+5.2f} tilt={tilt:4.2f}° ({'OK' if d_ok else 'MISS'})")
        mods[sname] = {"picked_ok": p_ok, "docked_ok": d_ok, "pinch_fixed_n": round(ff, 2), "pinch_moving_n": round(fm, 2), "slot_xy_err_mm": round(xy_err, 2), "seat_z_err_mm": round(seat_z, 2), "upright_tilt_deg": round(tilt, 2), "final_yaw_deg": round(yaw, 2)}

    park_q = np.array([0.0, -0.35, -0.80, 0.40, -math.pi / 2, JAW_OPEN_Q], dtype=float)
    run_segment("all_docked:settle", None, None, 10.0, JAW_OPEN_Q, 0.90, max_speed=1.6, q_override=park_q)
    if record_video and renderer is not None:
        renderer.update_scene(data, camera=cam)
        Image.fromarray(renderer.render()).save(str(RENDER_DIR / "g10_freefloat_aocs_04_all_docked.png"))
        renderer.close()
    if vw is not None:
        vw.release()

    prop_kg = total_impulse_ns / (ISP_COLD_GAS_S * G0)
    air_nl = prop_kg / RHO_AIR_KG_NL
    rep = {
        "gate": "G10",
        "tether_k_nm": 0.0,
        "rw_izz_kgm2": RW_IZZ,
        "rw_tau_max_nm": RW_TAU_MAX_NM,
        "rcs_f_max_n": RCS_F_MAX_N,
        "picked_count": picked,
        "docked_count": docked,
        "rms_tau2_kgcm": round(math.sqrt(tau2_sq / max(1, tau2_n)), 2),
        "peak_tau2_kgcm": round(peak_tau2, 2),
        "peak_rw_tau_nm": round(peak_rw_tau_nm, 4),
        "peak_rw_omega_rad_s": round(peak_rw_omega, 2),
        "peak_rw_momentum_nms": round(peak_rw_omega * RW_IZZ, 4),
        "total_rcs_impulse_ns": round(total_impulse_ns, 2),
        "est_cold_gas_air_nl": round(air_nl, 2),
        "pct_of_0p35l_300bar_tank": round(100.0 * air_nl / 105.0, 2),
        "max_robot_recoil_mm": round(max_recoil_mm, 2),
        "max_robot_yaw_deg": round(max_yaw_deg, 2),
        "max_target_recoil_mm": round(max_target_recoil_mm, 2),
        "max_target_yaw_deg": round(max_target_yaw_deg, 2),
        "min_pad_fz_n": round(min_pad_fz, 2),
        "worst_penetration_mm": round(worst_pen, 2),
        "max_knock_mm": round(max_knock_mm, 2),
        "modules": mods,
        "video_path": str(video_path.relative_to(ROOT)).replace("\\", "/") if record_video else None,
        "wall_time_s": round(time.time() - t0, 1),
    }
    report_path.write_text(json.dumps(rep, indent=2), encoding="utf-8")
    print(f"[G10] Pick={picked}/4 Dock={docked}/4 | RW peak={peak_rw_tau_nm:.3f} Nm ({peak_rw_omega:.1f} rad/s) | RCS Imp={total_impulse_ns:.2f} Ns ({air_nl:.2f} NL = {rep['pct_of_0p35l_300bar_tank']:.1f}% tank) | R={max_recoil_mm:.1f}mm/{max_yaw_deg:.2f}° T={max_target_recoil_mm:.1f}mm | Fz={min_pad_fz:.2f}N")
    return rep


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-video", action="store_true")
    args = ap.parse_args()
    run_g10(record_video=not args.no_video)


if __name__ == "__main__":
    main()
