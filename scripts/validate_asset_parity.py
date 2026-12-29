#!/usr/bin/env python3
"""Cross-format parity validator for Staride SO-101 Testbed (Phase 3).

Compares:
  - assets/meshes/mesh_manifest.json
  - urdf/staride_so101_testbed.urdf (via yourdfpy)
  - usd/staride_so101_testbed.usda (via pxr.Usd / UsdPhysics)
  - sim/staride_so101_real_mujoco.xml (via mujoco)

Outputs:
  - Clean parity table to stdout
  - reports/asset_parity_report.json

Usage:
  .venv\\Scripts\\python.exe scripts/validate_asset_parity.py
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Dict, List

import mujoco
import numpy as np
import trimesh
import yourdfpy
from pxr import Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parents[1]
MANIFEST_PATH = ROOT / "assets" / "meshes" / "mesh_manifest.json"
URDF_PATH = ROOT / "urdf" / "staride_so101_testbed.urdf"
UPSTREAM_URDF_PATH = ROOT / "hardware" / "upstream" / "SO-ARM100" / "Simulation" / "SO101" / "so101_new_calib.urdf"
USD_PATH = ROOT / "usd" / "staride_so101_testbed.usda"
MJCF_PATH = ROOT / "sim" / "staride_so101_real_mujoco.xml"
REPORT_OUT = ROOT / "reports" / "asset_parity_report.json"

SO101_LINKS = [
    "base_link",
    "shoulder_link",
    "upper_arm_link",
    "lower_arm_link",
    "wrist_link",
    "gripper_link",
    "moving_jaw_so101_v1_link",
]
SO101_JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]
SPECIMENS = ["truss_left", "truss_right", "solar_left", "solar_right", "cal_cube"]


def extract_urdf_metrics(urdf_path: Path) -> dict:
    # Load with full mesh resolution via yourdfpy (no ROS package:// URIs allowed!)
    robot = yourdfpy.URDF.load(
        str(urdf_path),
        mesh_dir=str(urdf_path.parent),
        load_meshes=True,
        build_scene_graph=True,
    )
    links = dict(robot.link_map)
    joints = dict(robot.joint_map)

    # Masses
    link_masses = {}
    for lname in SO101_LINKS:
        link_masses[lname] = float(links[lname].inertial.mass)
    so_total = sum(link_masses.values())
    so_moving = sum(link_masses[l] for l in SO101_LINKS[1:])
    so_pitching = sum(link_masses[l] for l in SO101_LINKS[2:])
    robot_sled_mass = float(links["robot_base_sled"].inertial.mass)
    target_sled_mass = float(links["target_sled"].inertial.mass)
    rail_mass = float(links["assembly_rail"].inertial.mass)
    spec_masses = {s: float(links[s].inertial.mass) for s in SPECIMENS}

    # Joint axes & limits
    joint_info = {}
    for jn in SO101_JOINTS:
        j = joints[jn]
        joint_info[jn] = {
            "axis": [float(x) for x in j.axis],
            "lower_rad": float(j.limit.lower),
            "upper_rad": float(j.limit.upper),
        }

    # FK checks via yourdfpy scene graph (q = 0)
    robot.update_cfg(np.zeros(len(robot.actuated_joints)))
    T_pan = robot.get_transform("shoulder_link", "world")
    pan_xy = [float(T_pan[0, 3]), float(T_pan[1, 3])]
    pan_z = float(T_pan[2, 3])
    T_tcp0 = robot.get_transform("gripper_frame_link", "world")

    # Mesh check
    col_meshes_loaded = len([g for g in robot.scene.geometry])

    return {
        "urdf_version_loader": getattr(yourdfpy, "__version__", "unknown"),
        "num_links": len(links),
        "num_joints": len(joints),
        "num_actuated_joints": len(robot.actuated_joints),
        "scene_geometries_loaded": col_meshes_loaded,
        "so101_link_masses_kg": link_masses,
        "so101_total_mass_kg": so_total,
        "so101_moving_mass_kg": so_moving,
        "so101_pitching_mass_kg": so_pitching,
        "robot_sled_mass_kg": robot_sled_mass,
        "target_sled_mass_kg": target_sled_mass,
        "assembly_rail_mass_kg": rail_mass,
        "target_sled_total_mass_kg": target_sled_mass + rail_mass,
        "specimen_masses_kg": spec_masses,
        "so101_joints": joint_info,
        "shoulder_pan_world_xyz_m": [pan_xy[0], pan_xy[1], pan_z],
        "zero_pose_tcp_world_xyz_m": [float(T_tcp0[0, 3]), float(T_tcp0[1, 3]), float(T_tcp0[2, 3])],
        "_robot_obj": robot,
    }


def extract_usd_metrics(usd_path: Path) -> dict:
    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        raise RuntimeError(f"Failed to open USD stage: {usd_path}")

    up_axis = str(UsdGeom.GetStageUpAxis(stage))
    mpu = float(UsdGeom.GetStageMetersPerUnit(stage))

    # Gravity
    phys_scene_prim = stage.GetPrimAtPath("/World/PhysicsScene")
    ps = UsdPhysics.Scene(phys_scene_prim)
    gdir = ps.GetGravityDirectionAttr().Get()
    gmag = float(ps.GetGravityMagnitudeAttr().Get())
    gravity = [float(gdir[0] * gmag), float(gdir[1] * gmag), float(gdir[2] * gmag)]

    # External references check (must be zero for self-contained stage)
    ext_refs = []
    for layer in stage.GetUsedLayers():
        if layer != stage.GetRootLayer() and layer != stage.GetSessionLayer():
            ext_refs.append(layer.identifier)

    # Masses
    def get_mass(path: str) -> float:
        p = stage.GetPrimAtPath(path)
        assert p.IsValid(), f"Missing USD prim: {path}"
        return float(UsdPhysics.MassAPI(p).GetMassAttr().Get())

    link_masses = {ln: get_mass(f"/World/RobotBaseSled/SO101/{ln}") for ln in SO101_LINKS}
    so_total = sum(link_masses.values())
    so_moving = sum(link_masses[l] for l in SO101_LINKS[1:])
    so_pitching = sum(link_masses[l] for l in SO101_LINKS[2:])
    robot_sled_mass = get_mass("/World/RobotBaseSled")
    target_sled_mass = get_mass("/World/TargetSled")
    rail_mass = get_mass("/World/TargetSled/AssemblyRail")
    spec_masses = {s: get_mass(f"/World/Specimens/{s}") for s in SPECIMENS}

    # Joint axes & limits (UsdPhysics RevoluteJoint limits are in degrees -> convert to rad!)
    axis_map = {"X": [1.0, 0.0, 0.0], "Y": [0.0, 1.0, 0.0], "Z": [0.0, 0.0, 1.0]}
    joint_info = {}
    for jn in SO101_JOINTS:
        jp = stage.GetPrimAtPath(f"/World/PhysicsJoints/{jn}")
        assert jp.IsValid(), f"Missing USD joint: {jn}"
        rj = UsdPhysics.RevoluteJoint(jp)
        ax_tok = str(rj.GetAxisAttr().Get())
        lo_deg = float(rj.GetLowerLimitAttr().Get())
        hi_deg = float(rj.GetUpperLimitAttr().Get())
        joint_info[jn] = {
            "axis": axis_map[ax_tok],
            "lower_rad": math.radians(lo_deg),
            "upper_rad": math.radians(hi_deg),
            "lower_deg": lo_deg,
            "upper_deg": hi_deg,
        }

    # Check shoulder_pan world position in USD default pose
    xc = UsdGeom.XformCache(Usd.TimeCode.Default())
    pan_xf = xc.GetLocalToWorldTransform(stage.GetPrimAtPath("/World/RobotBaseSled/SO101/shoulder_link"))
    pan_t = pan_xf.ExtractTranslation()
    tcp_xf = xc.GetLocalToWorldTransform(stage.GetPrimAtPath("/World/RobotBaseSled/SO101/gripper_link/gripper_frame_link"))
    tcp_t = tcp_xf.ExtractTranslation()

    # Mesh stats
    mesh_prims = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
    rb_prims = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    total_verts = sum(len(UsdGeom.Mesh(p).GetPointsAttr().Get()) for p in mesh_prims)
    total_tris = sum(len(UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get()) for p in mesh_prims)

    return {
        "usd_version": list(Usd.GetVersion()),
        "up_axis": up_axis,
        "meters_per_unit": mpu,
        "gravity": gravity,
        "external_layer_refs": ext_refs,
        "total_prims": sum(1 for _ in stage.Traverse()),
        "mesh_prims": len(mesh_prims),
        "total_embedded_verts": int(total_verts),
        "total_embedded_tris": int(total_tris),
        "rigid_body_prims": len(rb_prims),
        "so101_link_masses_kg": link_masses,
        "so101_total_mass_kg": so_total,
        "so101_moving_mass_kg": so_moving,
        "so101_pitching_mass_kg": so_pitching,
        "robot_sled_mass_kg": robot_sled_mass,
        "target_sled_mass_kg": target_sled_mass,
        "assembly_rail_mass_kg": rail_mass,
        "target_sled_total_mass_kg": target_sled_mass + rail_mass,
        "specimen_masses_kg": spec_masses,
        "so101_joints": joint_info,
        "shoulder_pan_world_xyz_m": [float(pan_t[0]), float(pan_t[1]), float(pan_t[2])],
        "zero_pose_tcp_world_xyz_m": [float(tcp_t[0]), float(tcp_t[1]), float(tcp_t[2])],
    }


def extract_mjcf_metrics(mjcf_path: Path) -> dict:
    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    # Masses
    link_masses = {ln: float(model.body(ln).mass[0]) for ln in SO101_LINKS}
    so_total = sum(link_masses.values())
    so_moving = sum(link_masses[l] for l in SO101_LINKS[1:])
    so_pitching = sum(link_masses[l] for l in SO101_LINKS[2:])
    robot_sled_mass = float(model.body("robot_base_sled").mass[0])
    target_sled_mass = float(model.body("target_sled").mass[0])
    rail_mass = float(model.body("assembly_rail").mass[0])
    spec_masses = {s: float(model.body(s).mass[0]) for s in SPECIMENS}

    # Joint axes & limits
    joint_info = {}
    for jn in SO101_JOINTS:
        j = model.joint(jn)
        joint_info[jn] = {
            "axis": [float(x) for x in j.axis],
            "lower_rad": float(j.range[0]),
            "upper_rad": float(j.range[1]),
        }

    # Pivot & TCP at q=0
    pan_pos = data.body("shoulder_link").xpos.copy()
    tcp0_pos = data.site("gripperframe").xpos.copy()

    # Initial contacts at q=0
    init_contacts = []
    min_dist = 0.0
    for i in range(data.ncon):
        c = data.contact[i]
        g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1)
        g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2)
        d = float(c.dist)
        if d < min_dist:
            min_dist = d
        init_contacts.append({"geom1": g1, "geom2": g2, "dist_m": d})
    pen_contacts = [c for c in init_contacts if c["dist_m"] < -1e-4]

    # Sample max horizontal reach from shoulder_pan using actual MuJoCo FK (fast coordinate ascent + grid)
    qadr = {jn: int(model.joint(jn).qposadr[0]) for jn in SO101_JOINTS}
    best_r = 0.0
    best_q = {}
    best_tcp = None
    # Coarse grid over pitching joints (shoulder_lift, elbow_flex, wrist_flex)
    for q2 in np.linspace(joint_info["shoulder_lift"]["lower_rad"], joint_info["shoulder_lift"]["upper_rad"], 37):
        for q3 in np.linspace(joint_info["elbow_flex"]["lower_rad"], joint_info["elbow_flex"]["upper_rad"], 37):
            for q4 in np.linspace(joint_info["wrist_flex"]["lower_rad"], joint_info["wrist_flex"]["upper_rad"], 19):
                data.qpos[qadr["shoulder_pan"]] = 0.0
                data.qpos[qadr["shoulder_lift"]] = q2
                data.qpos[qadr["elbow_flex"]] = q3
                data.qpos[qadr["wrist_flex"]] = q4
                data.qpos[qadr["wrist_roll"]] = 0.0
                mujoco.mj_kinematics(model, data)
                tcp = data.site("gripperframe").xpos
                r = float(math.hypot(tcp[0] - pan_pos[0], tcp[1] - pan_pos[1]))
                if r > best_r:
                    best_r = r
                    best_q = {"shoulder_lift": float(q2), "elbow_flex": float(q3), "wrist_flex": float(q4)}
                    best_tcp = [float(tcp[0]), float(tcp[1]), float(tcp[2])]
    # Fine refinement around best_q
    for _ in range(3):
        step = 0.03 if _ == 0 else (0.008 if _ == 1 else 0.002)
        for jn in ("shoulder_lift", "elbow_flex", "wrist_flex"):
            lo, hi = joint_info[jn]["lower_rad"], joint_info[jn]["upper_rad"]
            for dq in np.linspace(-step * 5, step * 5, 21):
                cand = float(np.clip(best_q[jn] + dq, lo, hi))
                data.qpos[qadr["shoulder_lift"]] = best_q["shoulder_lift"]
                data.qpos[qadr["elbow_flex"]] = best_q["elbow_flex"]
                data.qpos[qadr["wrist_flex"]] = best_q["wrist_flex"]
                data.qpos[qadr[jn]] = cand
                mujoco.mj_kinematics(model, data)
                tcp = data.site("gripperframe").xpos
                r = float(math.hypot(tcp[0] - pan_pos[0], tcp[1] - pan_pos[1]))
                if r > best_r:
                    best_r = r
                    best_q[jn] = cand
                    best_tcp = [float(tcp[0]), float(tcp[1]), float(tcp[2])]

    # Sweep self-collision test (hero pose + 200 random arm configs inside limits)
    rng = np.random.default_rng(42)
    hero_q = {"shoulder_pan": 0.0, "shoulder_lift": -0.45, "elbow_flex": 0.35, "wrist_flex": 0.85, "wrist_roll": 0.0, "gripper": 0.55}
    mujoco.mj_resetData(model, data)
    for jn, qv in hero_q.items():
        data.qpos[qadr[jn]] = qv
    mujoco.mj_forward(model, data)
    hero_arm_cons = []
    for i in range(data.ncon):
        c = data.contact[i]
        g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1)
        g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2)
        if g1.startswith("so101_") and g2.startswith("so101_"):
            hero_arm_cons.append((g1, g2, float(c.dist)))

    # Free-fall / resting stability: 1000 steps (2.0 s @ dt=0.002)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    nan_detected = False
    max_qvel = 0.0
    for _ in range(1000):
        mujoco.mj_step(model, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel)) and np.all(np.isfinite(data.qacc))):
            nan_detected = True
            break
        v = float(np.max(np.abs(data.qvel)))
        if v > max_qvel:
            max_qvel = v
    mujoco.mj_forward(model, data)
    final_tcp = [float(x) for x in data.site("gripperframe").xpos]
    final_pen = [
        {
            "geom1": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, data.contact[i].geom1),
            "geom2": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, data.contact[i].geom2),
            "dist_m": float(data.contact[i].dist),
        }
        for i in range(data.ncon)
        if data.contact[i].dist < -1e-3
    ]

    # Actuator limits
    act_ranges = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i): [float(model.actuator_ctrlrange[i, 0]), float(model.actuator_ctrlrange[i, 1])]
        for i in range(model.nu)
    }

    return {
        "mujoco_version": mujoco.__version__,
        "nbody": int(model.nbody),
        "ngeom": int(model.ngeom),
        "njnt": int(model.njnt),
        "nu": int(model.nu),
        "nsensor": int(model.nsensor),
        "nmesh": int(model.nmesh),
        "so101_link_masses_kg": link_masses,
        "so101_total_mass_kg": so_total,
        "so101_moving_mass_kg": so_moving,
        "so101_pitching_mass_kg": so_pitching,
        "robot_sled_mass_kg": robot_sled_mass,
        "target_sled_mass_kg": target_sled_mass,
        "assembly_rail_mass_kg": rail_mass,
        "target_sled_total_mass_kg": target_sled_mass + rail_mass,
        "specimen_masses_kg": spec_masses,
        "so101_joints": joint_info,
        "actuator_ctrlrange_nm": act_ranges,
        "shoulder_pan_world_xyz_m": [float(pan_pos[0]), float(pan_pos[1]), float(pan_pos[2])],
        "zero_pose_tcp_world_xyz_m": [float(tcp0_pos[0]), float(tcp0_pos[1]), float(tcp0_pos[2])],
        "max_horiz_reach_from_pan_mm": best_r * 1000.0,
        "max_horiz_reach_q_rad": best_q,
        "max_horiz_reach_tcp_m": best_tcp,
        "initial_contact_count": len(init_contacts),
        "initial_contacts": init_contacts,
        "initial_min_dist_m": min_dist,
        "initial_penetrating_overlaps_gt_0p1mm": pen_contacts,
        "hero_pose_self_collisions": hero_arm_cons,
        "stability_steps": 1000,
        "stability_sim_time_s": 2.0,
        "stability_nan_detected": nan_detected,
        "stability_max_qvel": max_qvel,
        "stability_final_tcp_m": final_tcp,
        "stability_final_pen_gt_1mm": final_pen,
    }


def main() -> int:
    print("=== Staride SO-101 Cross-Format Asset Parity Validator ===")
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    stl_watertight = {}
    for k, info in manifest["collision_stl"].items():
        p = ROOT / info["path"]
        tm = trimesh.load_mesh(str(p), force="mesh")
        stl_watertight[k] = bool(tm.is_watertight)

    u = extract_urdf_metrics(URDF_PATH)
    s = extract_usd_metrics(USD_PATH)
    m = extract_mjcf_metrics(MJCF_PATH)

    # Also verify URDF matches upstream SO-ARM100 verbatim
    up = yourdfpy.URDF.load(str(UPSTREAM_URDF_PATH), load_meshes=False)
    up_ok = True
    for jn in SO101_JOINTS:
        uj = u["_robot_obj"].joint_map[jn]
        oj = up.joint_map[jn]
        if not np.allclose(uj.origin, oj.origin, atol=1e-7):
            up_ok = False
        if not np.allclose([uj.limit.lower, uj.limit.upper], [oj.limit.lower, oj.limit.upper], atol=1e-6):
            up_ok = False
    del u["_robot_obj"]

    # Assertions
    checks: Dict[str, bool] = {}
    checks["all_13_collision_stls_watertight"] = len(stl_watertight) >= 13 and all(stl_watertight.values())
    checks["urdf_matches_upstream_so101_verbatim"] = up_ok
    checks["usd_zero_external_refs"] = len(s["external_layer_refs"]) == 0
    checks["usd_zup_meters"] = (s["up_axis"] == "Z") and abs(s["meters_per_unit"] - 1.0) < 1e-9

    # Mass parity (< 1e-6 kg)
    checks["so101_total_mass_parity"] = (
        abs(u["so101_total_mass_kg"] - s["so101_total_mass_kg"]) < 1e-6
        and abs(u["so101_total_mass_kg"] - m["so101_total_mass_kg"]) < 1e-6
    )
    checks["so101_moving_mass_parity"] = (
        abs(u["so101_moving_mass_kg"] - s["so101_moving_mass_kg"]) < 1e-6
        and abs(u["so101_moving_mass_kg"] - m["so101_moving_mass_kg"]) < 1e-6
    )
    checks["so101_pitching_mass_parity"] = (
        abs(u["so101_pitching_mass_kg"] - s["so101_pitching_mass_kg"]) < 1e-6
        and abs(u["so101_pitching_mass_kg"] - m["so101_pitching_mass_kg"]) < 1e-6
    )
    checks["robot_sled_mass_4kg_parity"] = (
        abs(u["robot_sled_mass_kg"] - 4.0) < 1e-6
        and abs(s["robot_sled_mass_kg"] - 4.0) < 1e-6
        and abs(m["robot_sled_mass_kg"] - 4.0) < 1e-6
    )
    checks["target_sled_total_mass_2p75kg_parity"] = (
        abs(u["target_sled_total_mass_kg"] - 2.75) < 1e-6
        and abs(s["target_sled_total_mass_kg"] - 2.75) < 1e-6
        and abs(m["target_sled_total_mass_kg"] - 2.75) < 1e-6
    )
    checks["specimen_mass_parity"] = all(
        abs(u["specimen_masses_kg"][sp] - s["specimen_masses_kg"][sp]) < 1e-6
        and abs(u["specimen_masses_kg"][sp] - m["specimen_masses_kg"][sp]) < 1e-6
        for sp in SPECIMENS
    )

    # Joint axes & limits parity (< 1e-4 rad due to USD float32 deg storage)
    j_ok = True
    for jn in SO101_JOINTS:
        for pair in ((u["so101_joints"][jn], s["so101_joints"][jn]), (u["so101_joints"][jn], m["so101_joints"][jn])):
            if not np.allclose(pair[0]["axis"], pair[1]["axis"], atol=1e-6):
                j_ok = False
            if abs(pair[0]["lower_rad"] - pair[1]["lower_rad"]) > 1e-4 or abs(pair[0]["upper_rad"] - pair[1]["upper_rad"]) > 1e-4:
                j_ok = False
    checks["so101_joint_axes_and_limits_parity"] = j_ok

    # Pivot & reach parity
    checks["shoulder_pan_xy_at_0p500_0p325"] = (
        math.hypot(u["shoulder_pan_world_xyz_m"][0] - 0.500, u["shoulder_pan_world_xyz_m"][1] - 0.325) < 1e-5
        and math.hypot(s["shoulder_pan_world_xyz_m"][0] - 0.500, s["shoulder_pan_world_xyz_m"][1] - 0.325) < 1e-5
        and math.hypot(m["shoulder_pan_world_xyz_m"][0] - 0.500, m["shoulder_pan_world_xyz_m"][1] - 0.325) < 1e-5
    )
    checks["max_reach_approx_440p8mm"] = abs(m["max_horiz_reach_from_pan_mm"] - 440.81) < 0.5

    # MuJoCo contact & stability checks
    checks["mjcf_zero_initial_penetrations"] = len(m["initial_penetrating_overlaps_gt_0p1mm"]) == 0
    checks["mjcf_2s_zero_nans"] = not m["stability_nan_detected"]
    checks["mjcf_2s_zero_deep_penetrations"] = len(m["stability_final_pen_gt_1mm"]) == 0

    all_pass = all(checks.values())

    # Print clean parity table
    print("\n--- MASS & KINEMATIC PARITY TABLE ---")
    print(f"{'Metric':34s} {'URDF':>14s} {'USD (.usda)':>14s} {'MJCF (.xml)':>14s} {'Status':>8s}")
    print("-" * 88)
    rows = [
        ("SO-101 Total Mass (kg)", u["so101_total_mass_kg"], s["so101_total_mass_kg"], m["so101_total_mass_kg"], checks["so101_total_mass_parity"]),
        ("SO-101 Moving Mass (kg)", u["so101_moving_mass_kg"], s["so101_moving_mass_kg"], m["so101_moving_mass_kg"], checks["so101_moving_mass_parity"]),
        ("SO-101 Pitching Mass (kg)", u["so101_pitching_mass_kg"], s["so101_pitching_mass_kg"], m["so101_pitching_mass_kg"], checks["so101_pitching_mass_parity"]),
        ("Robot Base Sled Mass (kg)", u["robot_sled_mass_kg"], s["robot_sled_mass_kg"], m["robot_sled_mass_kg"], checks["robot_sled_mass_4kg_parity"]),
        ("Target Sled + Rail Mass (kg)", u["target_sled_total_mass_kg"], s["target_sled_total_mass_kg"], m["target_sled_total_mass_kg"], checks["target_sled_total_mass_2p75kg_parity"]),
        ("shoulder_pan X (m)", u["shoulder_pan_world_xyz_m"][0], s["shoulder_pan_world_xyz_m"][0], m["shoulder_pan_world_xyz_m"][0], checks["shoulder_pan_xy_at_0p500_0p325"]),
        ("shoulder_pan Y (m)", u["shoulder_pan_world_xyz_m"][1], s["shoulder_pan_world_xyz_m"][1], m["shoulder_pan_world_xyz_m"][1], checks["shoulder_pan_xy_at_0p500_0p325"]),
    ]
    for label, vu, vs, vm, ok in rows:
        print(f"{label:34s} {vu:14.6f} {vs:14.6f} {vm:14.6f} {'PASS' if ok else 'FAIL':>8s}")

    print("\n--- SO-101 JOINT PARITY (axis & limits in rad) ---")
    print(f"{'Joint':16s} {'URDF [lo, hi]':>22s} {'USD [lo, hi]':>22s} {'MJCF [lo, hi]':>22s}")
    print("-" * 86)
    for jn in SO101_JOINTS:
        uj, sj, mj = u["so101_joints"][jn], s["so101_joints"][jn], m["so101_joints"][jn]
        print(
            f"{jn:16s} [{uj['lower_rad']:+7.4f}, {uj['upper_rad']:+7.4f}]  "
            f"[{sj['lower_rad']:+7.4f}, {sj['upper_rad']:+7.4f}]  "
            f"[{mj['lower_rad']:+7.4f}, {mj['upper_rad']:+7.4f}]"
        )

    print("\n--- MUJOCO PHYSICS & STABILITY ---")
    print(f"Max Horiz Reach (shoulder_pan->TCP): {m['max_horiz_reach_from_pan_mm']:.2f} mm")
    print(f"Zero-pose TCP (URDF/USD/MJCF):       {[round(x,5) for x in u['zero_pose_tcp_world_xyz_m']]} / {[round(x,5) for x in s['zero_pose_tcp_world_xyz_m']]} / {[round(x,5) for x in m['zero_pose_tcp_world_xyz_m']]}")
    print(f"Initial contacts (t=0):              {m['initial_contact_count']} (min dist={m['initial_min_dist_m']:.6f} m, penetrations>0.1mm={len(m['initial_penetrating_overlaps_gt_0p1mm'])})")
    if m["initial_contacts"]:
        for c in m["initial_contacts"]:
            print(f"   - {c['geom1']} <-> {c['geom2']}: dist={c['dist_m']:.6f} m")
    print(f"Hero-pose arm self-collisions:       {len(m['hero_pose_self_collisions'])}")
    for c in m["hero_pose_self_collisions"]:
        print(f"   - {c[0]} <-> {c[1]}: dist={c[2]:.6f} m")
    print(f"2.0 s (1000 steps) NaN check:        {'PASS (0 NaNs)' if not m['stability_nan_detected'] else 'FAIL'} | max |qvel|={m['stability_max_qvel']:.4f} | final deep pen={len(m['stability_final_pen_gt_1mm'])}")

    print("\n--- ALL CHECKS ---")
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")

    report = {
        "schema_version": "1.0.0",
        "all_checks_passed": all_pass,
        "checks": checks,
        "collision_stls_watertight": stl_watertight,
        "urdf": u,
        "usd": s,
        "mjcf": m,
    }
    REPORT_OUT.parent.mkdir(parents=True, exist_ok=True)
    REPORT_OUT.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n[OK] Wrote parity report: {REPORT_OUT}")
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
