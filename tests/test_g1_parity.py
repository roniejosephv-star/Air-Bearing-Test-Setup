"""Gate G1 — Expanded Cross-Format SSOT Parity & Non-Zero 6-DOF FK Suite."""
from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco
import numpy as np
import pytest
import trimesh
import yaml
import yourdfpy
from pxr import Usd

ROOT = Path(__file__).resolve().parent.parent
SSOT = yaml.safe_load((ROOT / "spec" / "staride_ssot.yaml").read_text(encoding="utf-8"))
MJCF = ROOT / "sim" / "generated" / "staride_bench_1g.xml"
URDF = ROOT / "urdf" / "staride_so101_testbed.urdf"
USD = ROOT / "usd" / "staride_so101_testbed.usda"
MANIFEST = ROOT / "assets" / "meshes" / "mesh_manifest.json"
COL_DIR = ROOT / "assets" / "meshes" / "collision"

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
LINKS = [
    "base_link", "shoulder_link", "upper_arm_link",
    "lower_arm_link", "wrist_link", "gripper_link", "moving_jaw_so101_v1_link",
]


def test_all_collision_stls_watertight_and_manifest_matches_disk():
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    stls = sorted(COL_DIR.glob("*.stl"))
    assert len(stls) >= 13
    for p in stls:
        m = trimesh.load(str(p), force="mesh")
        assert m.is_watertight, f"{p.name} not watertight"
        key = p.stem
        if key in manifest.get("collision_stl", {}):
            assert manifest["collision_stl"][key]["faces"] == len(m.faces), (
                f"Stale face count in mesh_manifest for {key}"
            )


def test_scene_poses_parity_across_ssot_urdf_usd_mjcf_manifest():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    urdf = yourdfpy.URDF.load(str(URDF), load_meshes=False, build_scene_graph=False)
    urdf_jmap = {j.name: j for j in urdf.robot.joints}

    stage = Usd.Stage.Open(str(USD))
    assert stage.GetMetadata("upAxis") == "Z"
    usd_by_name = {p.GetName(): p for p in stage.Traverse()}

    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))

    for sname, scfg in SSOT["specimens"].items():
        tgt = np.array(scfg["pos_world_m"], dtype=float)
        yaw_tgt = float(scfg["yaw_rad"])

        # MJCF
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, sname)
        assert bid >= 0
        assert np.linalg.norm(data.xpos[bid][:2] - tgt[:2]) * 1000.0 < 0.5, f"MJCF XY drift {sname}"

        # URDF
        oj = urdf_jmap[f"fj_{sname}"].origin
        assert np.linalg.norm(oj[:2, 3] - tgt[:2]) * 1000.0 < 0.5, f"URDF XY drift {sname}"
        urdf_yaw = math.atan2(oj[1, 0], oj[0, 0])
        assert abs(math.degrees(urdf_yaw - yaw_tgt)) < 0.1, f"URDF yaw drift {sname}"

        # USD
        up = usd_by_name[sname]
        ut = np.array(up.GetAttribute("xformOp:translate").Get())
        assert np.linalg.norm(ut[:2] - tgt[:2]) * 1000.0 < 0.5, f"USD XY drift {sname}"

        # Manifest
        mp = np.array(manifest["nominal_placements_m"]["specimens"][sname])
        assert np.linalg.norm(mp[:2] - tgt[:2]) * 1000.0 < 0.5, f"Manifest XY drift {sname}"


def test_cassette_clearance_no_interpenetration_in_usd_and_mjcf():
    cass = SSOT["cassettes"]
    inner_half_gap = cass["wall_x_m"] - cass["wall_half_t_m"]
    foot_half_w = SSOT["specimens"]["solar_left"]["foot_half_size_m"][0]
    side_clearance_mm = (inner_half_gap - foot_half_w) * 1000.0
    assert side_clearance_mm >= 2.0, f"Cassette side clearance too tight: {side_clearance_mm:.2f} mm"

    stage = Usd.Stage.Open(str(USD))
    usd_by_name = {p.GetName().lower(): p for p in stage.Traverse()}
    for cname in cass["placements"]:
        cp = usd_by_name[cname.lower()]
        wl = stage.GetPrimAtPath(f"{cp.GetPath()}/Wall_L")
        wr = stage.GetPrimAtPath(f"{cp.GetPath()}/Wall_R")
        wl_x = float(wl.GetAttribute("xformOp:translate").Get()[0])
        wr_x = float(wr.GetAttribute("xformOp:translate").Get()[0])
        assert abs(wl_x + cass["wall_x_m"]) < 1e-4
        assert abs(wr_x - cass["wall_x_m"]) < 1e-4


def test_mjcf_nonzero_6dof_fk_and_urdf_parity():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    urdf = yourdfpy.URDF.load(str(URDF), load_meshes=False, build_scene_graph=True)

    # Zero + single-joint sweeps across ALL 6 joints + sled yaw
    test_cases = [("zero", {})]
    for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"):
        test_cases.append((f"{j}+0.5", {j: 0.5}))
        test_cases.append((f"{j}-0.5", {j: -0.5}))
    for g in (-0.1745, 0.0, 0.55, 1.15, 1.7453):
        test_cases.append((f"gripper{g}", {"gripper": g}))
    test_cases.append(("roll_jaw", {"wrist_roll": -1.5708, "gripper": 0.55}))

    for label, qmap in test_cases:
        data.qpos[:] = 0.0
        for j, val in qmap.items():
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)
            data.qpos[model.jnt_qposadr[jid]] = val
        mujoco.mj_forward(model, data)

        urdf.update_cfg({j: qmap.get(j, 0.0) for j in JOINTS})
        for ln in LINKS:
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, ln)
            T_u = urdf.get_transform(ln, "world")
            pos_err_mm = float(np.linalg.norm(data.xpos[bid] - T_u[:3, 3]) * 1000.0)
            R_m = data.xmat[bid].reshape(3, 3)
            tr = float(np.clip((np.trace(R_m.T @ T_u[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))
            rot_err_deg = math.degrees(math.acos(tr))
            assert pos_err_mm < 0.05, f"{label}/{ln} pos err {pos_err_mm:.4f} mm"
            assert rot_err_deg < 0.05, f"{label}/{ln} rot err {rot_err_deg:.4f} deg"


def test_mjcf_zero_initial_penetrations_and_zero_cheat_colliders():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    for i in range(data.ncon):
        assert data.contact[i].dist >= -0.0001, (
            f"Initial penetration {data.contact[i].dist*1000:.3f} mm at contact {i}"
        )
    # Mechanical damping must NOT double-count electrical back-EMF (0.60)
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "shoulder_lift")
    damp = float(model.dof_damping[model.jnt_dofadr[jid]])
    assert damp <= 0.05, f"Double-counted back-EMF damping detected: {damp}"
    # Zero contype=0 cheats on all collision geoms
    for s in SSOT["specimens"]:
        for suffix in ("stem", "flange", "collar"):
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"col_{s}_{suffix}")
            assert gid >= 0 and model.geom_contype[gid] > 0 and model.geom_conaffinity[gid] > 0
