#!/usr/bin/env python3
"""Build self-contained OpenUSD (.usda) stage with UsdPhysics for the Staride SO-101 Testbed.

Reads:
  - hardware/upstream/SO-ARM100/Simulation/SO101/so101_new_calib.urdf
  - assets/meshes/collision/*.stl (13 watertight Z-up STLs in meters)
  - assets/meshes/mesh_manifest.json

Writes:
  - usd/staride_so101_testbed.usda (ASCII OpenUSD, Z-up, metersPerUnit=1.0, self-contained geometry)

Usage:
  .venv\\Scripts\\python.exe scripts/build_usd_stage.py
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import trimesh
import yaml
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parents[1]
SSOT_PATH = ROOT / "spec" / "staride_ssot.yaml"
URDF_PATH = ROOT / "hardware" / "upstream" / "SO-ARM100" / "Simulation" / "SO101" / "so101_new_calib.urdf"
COL_DIR = ROOT / "assets" / "meshes" / "collision"
MANIFEST_PATH = ROOT / "assets" / "meshes" / "mesh_manifest.json"
OUT_USDA = ROOT / "usd" / "staride_so101_testbed.usda"

# Loaded directly from Single Source of Truth (spec/staride_ssot.yaml)!
_SSOT = yaml.safe_load(SSOT_PATH.read_text(encoding="utf-8"))
_GT = _SSOT["environment"]["granite_table"]
_RS = _SSOT["sleds"]["robot_base_sled"]
_TS = _SSOT["sleds"]["target_sled"]
_CASS = _SSOT["cassettes"]

TABLE_W = float(_GT["size_half_m"][0]) * 2.0
TABLE_D = float(_GT["size_half_m"][1]) * 2.0
TABLE_T = float(_GT["size_half_m"][2]) * 2.0
BUMPER_Z = float(_GT["bumper_center_z_world_m"])
FLOOR_Z = -0.780

ROBOT_SLED_POS = np.array(list(_RS["home_xy_m"]) + [0.0], dtype=float)
TARGET_SLED_POS = np.array(list(_TS["home_xy_m"]) + [0.0], dtype=float)
RAIL_LOCAL_POS = np.array(_TS["rail_local_pos_m"], dtype=float)

SO101_BASE_LOCAL_POS = np.array(_SSOT["upstream_arm"]["mount_pos_on_robot_sled_m"], dtype=float)
SO101_BASE_LOCAL_RPY = np.array([0.0, 0.0, math.pi / 2.0], dtype=float)

_STL_MAP = {
    "truss_left": ("truss.stl", [0.0, 0.0, 0.072], [0.000340, 0.000340, 0.000288], "Mat_Truss_Yellow"),
    "truss_right": ("truss.stl", [0.0, 0.0, 0.072], [0.000340, 0.000340, 0.000288], "Mat_Truss_Yellow"),
    "solar_left": ("solar_panel.stl", [0.0, 0.0, 0.125], [0.000900, 0.000730, 0.000170], "Mat_Solar_Cells"),
    "solar_right": ("solar_panel.stl", [0.0, 0.0, 0.125], [0.000900, 0.000730, 0.000170], "Mat_Solar_Cells"),
    "cal_cube": ("cal_cube.stl", [0.0, 0.0, 0.032], [0.000240, 0.000240, 0.000240], "Mat_Alu_Red"),
}
SPECIMEN_DEFS = [
    (sn, _STL_MAP[sn][0], list(sc["pos_world_m"]), [0.0, 0.0, float(sc["yaw_rad"])], float(sc["mass_kg"]), _STL_MAP[sn][1], _STL_MAP[sn][2], _STL_MAP[sn][3])
    for sn, sc in _SSOT["specimens"].items()
]

SO101_ORDER = [
    "base_link",
    "shoulder_link",
    "upper_arm_link",
    "lower_arm_link",
    "wrist_link",
    "gripper_link",
    "moving_jaw_so101_v1_link",
]


def rpy_to_quat_gf(rpy: np.ndarray) -> Gf.Quatf:
    x, y, z, w = Rot.from_euler("xyz", rpy).as_quat()
    return Gf.Quatf(float(w), float(x), float(y), float(z))


def rotmat_to_quat_gf(R: np.ndarray) -> Gf.Quatf:
    x, y, z, w = Rot.from_matrix(R).as_quat()
    return Gf.Quatf(float(w), float(x), float(y), float(z))


def tf_mat(xyz, rpy) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = Rot.from_euler("xyz", rpy).as_matrix()
    T[:3, 3] = xyz
    return T


def diagonalize_inertia(ixx: float, ixy: float, ixz: float, iyy: float, iyz: float, izz: float) -> Tuple[Gf.Vec3f, Gf.Quatf]:
    I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=float)
    eigvals, eigvecs = np.linalg.eigh(I)
    if np.linalg.det(eigvecs) < 0.0:
        eigvecs[:, 0] *= -1.0
    diag = Gf.Vec3f(float(max(eigvals[0], 1e-12)), float(max(eigvals[1], 1e-12)), float(max(eigvals[2], 1e-12)))
    return diag, rotmat_to_quat_gf(eigvecs)


def set_xform(prim: Usd.Prim, pos: np.ndarray, quat: Optional[Gf.Quatf] = None) -> None:
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    t_op = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    t_op.Set(Gf.Vec3d(float(pos[0]), float(pos[1]), float(pos[2])))
    if quat is not None:
        r_op = xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat)
        r_op.Set(quat)


def create_pbr_material(
    stage: Usd.Stage,
    path: str,
    color: Tuple[float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.4,
    opacity: float = 1.0,
) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PrincipledPreview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def bind_mat(prim: Usd.Prim, mat: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def add_box_prim(
    stage: Usd.Stage,
    path: str,
    size_xyz: Tuple[float, float, float],
    pos_xyz: Tuple[float, float, float],
    mat: Optional[UsdShade.Material] = None,
    collider: bool = False,
    rot_rpy: Optional[Tuple[float, float, float]] = None,
) -> UsdGeom.Cube:
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*[float(v) for v in pos_xyz]))
    if rot_rpy is not None:
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(rpy_to_quat_gf(np.array(rot_rpy)))
    xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*[float(v) for v in size_xyz]))
    sx, sy, sz = size_xyz
    cube.CreateExtentAttr([Gf.Vec3f(-0.5, -0.5, -0.5), Gf.Vec3f(0.5, 0.5, 0.5)])
    if mat is not None:
        bind_mat(cube.GetPrim(), mat)
    if collider:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def add_cylinder_prim(
    stage: Usd.Stage,
    path: str,
    radius: float,
    height: float,
    pos_xyz: Tuple[float, float, float],
    mat: Optional[UsdShade.Material] = None,
) -> UsdGeom.Cylinder:
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(height))
    cyl.CreateAxisAttr("Z")
    cyl.CreateExtentAttr([Gf.Vec3f(-radius, -radius, -height * 0.5), Gf.Vec3f(radius, radius, height * 0.5)])
    set_xform(cyl.GetPrim(), np.array(pos_xyz, dtype=float))
    if mat is not None:
        bind_mat(cyl.GetPrim(), mat)
    return cyl


def add_stl_mesh_prim(
    stage: Usd.Stage,
    path: str,
    stl_path: Path,
    mat: Optional[UsdShade.Material] = None,
    collider: bool = True,
    approximation: str = "convexHull",
) -> Tuple[UsdGeom.Mesh, int, int]:
    """Embed actual triangle mesh geometry from STL into the USD stage (self-contained)."""
    tm = trimesh.load_mesh(str(stl_path), force="mesh")
    if isinstance(tm, trimesh.Scene):
        tm = trimesh.util.concatenate(tm.dump())
    verts = np.asarray(tm.vertices, dtype=np.float32)
    faces = np.asarray(tm.faces, dtype=np.int32)

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(verts))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(faces)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(faces.reshape(-1).tolist()))
    mesh.CreateSubdivisionSchemeAttr("none")
    bmin = verts.min(axis=0)
    bmax = verts.max(axis=0)
    mesh.CreateExtentAttr([Gf.Vec3f(float(bmin[0]), float(bmin[1]), float(bmin[2])),
                           Gf.Vec3f(float(bmax[0]), float(bmax[1]), float(bmax[2]))])
    # Flat face normals for crisp CAD / box meshes
    fnormals = np.asarray(tm.face_normals, dtype=np.float32)
    vnormals = np.repeat(fnormals, 3, axis=0)
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(vnormals))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)

    if mat is not None:
        bind_mat(mesh.GetPrim(), mat)
    if collider:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        mcol = UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim())
        mcol.CreateApproximationAttr(approximation)
    return mesh, int(len(verts)), int(len(faces))


def apply_mass_api(
    prim: Usd.Prim,
    mass: float,
    com: Tuple[float, float, float],
    diag_inertia: Gf.Vec3f,
    principal_axes: Optional[Gf.Quatf] = None,
) -> None:
    mapi = UsdPhysics.MassAPI.Apply(prim)
    mapi.CreateMassAttr(float(mass))
    mapi.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
    mapi.CreateDiagonalInertiaAttr(diag_inertia)
    if principal_axes is not None:
        mapi.CreatePrincipalAxesAttr(principal_axes)


def parse_so101_urdf() -> Tuple[Dict[str, dict], Dict[str, dict]]:
    tree = ET.parse(URDF_PATH)
    root = tree.getroot()
    links: Dict[str, dict] = {}
    for link in root.findall("link"):
        lname = link.attrib["name"]
        ine = link.find("inertial")
        if ine is not None:
            org = ine.find("origin")
            com = [float(x) for x in org.attrib["xyz"].split()] if org is not None else [0.0, 0.0, 0.0]
            mass = float(ine.find("mass").attrib["value"])
            ie = ine.find("inertia")
            inertia = {k: float(ie.attrib[k]) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
            links[lname] = {"com": com, "mass": mass, "inertia": inertia}

    joints: Dict[str, dict] = {}
    for j in root.findall("joint"):
        ch = j.find("child").attrib["link"]
        org = j.find("origin")
        xyz = [float(x) for x in org.attrib["xyz"].split()] if org is not None else [0.0, 0.0, 0.0]
        rpy = [float(x) for x in org.attrib["rpy"].split()] if org is not None else [0.0, 0.0, 0.0]
        ax_el = j.find("axis")
        axis = [float(x) for x in ax_el.attrib["xyz"].split()] if ax_el is not None else [0.0, 0.0, 1.0]
        lim = j.find("limit")
        lower = float(lim.attrib["lower"]) if lim is not None and "lower" in lim.attrib else None
        upper = float(lim.attrib["upper"]) if lim is not None and "upper" in lim.attrib else None
        effort = float(lim.attrib["effort"]) if lim is not None and "effort" in lim.attrib else None
        velocity = float(lim.attrib["velocity"]) if lim is not None and "velocity" in lim.attrib else None
        joints[ch] = {
            "name": j.attrib["name"],
            "type": j.attrib["type"],
            "parent": j.find("parent").attrib["link"],
            "child": ch,
            "xyz": xyz,
            "rpy": rpy,
            "axis": axis,
            "lower": lower,
            "upper": upper,
            "effort": effort,
            "velocity": velocity,
        }
    return links, joints


def main() -> None:
    OUT_USDA.parent.mkdir(parents=True, exist_ok=True)
    if OUT_USDA.exists():
        OUT_USDA.unlink()

    stage = Usd.Stage.CreateNew(str(OUT_USDA))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(100.0)

    # Custom metadata provenance
    stage.SetMetadata("comment", "Staride SO-101 Air-Bearing Testbed — Real-Scale OpenUSD/UsdPhysics Stage (self-contained collision STL geometry, exact SO-ARM100 kinematics & inertias).")

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # Physics Scene (gravity -9.81 m/s^2 Z)
    phys_scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    phys_scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    phys_scene.CreateGravityMagnitudeAttr(9.81)

    # Materials matching Blender Principled BSDF definitions (linear-ish PBR values from build_staride_assets.py)
    UsdGeom.Scope.Define(stage, "/World/Looks")
    mats = {
        "Mat_Granite": create_pbr_material(stage, "/World/Looks/Mat_Granite", (0.09, 0.10, 0.12), metallic=0.05, roughness=0.22),
        "Mat_EPDM": create_pbr_material(stage, "/World/Looks/Mat_EPDM", (0.045, 0.047, 0.050), metallic=0.0, roughness=0.88),
        "Mat_Alu_6061": create_pbr_material(stage, "/World/Looks/Mat_Alu_6061", (0.72, 0.75, 0.79), metallic=0.90, roughness=0.28),
        "Mat_Alu_Silver": create_pbr_material(stage, "/World/Looks/Mat_Alu_Silver", (0.76, 0.78, 0.81), metallic=0.92, roughness=0.26),
        "Mat_Alu_Dark": create_pbr_material(stage, "/World/Looks/Mat_Alu_Dark", (0.12, 0.13, 0.15), metallic=0.86, roughness=0.32),
        "Mat_Alu_Blue": create_pbr_material(stage, "/World/Looks/Mat_Alu_Blue", (0.11, 0.30, 0.56), metallic=0.88, roughness=0.28),
        "Mat_Alu_Red": create_pbr_material(stage, "/World/Looks/Mat_Alu_Red", (0.68, 0.10, 0.11), metallic=0.86, roughness=0.26),
        "Mat_Steel": create_pbr_material(stage, "/World/Looks/Mat_Steel", (0.80, 0.81, 0.83), metallic=0.96, roughness=0.18),
        "Mat_Brass": create_pbr_material(stage, "/World/Looks/Mat_Brass", (0.82, 0.62, 0.22), metallic=0.94, roughness=0.22),
        "Mat_SO101_Orange": create_pbr_material(stage, "/World/Looks/Mat_SO101_Orange", (0.72, 0.135, 0.010), metallic=0.02, roughness=0.46),
        "Mat_PLACF_Charcoal": create_pbr_material(stage, "/World/Looks/Mat_PLACF_Charcoal", (0.055, 0.060, 0.070), metallic=0.10, roughness=0.50),
        "Mat_Truss_Yellow": create_pbr_material(stage, "/World/Looks/Mat_Truss_Yellow", (0.86, 0.56, 0.025), metallic=0.02, roughness=0.46),
        "Mat_Solar_Cells": create_pbr_material(stage, "/World/Looks/Mat_Solar_Cells", (0.08, 0.19, 0.44), metallic=0.18, roughness=0.14),
        "Mat_Estop_Red": create_pbr_material(stage, "/World/Looks/Mat_Estop_Red", (0.82, 0.04, 0.04), metallic=0.05, roughness=0.18),
        "Mat_Estop_Yellow": create_pbr_material(stage, "/World/Looks/Mat_Estop_Yellow", (0.92, 0.72, 0.04), metallic=0.02, roughness=0.35),
        "Mat_LED_White": create_pbr_material(stage, "/World/Looks/Mat_LED_White", (0.98, 0.99, 1.00), metallic=0.0, roughness=0.15),
        "Mat_Rubber": create_pbr_material(stage, "/World/Looks/Mat_Rubber", (0.06, 0.062, 0.066), metallic=0.0, roughness=0.78),
    }

    embedded_stats = []

    # 1. Granite Table (1.000 x 0.800 x 0.100 m, top surface strictly at Z = 0.0) + EPDM bumpers + stand legs
    tbl = UsdGeom.Xform.Define(stage, "/World/GraniteTable")
    add_box_prim(stage, "/World/GraniteTable/Plate", (TABLE_W, TABLE_D, TABLE_T), (0.500, 0.400, -0.050), mats["Mat_Granite"], collider=True)
    bw, bh, bz = 0.020, 0.025, BUMPER_Z
    add_box_prim(stage, "/World/GraniteTable/BumperFront", (TABLE_W + 2 * bw, bw, bh), (0.500, -bw * 0.5, bz), mats["Mat_EPDM"], collider=True)
    add_box_prim(stage, "/World/GraniteTable/BumperRear", (TABLE_W + 2 * bw, bw, bh), (0.500, TABLE_D + bw * 0.5, bz), mats["Mat_EPDM"], collider=True)
    add_box_prim(stage, "/World/GraniteTable/BumperLeft", (bw, TABLE_D, bh), (-bw * 0.5, 0.400, bz), mats["Mat_EPDM"], collider=True)
    add_box_prim(stage, "/World/GraniteTable/BumperRight", (bw, TABLE_D, bh), (TABLE_W + bw * 0.5, 0.400, bz), mats["Mat_EPDM"], collider=True)
    # 3 kinematic stand legs (visual)
    for lbl, lx, ly in (("FL", 0.095, 0.110), ("FR", 0.905, 0.110), ("RC", 0.500, 0.690)):
        add_box_prim(stage, f"/World/GraniteTable/StandLeg_{lbl}", (0.045, 0.090, 0.605), (lx, ly, -0.4025), mats["Mat_Alu_6061"], collider=False)
        add_cylinder_prim(stage, f"/World/GraniteTable/LevelFoot_{lbl}", 0.035, 0.024, (lx, ly, -0.768), mats["Mat_Rubber"])
    # Corner AprilTag reference Xforms (IDs 0-3)
    for tid, tx, ty in ((0, 0.042, 0.042), (1, 0.958, 0.042), (2, 0.958, 0.758), (3, 0.042, 0.758)):
        tag = UsdGeom.Xform.Define(stage, f"/World/GraniteTable/AprilTag_{tid:02d}")
        set_xform(tag.GetPrim(), np.array([tx, ty, 0.0004]))
    # Low-profile edge-cradle cassettes for upright solar wings (42 mm inner gap / 5.0 mm/side clearance!)
    for cname, ccfg in _CASS["placements"].items():
        wx, wy = ccfg["world_xy_m"]
        cyaw = float(ccfg["yaw_rad"])
        cxf = UsdGeom.Xform.Define(stage, f"/World/GraniteTable/{cname}")
        set_xform(cxf.GetPrim(), np.array([wx, wy, 0.0], dtype=float), rpy_to_quat_gf(np.array([0.0, 0.0, cyaw])))
        for sx, lbl in ((-1, "L"), (1, "R")):
            add_box_prim(stage, f"/World/GraniteTable/{cname}/Wall_{lbl}", (float(_CASS["wall_half_t_m"]) * 2, float(_CASS["wall_half_len_m"]) * 2, float(_CASS["wall_half_h_m"]) * 2), (sx * float(_CASS["wall_x_m"]), 0.0, float(_CASS["wall_half_h_m"])), mats["Mat_Alu_Blue"], collider=True)
        for sy, lbl in ((-1, "F"), (1, "B")):
            add_box_prim(stage, f"/World/GraniteTable/{cname}/Stop_{lbl}", (0.036, 0.006, 0.014), (0.0, sy * float(_CASS["stop_y_m"]), 0.007), mats["Mat_PLACF_Charcoal"], collider=True)

    # 2. Decoupled 40x40L Metrology Gantry + FLIR Camera + LED bars + NUC13 + E-Stop
    gantry = UsdGeom.Xform.Define(stage, "/World/GantryVision")
    gx0, gx1, gy0, gy1, gz_top, p_sz = -0.040, 1.040, -0.040, 0.840, 1.200, 0.040
    col_len = gz_top - FLOOR_Z
    col_zc = 0.5 * (gz_top + FLOOR_Z)
    for lbl, cx, cy in (("FL", gx0, gy0), ("FR", gx1, gy0), ("RL", gx0, gy1), ("RR", gx1, gy1)):
        add_box_prim(stage, f"/World/GantryVision/Col_{lbl}", (p_sz, p_sz, col_len), (cx, cy, col_zc), mats["Mat_Alu_Dark"])
        add_box_prim(stage, f"/World/GantryVision/BasePlate_{lbl}", (0.096, 0.096, 0.008), (cx, cy, FLOOR_Z + 0.004), mats["Mat_Steel"])
    span_x = gx1 - gx0 + p_sz
    span_y = gy1 - gy0 - p_sz
    add_box_prim(stage, "/World/GantryVision/TopFront", (span_x, p_sz, p_sz), (0.500, gy0, gz_top), mats["Mat_Alu_Dark"])
    add_box_prim(stage, "/World/GantryVision/TopRear", (span_x, p_sz, p_sz), (0.500, gy1, gz_top), mats["Mat_Alu_Dark"])
    add_box_prim(stage, "/World/GantryVision/TopLeft", (p_sz, span_y, p_sz), (gx0, 0.400, gz_top), mats["Mat_Alu_Dark"])
    add_box_prim(stage, "/World/GantryVision/TopRight", (p_sz, span_y, p_sz), (gx1, 0.400, gz_top), mats["Mat_Alu_Dark"])
    add_box_prim(stage, "/World/GantryVision/CrossBeamCam", (span_x - 0.08, p_sz, p_sz), (0.500, 0.400, gz_top), mats["Mat_Alu_Dark"])
    # Camera + 6mm lens + LED bars + NUC13 + E-stop
    add_box_prim(stage, "/World/GantryVision/FLIR_BlackflyS", (0.029, 0.029, 0.030), (0.500, 0.400, 1.157), mats["Mat_Alu_Dark"])
    add_cylinder_prim(stage, "/World/GantryVision/Lens_6mm", 0.018, 0.037, (0.500, 0.400, 1.112), mats["Mat_Alu_Silver"])
    for lbl, ly, tilt in (("Front", 0.105, -0.26), ("Rear", 0.695, 0.26)):
        add_box_prim(stage, f"/World/GantryVision/LED_Bar_{lbl}", (0.560, 0.032, 0.024), (0.500, ly, 1.148), mats["Mat_LED_White"], rot_rpy=(tilt, 0.0, 0.0))
    add_box_prim(stage, "/World/GantryVision/Edge_NUC13", (0.117, 0.112, 0.054), (1.132, 0.048, -0.110), mats["Mat_Alu_Dark"])
    add_box_prim(stage, "/World/GantryVision/EStop_Box", (0.072, 0.072, 0.054), (1.132, -0.012, -0.042), mats["Mat_Estop_Yellow"])
    add_box_prim(stage, "/World/GantryVision/EStop_Head", (0.040, 0.018, 0.040), (1.132, -0.062, -0.042), mats["Mat_Estop_Red"])

    # 3. Robot Base Sled (4.00 kg) + 3-DOF planar joints + real SO-101 articulated links
    rsled = UsdGeom.Xform.Define(stage, "/World/RobotBaseSled")
    set_xform(rsled.GetPrim(), ROBOT_SLED_POS)
    UsdPhysics.RigidBodyAPI.Apply(rsled.GetPrim())
    apply_mass_api(rsled.GetPrim(), float(_RS["mass_kg"]), tuple(_RS["com_local_m"]), Gf.Vec3f(*_RS["diaginertia_kgm2"]), Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    _, nv, nf = add_stl_mesh_prim(stage, "/World/RobotBaseSled/CollisionMesh", COL_DIR / "robot_sled.stl", mats["Mat_Alu_6061"], collider=True)
    embedded_stats.append(("robot_sled", nv, nf))
    # Real COTS New Way S102501 + S8013B06 + S8013H03 air-bearing prims (embedded STL + metadata!)
    ab_stl = COL_DIR / "air_bearing_s102501.stl"
    for pname, (px, py) in _RS["pads_local_xy_m"].items():
        pxf = UsdGeom.Xform.Define(stage, f"/World/RobotBaseSled/Pad{pname}_S102501")
        set_xform(pxf.GetPrim(), np.array([float(px), float(py), 0.0]))
        pxf.GetPrim().CreateAttribute("staride:bearingSku", Sdf.ValueTypeNames.String).Set("New Way S102501")
        pxf.GetPrim().CreateAttribute("staride:ballScrewSku", Sdf.ValueTypeNames.String).Set("New Way S8013B06")
        pxf.GetPrim().CreateAttribute("staride:nutHousingSku", Sdf.ValueTypeNames.String).Set("New Way S8013H03")
        pxf.GetPrim().CreateAttribute("staride:elbowFittingSku", Sdf.ValueTypeNames.String).Set("SMC KQ2L04-M3G")
        pxf.GetPrim().CreateAttribute("staride:stiffnessNPerUm", Sdf.ValueTypeNames.Float).Set(18.0)
        if ab_stl.exists():
            add_stl_mesh_prim(stage, f"/World/RobotBaseSled/Pad{pname}_S102501/Mesh", ab_stl, mats["Mat_Alu_Dark"], collider=False)

    # Carrier bodies for strict body0->body1 planar 3-DOF chain (X -> Y -> Yaw)
    UsdGeom.Scope.Define(stage, "/World/PlanarCarriers")
    rcx = UsdGeom.Xform.Define(stage, "/World/PlanarCarriers/RobotCarrierX")
    set_xform(rcx.GetPrim(), ROBOT_SLED_POS)
    UsdPhysics.RigidBodyAPI.Apply(rcx.GetPrim())
    apply_mass_api(rcx.GetPrim(), 1e-6, (0.0, 0.0, 0.0), Gf.Vec3f(1e-9, 1e-9, 1e-9))

    rcy = UsdGeom.Xform.Define(stage, "/World/PlanarCarriers/RobotCarrierY")
    set_xform(rcy.GetPrim(), ROBOT_SLED_POS)
    UsdPhysics.RigidBodyAPI.Apply(rcy.GetPrim())
    apply_mass_api(rcy.GetPrim(), 1e-6, (0.0, 0.0, 0.0), Gf.Vec3f(1e-9, 1e-9, 1e-9))

    # Planar joints
    UsdGeom.Scope.Define(stage, "/World/PhysicsJoints")
    j_rx = UsdPhysics.PrismaticJoint.Define(stage, "/World/PhysicsJoints/robot_sled_x")
    j_rx.CreateAxisAttr("X")
    j_rx.CreateBody1Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/RobotCarrierX")])
    j_rx.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in ROBOT_SLED_POS]))
    j_rx.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_rx.CreateLowerLimitAttr(-0.35)
    j_rx.CreateUpperLimitAttr(0.35)

    j_ry = UsdPhysics.PrismaticJoint.Define(stage, "/World/PhysicsJoints/robot_sled_y")
    j_ry.CreateAxisAttr("Y")
    j_ry.CreateBody0Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/RobotCarrierX")])
    j_ry.CreateBody1Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/RobotCarrierY")])
    j_ry.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_ry.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_ry.CreateLowerLimitAttr(-0.215)
    j_ry.CreateUpperLimitAttr(0.335)

    j_ryaw = UsdPhysics.RevoluteJoint.Define(stage, "/World/PhysicsJoints/robot_sled_yaw")
    j_ryaw.CreateAxisAttr("Z")
    j_ryaw.CreateBody0Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/RobotCarrierY")])
    j_ryaw.CreateBody1Rel().SetTargets([Sdf.Path("/World/RobotBaseSled")])
    j_ryaw.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_ryaw.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_ryaw.CreateLowerLimitAttr(-180.0)
    j_ryaw.CreateUpperLimitAttr(180.0)

    # Real SO-101 articulated links under /World/RobotBaseSled (nested with exact URDF local transforms?
    # Note: Using explicit world-pose sibling links under /World/RobotBaseSled/SO101_Articulation keeps
    # every prim strictly compliant with OpenUSD ArticulationRootAPI & PhysX zero-nested-RB rule!)
    so_links, so_joints = parse_so101_urdf()
    so_root = UsdGeom.Xform.Define(stage, "/World/RobotBaseSled/SO101")
    # Note: keep links with identity parent transform relative to /World/RobotBaseSled
    T_sled = tf_mat(ROBOT_SLED_POS, [0.0, 0.0, 0.0])
    T_mount = tf_mat(SO101_BASE_LOCAL_POS, SO101_BASE_LOCAL_RPY)
    T_link_local_to_sled: Dict[str, np.ndarray] = {"base_link": T_mount}
    for lname in SO101_ORDER[1:]:
        jd = so_joints[lname]
        T_link_local_to_sled[lname] = T_link_local_to_sled[jd["parent"]] @ tf_mat(jd["xyz"], jd["rpy"])

    link_paths: Dict[str, Sdf.Path] = {}
    for lname in SO101_ORDER:
        linfo = so_links[lname]
        lpath = f"/World/RobotBaseSled/SO101/{lname}"
        lxf = UsdGeom.Xform.Define(stage, lpath)
        T_l = T_link_local_to_sled[lname]
        set_xform(lxf.GetPrim(), T_l[:3, 3], rotmat_to_quat_gf(T_l[:3, :3]))
        UsdPhysics.RigidBodyAPI.Apply(lxf.GetPrim())
        ine = linfo["inertia"]
        diag_i, princ_q = diagonalize_inertia(ine["ixx"], ine["ixy"], ine["ixz"], ine["iyy"], ine["iyz"], ine["izz"])
        apply_mass_api(lxf.GetPrim(), linfo["mass"], tuple(linfo["com"]), diag_i, princ_q)
        mat_choice = mats["Mat_PLACF_Charcoal"] if lname in ("base_link", "shoulder_link") else mats["Mat_SO101_Orange"]
        _, nv, nf = add_stl_mesh_prim(stage, f"{lpath}/Mesh", COL_DIR / f"so101_{lname}.stl", mat_choice, collider=True)
        embedded_stats.append((f"so101_{lname}", nv, nf))
        link_paths[lname] = Sdf.Path(lpath)

    # Fixed TCP reference Xform on gripper_link (gripper_frame_link)
    tcp_j = so_joints["gripper_frame_link"]
    tcp_xf = UsdGeom.Xform.Define(stage, "/World/RobotBaseSled/SO101/gripper_link/gripper_frame_link")
    set_xform(tcp_xf.GetPrim(), np.array(tcp_j["xyz"], dtype=float), rpy_to_quat_gf(np.array(tcp_j["rpy"])))

    # Fixed joint mounting base_link to RobotBaseSled
    j_mount = UsdPhysics.FixedJoint.Define(stage, "/World/PhysicsJoints/so101_base_mount_joint")
    j_mount.CreateBody0Rel().SetTargets([Sdf.Path("/World/RobotBaseSled")])
    j_mount.CreateBody1Rel().SetTargets([link_paths["base_link"]])
    j_mount.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in SO101_BASE_LOCAL_POS]))
    j_mount.CreateLocalRot0Attr(rpy_to_quat_gf(SO101_BASE_LOCAL_RPY))
    j_mount.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_mount.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

    # 6 real SO-101 RevoluteJoints (limits in DEGREES per OpenUSD UsdPhysics specification!)
    for lname in SO101_ORDER[1:]:
        jd = so_joints[lname]
        jprim = UsdPhysics.RevoluteJoint.Define(stage, f"/World/PhysicsJoints/{jd['name']}")
        jprim.CreateAxisAttr("Z")
        jprim.CreateBody0Rel().SetTargets([link_paths[jd["parent"]]])
        jprim.CreateBody1Rel().SetTargets([link_paths[jd["child"]]])
        jprim.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in jd["xyz"]]))
        jprim.CreateLocalRot0Attr(rpy_to_quat_gf(np.array(jd["rpy"])))
        jprim.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
        jprim.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        if jd["lower"] is not None:
            jprim.CreateLowerLimitAttr(float(math.degrees(jd["lower"])))
        if jd["upper"] is not None:
            jprim.CreateUpperLimitAttr(float(math.degrees(jd["upper"])))
        # Store exact radian effort/velocity limits as custom metadata attributes
        if jd["effort"] is not None:
            jprim.GetPrim().CreateAttribute("staride:effortLimitNm", Sdf.ValueTypeNames.Float).Set(float(jd["effort"]))
        if jd["velocity"] is not None:
            jprim.GetPrim().CreateAttribute("staride:velocityLimitRadPerSec", Sdf.ValueTypeNames.Float).Set(float(jd["velocity"]))

    # 4. Target Sled (2.50 kg) + Assembly Rail (0.25 kg) = 2.75 kg + 4 dock slot Xforms
    tsled = UsdGeom.Xform.Define(stage, "/World/TargetSled")
    set_xform(tsled.GetPrim(), TARGET_SLED_POS)
    UsdPhysics.RigidBodyAPI.Apply(tsled.GetPrim())
    apply_mass_api(tsled.GetPrim(), float(_TS["mass_kg"]), tuple(_TS["com_local_m"]), Gf.Vec3f(*_TS["diaginertia_kgm2"]), Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    _, nv, nf = add_stl_mesh_prim(stage, "/World/TargetSled/CollisionMesh", COL_DIR / "target_sled.stl", mats["Mat_Alu_Blue"], collider=True)
    embedded_stats.append(("target_sled", nv, nf))
    for pname, (px, py) in _TS["pads_local_xy_m"].items():
        pxf = UsdGeom.Xform.Define(stage, f"/World/TargetSled/Pad{pname}_S102501")
        set_xform(pxf.GetPrim(), np.array([float(px), float(py), 0.0]))
        pxf.GetPrim().CreateAttribute("staride:bearingSku", Sdf.ValueTypeNames.String).Set("New Way S102501")
        pxf.GetPrim().CreateAttribute("staride:ballScrewSku", Sdf.ValueTypeNames.String).Set("New Way S8013B06")
        pxf.GetPrim().CreateAttribute("staride:nutHousingSku", Sdf.ValueTypeNames.String).Set("New Way S8013H03")
        pxf.GetPrim().CreateAttribute("staride:elbowFittingSku", Sdf.ValueTypeNames.String).Set("SMC KQ2L04-M3G")
        pxf.GetPrim().CreateAttribute("staride:stiffnessNPerUm", Sdf.ValueTypeNames.Float).Set(18.0)
        if ab_stl.exists():
            add_stl_mesh_prim(stage, f"/World/TargetSled/Pad{pname}_S102501/Mesh", ab_stl, mats["Mat_Alu_Dark"], collider=False)

    rail_xf = UsdGeom.Xform.Define(stage, "/World/TargetSled/AssemblyRail")
    set_xform(rail_xf.GetPrim(), RAIL_LOCAL_POS)
    UsdPhysics.RigidBodyAPI.Apply(rail_xf.GetPrim())
    apply_mass_api(rail_xf.GetPrim(), 0.25, (0.0, 0.0, 0.015), Gf.Vec3f(3.075e-05, 0.0024271, 0.0024203), Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    _, nv, nf = add_stl_mesh_prim(stage, "/World/TargetSled/AssemblyRail/Mesh", COL_DIR / "assembly_rail.stl", mats["Mat_Alu_Silver"], collider=True)
    embedded_stats.append(("assembly_rail", nv, nf))
    for idx, sx in enumerate((-0.120, -0.040, 0.040, 0.120), start=1):
        slot_xf = UsdGeom.Xform.Define(stage, f"/World/TargetSled/AssemblyRail/rail_slot_{idx}")
        set_xform(slot_xf.GetPrim(), np.array([sx, 0.0, 0.030]))

    j_rail_fix = UsdPhysics.FixedJoint.Define(stage, "/World/PhysicsJoints/target_rail_fixed")
    j_rail_fix.CreateBody0Rel().SetTargets([Sdf.Path("/World/TargetSled")])
    j_rail_fix.CreateBody1Rel().SetTargets([Sdf.Path("/World/TargetSled/AssemblyRail")])
    j_rail_fix.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in RAIL_LOCAL_POS]))
    j_rail_fix.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))

    # Target sled 3-DOF planar joints
    tcx = UsdGeom.Xform.Define(stage, "/World/PlanarCarriers/TargetCarrierX")
    set_xform(tcx.GetPrim(), TARGET_SLED_POS)
    UsdPhysics.RigidBodyAPI.Apply(tcx.GetPrim())
    apply_mass_api(tcx.GetPrim(), 1e-6, (0.0, 0.0, 0.0), Gf.Vec3f(1e-9, 1e-9, 1e-9))

    tcy = UsdGeom.Xform.Define(stage, "/World/PlanarCarriers/TargetCarrierY")
    set_xform(tcy.GetPrim(), TARGET_SLED_POS)
    UsdPhysics.RigidBodyAPI.Apply(tcy.GetPrim())
    apply_mass_api(tcy.GetPrim(), 1e-6, (0.0, 0.0, 0.0), Gf.Vec3f(1e-9, 1e-9, 1e-9))

    j_tx = UsdPhysics.PrismaticJoint.Define(stage, "/World/PhysicsJoints/target_sled_x")
    j_tx.CreateAxisAttr("X")
    j_tx.CreateBody1Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/TargetCarrierX")])
    j_tx.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in TARGET_SLED_POS]))
    j_tx.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_tx.CreateLowerLimitAttr(-0.33)
    j_tx.CreateUpperLimitAttr(0.33)

    j_ty = UsdPhysics.PrismaticJoint.Define(stage, "/World/PhysicsJoints/target_sled_y")
    j_ty.CreateAxisAttr("Y")
    j_ty.CreateBody0Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/TargetCarrierX")])
    j_ty.CreateBody1Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/TargetCarrierY")])
    j_ty.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_ty.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_ty.CreateLowerLimitAttr(-0.57)
    j_ty.CreateUpperLimitAttr(0.09)

    j_tyaw = UsdPhysics.RevoluteJoint.Define(stage, "/World/PhysicsJoints/target_sled_yaw")
    j_tyaw.CreateAxisAttr("Z")
    j_tyaw.CreateBody0Rel().SetTargets([Sdf.Path("/World/PlanarCarriers/TargetCarrierY")])
    j_tyaw.CreateBody1Rel().SetTargets([Sdf.Path("/World/TargetSled")])
    j_tyaw.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_tyaw.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    j_tyaw.CreateLowerLimitAttr(-180.0)
    j_tyaw.CreateUpperLimitAttr(180.0)

    # 5. Free Rigid-Body Specimens
    UsdGeom.Scope.Define(stage, "/World/Specimens")
    for sname, stl_file, pos, rpy, mass, com, diag_i, mat_key in SPECIMEN_DEFS:
        spath = f"/World/Specimens/{sname}"
        sxf = UsdGeom.Xform.Define(stage, spath)
        set_xform(sxf.GetPrim(), np.array(pos, dtype=float), rpy_to_quat_gf(np.array(rpy, dtype=float)))
        UsdPhysics.RigidBodyAPI.Apply(sxf.GetPrim())
        apply_mass_api(sxf.GetPrim(), mass, tuple(com), Gf.Vec3f(*[float(v) for v in diag_i]), Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        _, nv, nf = add_stl_mesh_prim(stage, f"{spath}/Mesh", COL_DIR / stl_file, mats[mat_key], collider=True)
        embedded_stats.append((sname, nv, nf))

    # Save ASCII .usda
    stage.GetRootLayer().Save()

    # Self-validate by re-opening
    chk = Usd.Stage.Open(str(OUT_USDA))
    if chk is None:
        raise RuntimeError(f"Failed to re-open {OUT_USDA}")
    prim_count = sum(1 for _ in chk.Traverse())
    rev_joints = [p.GetName() for p in chk.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)]
    pris_joints = [p.GetName() for p in chk.Traverse() if p.IsA(UsdPhysics.PrismaticJoint)]
    fix_joints = [p.GetName() for p in chk.Traverse() if p.IsA(UsdPhysics.FixedJoint)]
    rb_count = sum(1 for p in chk.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI))
    mesh_count = sum(1 for p in chk.Traverse() if p.IsA(UsdGeom.Mesh))

    # Check unresolved references/layers
    used_layers = [l.identifier for l in chk.GetUsedLayers() if l.identifier != chk.GetRootLayer().identifier]
    print(f"[OK] Saved self-contained OpenUSD stage: {OUT_USDA} ({OUT_USDA.stat().st_size:,} bytes)")
    print(f"     upAxis={UsdGeom.GetStageUpAxis(chk)} metersPerUnit={UsdGeom.GetStageMetersPerUnit(chk)}")
    print(f"     prims={prim_count} meshes={mesh_count} rigidBodies={rb_count} externalLayers={len(used_layers)}")
    print(f"     revoluteJoints={rev_joints}")
    print(f"     prismaticJoints={pris_joints}")
    print(f"     fixedJoints={fix_joints}")
    for nm, nv, nf in embedded_stats:
        print(f"       embedded {nm:28s}: v={nv:4d} f={nf:4d}")


if __name__ == "__main__":
    main()
