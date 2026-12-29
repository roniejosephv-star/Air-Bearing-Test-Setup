#!/usr/bin/env python3
r"""Reproducible Blender 5.3.1 builder for the Staride SO-101 Air-Bearing Testbed.

Outputs:
  - blender/staride_so101_testbed.blend
  - assets/meshes/visual/*.glb (modular assemblies, 7 real SO-101 links in URDF
    local frames, and full assembled scene)
  - assets/meshes/collision/*.stl (clean low-poly watertight collision meshes)
  - assets/meshes/mesh_manifest.json
  - reports/renders/{hero_3quarter,top_orthographic,sled_airbearing_detail,so101_arm_detail}.png

Coordinate convention: 1 Blender unit = 1 meter, Z-up, right-handed.
Granite top usable surface: Z = 0.000, X in [0.000, 1.000], Y in [0.000, 0.800].

Run:
  "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" \
      --background --python blender/build_staride_assets.py
"""

from __future__ import annotations

import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector

# ---------------------------------------------------------------------------
# Paths & Constants
# ---------------------------------------------------------------------------
ROOT = Path(__file__).resolve().parents[1]
TEX_DIR = ROOT / "assets" / "textures"
TAG_DIR = TEX_DIR / "apriltags"
URDF_PATH = ROOT / "hardware" / "upstream" / "SO-ARM100" / "Simulation" / "SO101" / "so101_new_calib.urdf"
URDF_DIR = URDF_PATH.parent
BLEND_OUT = ROOT / "blender" / "staride_so101_testbed.blend"
VIS_DIR = ROOT / "assets" / "meshes" / "visual"
COL_DIR = ROOT / "assets" / "meshes" / "collision"
MANIFEST_OUT = ROOT / "assets" / "meshes" / "mesh_manifest.json"
RENDER_DIR = ROOT / "reports" / "renders"

# Exact layout coordinates (meters)
TABLE_W = 1.000
TABLE_D = 0.800
TABLE_T = 0.100
FLOOR_Z = -0.780

ROBOT_SLED_POS = Vector((0.500, 0.325, 0.000))
TARGET_SLED_POS = Vector((0.500, 0.640, 0.000))

# Unified inside-out obstacle-free layout (synced with spec/staride_ssot.yaml!)
SPECIMEN_POS = {
    "truss_left": Vector((0.220, 0.295, 0.000)),
    "truss_right": Vector((0.780, 0.295, 0.000)),
    "solar_left": Vector((0.240, 0.465, 0.000)),
    "solar_right": Vector((0.760, 0.465, 0.000)),
    "cal_cube": Vector((0.100, 0.700, 0.000)),
}

SPECIMEN_YAW_DEG = {
    "truss_left": 71.431,
    "truss_right": -71.431,
    "solar_left": 52.987,
    "solar_right": -52.987,
    "cal_cube": 0.0,
}

# Exact New Way S102501 + S8013B06 + S8013H03 Z-stackup lift (+9.0 mm vs old 18 mm stub)
PLATE_DZ = 0.009
SLED_PLATE_BOT_Z = 0.027  # Clears 13 mm bearing + ball gimbal + 2.3 mm washer + 4.3 mm jam nut + SMC elbow

# Micro-grapple T-handle dimensions (meters) — universal across all specimens
# Note: solar_panel is exported UPRIGHT (8 mm X thick x 120 mm Y deep x 250 mm Z tall)
THANDLE_STEM_SZ = (0.016, 0.016, 0.036)     # 16 mm pinch neck (omnidirectional square/chamfered)
THANDLE_FLANGE_SZ = (0.034, 0.034, 0.006)   # 34 x 34 x 6 mm top form-closure catch flange

# Heroic ready pose (verified collision-free & poised over the 340 mm rail)
SO101_HERO_POSE = {
    "shoulder_pan": 0.0,
    "shoulder_lift": -0.45,
    "elbow_flex": 0.35,
    "wrist_flex": 0.85,
    "wrist_roll": 0.0,
    "gripper": 0.55,
}
SO101_BASE_DECK_Z = 0.129  # 0.120 + PLATE_DZ (0.009 m exact COTS air-bearing stackup)
SO101_BASE_Z_OFFSET = 0.0024  # base_link mesh bottom is at local Z = -0.0024
SO101_PAN_OFFSET_X = 0.0388353  # shoulder_pan is +38.84 mm in base_link X

# ---------------------------------------------------------------------------
# Scene Helpers
# ---------------------------------------------------------------------------
def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def make_collection(name: str, parent: Optional[bpy.types.Collection] = None) -> bpy.types.Collection:
    col = bpy.data.collections.new(name)
    if parent is None:
        bpy.context.scene.collection.children.link(col)
    else:
        parent.children.link(col)
    return col


def link_to(obj: bpy.types.Object, col: bpy.types.Collection) -> None:
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    col.objects.link(obj)


def set_bsdf(bsdf: bpy.types.Node, name: str, value) -> None:
    inp = bsdf.inputs.get(name)
    if inp is not None:
        inp.default_value = value


def load_image_cached(path: Path, colorspace: str = "sRGB") -> bpy.types.Image:
    key = path.name
    img = bpy.data.images.get(key)
    if img is None:
        img = bpy.data.images.load(str(path), check_existing=True)
        img.name = key
        img.colorspace_settings.name = colorspace
    try:
        img.pack()
    except Exception:
        pass
    return img


def make_pbr_mat(
    name: str,
    color: Tuple[float, float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.4,
    coat: float = 0.0,
    coat_roughness: float = 0.1,
    alpha: float = 1.0,
    transmission: float = 0.0,
    emission: Optional[Tuple[float, float, float, float]] = None,
    emission_strength: float = 0.0,
) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    if mat.node_tree is None:
        mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    set_bsdf(bsdf, "Base Color", color)
    set_bsdf(bsdf, "Metallic", metallic)
    set_bsdf(bsdf, "Roughness", roughness)
    set_bsdf(bsdf, "Coat Weight", coat)
    set_bsdf(bsdf, "Coat Roughness", coat_roughness)
    set_bsdf(bsdf, "Alpha", alpha)
    set_bsdf(bsdf, "Transmission Weight", transmission)
    if emission is not None and emission_strength > 0.0:
        set_bsdf(bsdf, "Emission Color", emission)
        set_bsdf(bsdf, "Emission Strength", emission_strength)
    return mat


def make_textured_mat(
    name: str,
    image_path: Path,
    roughness: float = 0.55,
    metallic: float = 0.0,
    coat: float = 0.0,
    roughness_path: Optional[Path] = None,
    uv_scale: Tuple[float, float] = (1.0, 1.0),
) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    if mat.node_tree is None:
        mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    set_bsdf(bsdf, "Metallic", metallic)
    set_bsdf(bsdf, "Roughness", roughness)
    set_bsdf(bsdf, "Coat Weight", coat)
    set_bsdf(bsdf, "Coat Roughness", 0.08)

    tex_coord = nt.nodes.new("ShaderNodeTexCoord")
    mapping = nt.nodes.new("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (uv_scale[0], uv_scale[1], 1.0)
    nt.links.new(tex_coord.outputs["UV"], mapping.inputs["Vector"])

    img_node = nt.nodes.new("ShaderNodeTexImage")
    img_node.image = load_image_cached(image_path, "sRGB")
    img_node.extension = "REPEAT" if uv_scale != (1.0, 1.0) else "CLIP"
    nt.links.new(mapping.outputs["Vector"], img_node.inputs["Vector"])
    nt.links.new(img_node.outputs["Color"], bsdf.inputs["Base Color"])

    if roughness_path is not None and roughness_path.exists():
        r_node = nt.nodes.new("ShaderNodeTexImage")
        r_node.image = load_image_cached(roughness_path, "Non-Color")
        r_node.extension = "REPEAT"
        nt.links.new(mapping.outputs["Vector"], r_node.inputs["Vector"])
        nt.links.new(r_node.outputs["Color"], bsdf.inputs["Roughness"])

    return mat


def create_materials() -> Dict[str, bpy.types.Material]:
    mats = {
        "granite": make_textured_mat(
            "Mat_Granite_Grade0",
            TEX_DIR / "granite_black_albedo.png",
            roughness=0.20,
            metallic=0.05,
            coat=0.35,
            roughness_path=TEX_DIR / "granite_black_roughness.png",
            uv_scale=(2.0, 1.6),
        ),
        "insize_decal": make_textured_mat("Mat_INSIZE_Nameplate", TEX_DIR / "insize_nameplate.png", roughness=0.35, metallic=0.25),
        "solar_cells": make_textured_mat("Mat_Solar_Cells", TEX_DIR / "solar_panel_cells.png", roughness=0.14, metallic=0.18, coat=0.65),
        "carbon_weave": make_textured_mat("Mat_Carbon_HPA", TEX_DIR / "carbon_weave.png", roughness=0.24, metallic=0.12, coat=0.55, uv_scale=(3.5, 2.0)),
        "gauge_dial": make_textured_mat("Mat_Gauge_Dial", TEX_DIR / "pressure_gauge_dial.png", roughness=0.15, coat=0.80),
        "battery_label": make_textured_mat("Mat_Battery_Label", TEX_DIR / "battery_label.png", roughness=0.35),
        "estop_plate": make_textured_mat("Mat_Estop_Plate", TEX_DIR / "estop_plate.png", roughness=0.40),
        "alu_clear": make_textured_mat("Mat_Alu_6061_Anodized", TEX_DIR / "brushed_alu_albedo.png", roughness=0.28, metallic=0.90, uv_scale=(2.0, 2.0)),
        "alu_silver": make_pbr_mat("Mat_Alu_Silver", (0.76, 0.78, 0.81, 1.0), metallic=0.92, roughness=0.26),
        "alu_dark": make_pbr_mat("Mat_Alu_Dark_Anodized", (0.12, 0.13, 0.15, 1.0), metallic=0.86, roughness=0.32),
        "alu_blue": make_pbr_mat("Mat_Alu_Blue_Anodized", (0.11, 0.30, 0.56, 1.0), metallic=0.88, roughness=0.28),
        "alu_red": make_pbr_mat("Mat_Alu_Red_Anodized", (0.68, 0.10, 0.11, 1.0), metallic=0.86, roughness=0.26, coat=0.25),
        "steel": make_pbr_mat("Mat_Stainless_Steel", (0.80, 0.81, 0.83, 1.0), metallic=0.96, roughness=0.18),
        "chrome": make_pbr_mat("Mat_Chrome", (0.92, 0.93, 0.95, 1.0), metallic=1.0, roughness=0.06),
        "brass": make_pbr_mat("Mat_Brass_C36000", (0.82, 0.62, 0.22, 1.0), metallic=0.94, roughness=0.22),
        "carbon_porous": make_pbr_mat("Mat_Porous_Carbon", (0.045, 0.047, 0.052, 1.0), metallic=0.08, roughness=0.68),
        "epdm": make_pbr_mat("Mat_EPDM_Foam", (0.045, 0.047, 0.050, 1.0), metallic=0.0, roughness=0.88),
        "rubber_pad": make_pbr_mat("Mat_Vibration_Rubber", (0.06, 0.062, 0.066, 1.0), metallic=0.0, roughness=0.78),
        "pla_orange": make_pbr_mat("Mat_SO101_PLACF_Orange", (0.72, 0.135, 0.010, 1.0), metallic=0.02, roughness=0.46),
        "pla_yellow": make_pbr_mat("Mat_Truss_PLACF_Yellow", (0.86, 0.56, 0.025, 1.0), metallic=0.02, roughness=0.46),
        "pla_charcoal": make_pbr_mat("Mat_PLACF_Charcoal", (0.055, 0.060, 0.070, 1.0), metallic=0.10, roughness=0.50),
        "servo_black": make_pbr_mat("Mat_STS3215_Housing", (0.045, 0.048, 0.054, 1.0), metallic=0.14, roughness=0.36),
        "pu_tube_blue": make_pbr_mat("Mat_PU_Tube_Blue", (0.14, 0.50, 0.88, 1.0), metallic=0.0, roughness=0.22, coat=0.35),
        "pc_bowl": make_pbr_mat("Mat_Makrolon_Bowl", (0.85, 0.91, 0.95, 1.0), metallic=0.0, roughness=0.08, alpha=0.42, transmission=0.82),
        "pcb_green": make_pbr_mat("Mat_PCB_Green", (0.05, 0.34, 0.14, 1.0), metallic=0.10, roughness=0.32, coat=0.30),
        "led_white": make_pbr_mat("Mat_LED_5000K", (0.98, 0.99, 1.0, 1.0), roughness=0.15, emission=(0.98, 0.99, 1.0, 1.0), emission_strength=9.0),
        "led_green": make_pbr_mat("Mat_LED_Green", (0.10, 0.95, 0.35, 1.0), roughness=0.2, emission=(0.10, 0.95, 0.35, 1.0), emission_strength=6.0),
        "led_blue": make_pbr_mat("Mat_LED_Blue", (0.12, 0.55, 1.0, 1.0), roughness=0.2, emission=(0.12, 0.55, 1.0, 1.0), emission_strength=6.0),
        "led_amber": make_pbr_mat("Mat_LED_Amber", (1.0, 0.58, 0.06, 1.0), roughness=0.2, emission=(1.0, 0.58, 0.06, 1.0), emission_strength=4.5),
        "estop_red": make_pbr_mat("Mat_Estop_Red", (0.82, 0.04, 0.04, 1.0), metallic=0.05, roughness=0.18, coat=0.75),
        "estop_yellow": make_pbr_mat("Mat_Estop_Yellow", (0.92, 0.72, 0.04, 1.0), metallic=0.02, roughness=0.35),
        "lens_glass": make_pbr_mat("Mat_Lens_Glass", (0.05, 0.16, 0.28, 1.0), metallic=0.1, roughness=0.03, coat=1.0),
        "battery_case": make_pbr_mat("Mat_LiFePO4_Case", (0.07, 0.08, 0.095, 1.0), metallic=0.05, roughness=0.45),
        "floor": make_pbr_mat("Mat_Studio_Floor", (0.09, 0.098, 0.112, 1.0), metallic=0.0, roughness=0.58),
    }
    return mats


def tag_mat(tag_id: int) -> bpy.types.Material:
    name = f"Mat_AprilTag_{tag_id:02d}"
    existing = bpy.data.materials.get(name)
    if existing is not None:
        return existing
    return make_textured_mat(name, TAG_DIR / f"tag36h11_{tag_id:02d}.png", roughness=0.86, metallic=0.0)


# ---------------------------------------------------------------------------
# Procedural Mesh Builders
# ---------------------------------------------------------------------------
def add_box(
    name: str,
    size: Tuple[float, float, float],
    loc: Tuple[float, float, float],
    col: bpy.types.Collection,
    mat: bpy.types.Material,
    bevel: float = 0.0,
    segments: int = 2,
    rot: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    box_uv: bool = True,
) -> bpy.types.Object:
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=size, verts=bm.verts)
    if bevel > 0.0:
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=bevel, segments=segments, affect="EDGES", clamp_overlap=True)
    if box_uv:
        uv_layer = bm.loops.layers.uv.new("UVMap")
        sx, sy, sz = max(size[0], 1e-4), max(size[1], 1e-4), max(size[2], 1e-4)
        for f in bm.faces:
            n = f.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            for l in f.loops:
                v = l.vert.co
                if az >= ax and az >= ay:
                    l[uv_layer].uv = (v.x / sx + 0.5, v.y / sy + 0.5)
                elif ax >= ay:
                    l[uv_layer].uv = (v.y / sy + 0.5, v.z / sz + 0.5)
                else:
                    l[uv_layer].uv = (v.x / sx + 0.5, v.z / sz + 0.5)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for p in mesh.polygons:
        # Keep flat machined faces razor-flat with crisp bevel chamfers (no shading smear!)
        p.use_smooth = False
    obj = bpy.data.objects.new(name, mesh)
    obj.location = loc
    obj.rotation_euler = rot
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def add_cylinder(
    name: str,
    radius: float,
    depth: float,
    loc: Tuple[float, float, float],
    col: bpy.types.Collection,
    mat: bpy.types.Material,
    verts: int = 32,
    rot: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    bevel: float = 0.0,
) -> bpy.types.Object:
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=verts, radius1=radius, radius2=radius, depth=depth)
    if bevel > 0.0:
        cap_edges = [e for e in bm.edges if abs(e.verts[0].co.z - e.verts[1].co.z) < 1e-5]
        bmesh.ops.bevel(bm, geom=cap_edges, offset=bevel, segments=2, affect="EDGES", clamp_overlap=True)
    uv_layer = bm.loops.layers.uv.new("UVMap")
    for f in bm.faces:
        n = f.normal
        for l in f.loops:
            v = l.vert.co
            if abs(n.z) > 0.7:
                l[uv_layer].uv = (v.x / (2 * radius) + 0.5, v.y / (2 * radius) + 0.5)
            else:
                u = (math.atan2(v.y, v.x) / (2 * math.pi)) + 0.5
                w = v.z / max(depth, 1e-4) + 0.5
                l[uv_layer].uv = (u, w)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for p in mesh.polygons:
        # Smooth curved barrel wall, keep flat machined top/bottom caps razor-flat!
        p.use_smooth = abs(p.normal.z) < 0.55
    obj = bpy.data.objects.new(name, mesh)
    obj.location = loc
    obj.rotation_euler = rot
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def add_uv_plane(
    name: str,
    width: float,
    height: float,
    loc: Tuple[float, float, float],
    col: bpy.types.Collection,
    mat: bpy.types.Material,
    rot: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> bpy.types.Object:
    bm = bmesh.new()
    hw, hh = width * 0.5, height * 0.5
    v0 = bm.verts.new((-hw, -hh, 0.0))
    v1 = bm.verts.new((hw, -hh, 0.0))
    v2 = bm.verts.new((hw, hh, 0.0))
    v3 = bm.verts.new((-hw, hh, 0.0))
    f = bm.faces.new((v0, v1, v2, v3))
    uv_layer = bm.loops.layers.uv.new("UVMap")
    uvs = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    for loop, uv in zip(f.loops, uvs):
        loop[uv_layer].uv = uv
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    obj.location = loc
    obj.rotation_euler = rot
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def add_uv_disk(
    name: str,
    radius: float,
    loc: Tuple[float, float, float],
    col: bpy.types.Collection,
    mat: bpy.types.Material,
    verts: int = 36,
    rot: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> bpy.types.Object:
    bm = bmesh.new()
    bmesh.ops.create_circle(bm, cap_ends=True, cap_tris=False, segments=verts, radius=radius)
    uv_layer = bm.loops.layers.uv.new("UVMap")
    for f in bm.faces:
        for l in f.loops:
            v = l.vert.co
            l[uv_layer].uv = (v.x / (2.0 * radius) + 0.5, v.y / (2.0 * radius) + 0.5)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    obj.location = loc
    obj.rotation_euler = rot
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def add_apriltag(name: str, tag_id: int, size: float, loc: Tuple[float, float, float], col: bpy.types.Collection, rot: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> bpy.types.Object:
    return add_uv_plane(name, size, size, loc, col, tag_mat(tag_id), rot=rot)


def add_tube_curve(
    name: str,
    points: List[Tuple[float, float, float]],
    radius: float,
    col: bpy.types.Collection,
    mat: bpy.types.Material,
) -> bpy.types.Object:
    cdata = bpy.data.curves.new(name=name, type="CURVE")
    cdata.dimensions = "3D"
    cdata.resolution_u = 16
    cdata.bevel_depth = radius
    cdata.bevel_resolution = 6
    cdata.use_fill_caps = True
    spline = cdata.splines.new("NURBS")
    spline.points.add(len(points) - 1)
    for i, (x, y, z) in enumerate(points):
        spline.points[i].co = (x, y, z, 1.0)
    spline.use_endpoint_u = True
    obj = bpy.data.objects.new(name, cdata)
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def add_strut(
    name: str,
    p0: Vector,
    p1: Vector,
    width: float,
    col: bpy.types.Collection,
    mat: bpy.types.Material,
    bevel: float = 0.0008,
) -> bpy.types.Object:
    delta = p1 - p0
    length = delta.length
    mid = (p0 + p1) * 0.5
    quat = Vector((0.0, 0.0, 1.0)).rotation_difference(delta.normalized())
    obj = add_box(name, (width, width, length), tuple(mid), col, mat, bevel=bevel, segments=1)
    obj.rotation_euler = quat.to_euler()
    return obj


def add_tslot_beam(
    name: str,
    w: float,
    d: float,
    length: float,
    loc: Tuple[float, float, float],
    col: bpy.types.Collection,
    mat_alu: bpy.types.Material,
    mat_slot: bpy.types.Material,
    rot: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> bpy.types.Object:
    """Visual T-slot aluminum extrusion with dark recessed slot channels along Z."""
    main = add_box(name, (w, d, length), loc, col, mat_alu, bevel=0.0018, segments=1, rot=rot)
    # Recessed dark stripe strips along all 4 sides to read crisply as Bosch Rexroth T-slot
    slot_w = min(w, d) * 0.23
    slot_t = 0.0014
    offsets = []
    if w >= 0.075:
        for sx in (-w * 0.25, w * 0.25):
            offsets.append(((sx, d * 0.5 - slot_t * 0.3, 0.0), (slot_w, slot_t, length - 0.002)))
            offsets.append(((sx, -d * 0.5 + slot_t * 0.3, 0.0), (slot_w, slot_t, length - 0.002)))
    else:
        offsets.append(((0.0, d * 0.5 - slot_t * 0.3, 0.0), (slot_w, slot_t, length - 0.002)))
        offsets.append(((0.0, -d * 0.5 + slot_t * 0.3, 0.0), (slot_w, slot_t, length - 0.002)))
    if d >= 0.075:
        for sy in (-d * 0.25, d * 0.25):
            offsets.append(((w * 0.5 - slot_t * 0.3, sy, 0.0), (slot_t, slot_w, length - 0.002)))
            offsets.append(((-w * 0.5 + slot_t * 0.3, sy, 0.0), (slot_t, slot_w, length - 0.002)))
    else:
        offsets.append(((w * 0.5 - slot_t * 0.3, 0.0, 0.0), (slot_t, slot_w, length - 0.002)))
        offsets.append(((-w * 0.5 + slot_t * 0.3, 0.0, 0.0), (slot_t, slot_w, length - 0.002)))
    for i, (off, sz) in enumerate(offsets):
        s = add_box(f"{name}_slot_{i}", sz, off, col, mat_slot, bevel=0.0, box_uv=False)
        s.parent = main
    return main


def add_rounded_capsule_tank(
    name: str,
    radius: float,
    total_len: float,
    loc: Tuple[float, float, float],
    col: bpy.types.Collection,
    mat_carbon: bpy.types.Material,
    mat_liner: bpy.types.Material,
    rot: Tuple[float, float, float] = (0.0, math.pi / 2, 0.0),
) -> bpy.types.Object:
    """0.35 L carbon-wrapped HPA cylinder with domed ends & neck boss (along local Z)."""
    cyl_len = max(0.02, total_len - 2.0 * radius)
    parent = add_cylinder(name, radius, cyl_len, loc, col, mat_carbon, verts=36, rot=rot, bevel=0.0)
    for sign, tag in ((-1, "aft"), (1, "fwd")):
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=radius)
        # Keep hemisphere
        drop = [v for v in bm.verts if (v.co.z * sign) < -1e-4]
        bmesh.ops.delete(bm, geom=drop, context="VERTS")
        uv_layer = bm.loops.layers.uv.new("UVMap")
        for f in bm.faces:
            for l in f.loops:
                v = l.vert.co
                l[uv_layer].uv = (math.atan2(v.y, v.x) / (2 * math.pi) + 0.5, abs(v.z) / radius)
        mesh = bpy.data.meshes.new(f"{name}_{tag}_dome")
        bm.to_mesh(mesh)
        bm.free()
        for p in mesh.polygons:
            p.use_smooth = True
        dome = bpy.data.objects.new(f"{name}_{tag}_dome", mesh)
        dome.location = (0.0, 0.0, sign * cyl_len * 0.5)
        dome.data.materials.append(mat_carbon)
        col.objects.link(dome)
        dome.parent = parent

    # Aluminum neck collar on +Z end
    collar = add_cylinder(f"{name}_neck", radius * 0.38, 0.018, (0.0, 0.0, total_len * 0.5 + 0.002), col, mat_liner, verts=24)
    collar.parent = parent
    return parent


def add_new_way_s102501(
    prefix: str,
    xy: Tuple[float, float],
    col: bpy.types.Collection,
    mats: Dict[str, bpy.types.Material],
    port_angle_rad: float = 0.0,
) -> bpy.types.Object:
    """Exact New Way S102501 (Rev F Dwg) + S8013B06 (M10x0.75) + S8013H03 (M16x2.0) + SMC KQ2L04-M3G.
    Bottom porous carbon face sits at Z = 0.000 (nominal fly height 5 um).
    Sled 6061-T6 baseplate underside meets jam nut / S8013H03 flange cleanly at Z = 0.027 m.
    """
    x, y = xy
    # 1. Exact revolved lathe profile for S102501 housing (OD 25.0 x H 13.0 mm, bottom chamfer 1.52x45°, top lip R6.5 pocket)
    bm = bmesh.new()
    prof = [
        (0.0100, 0.0000),   # bottom inner (outside Ø23.19 carbon face recess)
        (0.01098, 0.0000),  # 25.0 - 2*1.52 = 21.96 mm chamfer start (approx w/ 0.01098 r)
        (0.01250, 0.00152), # 1.52 mm x 45° bottom outer chamfer (Rev F!)
        (0.01250, 0.01250), # outer Ø25.0 anodized aluminum wall
        (0.01200, 0.01300), # slight 0.5 mm top edge break
        (0.00648, 0.01300), # inner socket rim around R6.5 ball opening
        (0.00648, 0.01100), # socket wall throat
        (0.00001, 0.00701), # R6.5 socket floor at exact 7.01 mm from bottom face (Rev F!)
    ]
    segs = 36
    rings = []
    for r, z in prof:
        rings.append([bm.verts.new((r * math.cos(2 * math.pi * i / segs), r * math.sin(2 * math.pi * i / segs), z)) for i in range(segs)])
    for ri in range(len(rings) - 1):
        for i in range(segs):
            j = (i + 1) % segs
            bm.faces.new((rings[ri][i], rings[ri][j], rings[ri + 1][j], rings[ri + 1][i]))
    bm.faces.new(list(reversed(rings[0])))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    hmesh = bpy.data.meshes.new(f"{prefix}_housing")
    bm.to_mesh(hmesh)
    bm.free()
    for p in hmesh.polygons:
        p.use_smooth = abs(p.normal.z) < 0.55
    body = bpy.data.objects.new(f"{prefix}_housing", hmesh)
    body.location = (x, y, 0.0)
    body.data.materials.append(mats["alu_dark"])
    col.objects.link(body)

    # 2. Porous carbon face Ø23.19 mm (0.91" Rev F!) recessed flush at Z = 0.000..0.0010
    face = add_cylinder(f"{prefix}_carbon_face", 0.011595, 0.0010, (0.0, 0.0, 0.0005), col, mats["carbon_porous"], verts=36)
    face.parent = body
    # Silver anodized chamfer contrast ring
    ring = add_cylinder(f"{prefix}_rim", 0.01255, 0.0008, (0.0, 0.0, 0.0022), col, mats["alu_silver"], verts=36)
    ring.parent = body

    # 3. M3x0.5 spotface boss @ z = 6.63 mm (Rev F!) + SMC KQ2L04-M3G Male Elbow (H=7, L1=15.4, L2=14.3, Ø8.2 collar)
    ca, sa = math.cos(port_angle_rad), math.sin(port_angle_rad)
    spot = add_cylinder(f"{prefix}_port_spotface", 0.00258, 0.0014, (ca * 0.0124, sa * 0.0124, 0.00663), col, mats["alu_silver"], verts=16, rot=(0.0, math.pi / 2, port_angle_rad))
    spot.parent = body
    # 7 mm brass hex base (across flats = 7 mm -> circumradius ~4.04 mm)
    elbow_hex = add_cylinder(f"{prefix}_elbow_hex", 0.00404, 0.0042, (ca * 0.0148, sa * 0.0148, 0.00663), col, mats["brass"], verts=6, rot=(0.0, math.pi / 2, port_angle_rad))
    elbow_hex.parent = body
    # Elbow PBT body extending outward to L2 = 14.3 mm from port face center, then turning UP to L1 = 15.4 mm
    elbow_arm = add_cylinder(f"{prefix}_elbow_body", 0.0035, 0.0095, (ca * 0.0195, sa * 0.0195, 0.00663), col, mats["pla_charcoal"], verts=16, rot=(0.0, math.pi / 2, port_angle_rad))
    elbow_arm.parent = body
    elbow_vert = add_cylinder(f"{prefix}_elbow_stem", 0.0035, 0.0120, (ca * 0.0240, sa * 0.0240, 0.0120), col, mats["pla_charcoal"], verts=16)
    elbow_vert.parent = body
    # Blue SMC Ø8.2 mm push-in release collar for Ø4 mm OD PU tubing
    elbow_col = add_cylinder(f"{prefix}_elbow_collar", 0.0041, 0.0028, (ca * 0.0240, sa * 0.0240, 0.0185), col, mats["pu_tube_blue"], verts=20)
    elbow_col.parent = body

    # 4. New Way S8013B06 Round-End Ball Mounting Screw (Ø13 mm ball centered at exact Z = 7.01 + 6.50 = 13.51 mm!)
    bm_b = bmesh.new()
    bmesh.ops.create_uvsphere(bm_b, u_segments=24, v_segments=14, radius=0.0065)
    mesh_b = bpy.data.meshes.new(f"{prefix}_S8013B06_ball")
    bm_b.to_mesh(mesh_b)
    bm_b.free()
    for p in mesh_b.polygons:
        p.use_smooth = True
    ball = bpy.data.objects.new(f"{prefix}_S8013B06_ball", mesh_b)
    ball.location = (0.0, 0.0, 0.01351)
    ball.data.materials.append(mats["chrome"])
    col.objects.link(ball)
    ball.parent = body

    # M10x0.75 threaded 416 SS shaft rising through Z = 27.0 mm plate + top nut
    shaft = add_cylinder(f"{prefix}_S8013B06_shaft", 0.0050, 0.024, (0.0, 0.0, 0.0275), col, mats["steel"], verts=24)
    shaft.parent = body
    # 2.3 mm washer right under jam nut (Z = 20.4..22.7 mm)
    washer = add_cylinder(f"{prefix}_S8013B06_washer", 0.0095, 0.0023, (0.0, 0.0, 0.02155), col, mats["steel"], verts=24)
    washer.parent = body
    # 16 mm hex across flats jam nut, 4.3 mm thick (Z = 22.7..27.0 mm, flush against plate underside!)
    jam_nut = add_cylinder(f"{prefix}_S8013B06_jamnut", 0.00924, 0.0043, (0.0, 0.0, 0.02485), col, mats["brass"], verts=6)
    jam_nut.parent = body
    # New Way S8013H03 M10x0.75 ID / M16x2.0 OD nut housing flange seated inside 6061-T6 plate (Z = 27.0..35.0 mm)
    nut_hsg = add_cylinder(f"{prefix}_S8013H03_housing", 0.0095, 0.010, (0.0, 0.0, 0.0315), col, mats["alu_dark"], verts=24)
    nut_hsg.parent = body
    # Top lock hex cap on deck side
    top_hex = add_cylinder(f"{prefix}_S8013B06_topnut", 0.0086, 0.0043, (0.0, 0.0, 0.0372), col, mats["steel"], verts=6)
    top_hex.parent = body
    return body


# ---------------------------------------------------------------------------
# Sub-Assembly Builders
# ---------------------------------------------------------------------------
def build_table_and_stand(col: bpy.types.Collection, mats: Dict[str, bpy.types.Material]) -> None:
    # 1. Grade 0 black granite plate (1000x800x100 mm, top usable at Z=0.000)
    add_box(
        "Granite_Plate_Grade0",
        (TABLE_W, TABLE_D, TABLE_T),
        (TABLE_W * 0.5, TABLE_D * 0.5, -TABLE_T * 0.5),
        col,
        mats["granite"],
        bevel=0.0025,
        segments=2,
    )

    # INSIZE nameplate decal on front vertical granite face
    add_uv_plane(
        "INSIZE_Nameplate",
        0.180,
        0.056,
        (0.500, -0.0006, -0.050),
        col,
        mats["insize_decal"],
        rot=(math.pi / 2, 0.0, 0.0),
    )

    # 2. Closed-cell EPDM foam perimeter bumper (20 x 25 mm)
    # Raised to Z = 0.0155..0.0405 so the 8 mm 6061-T6 baseplate (Z=27..35 mm) takes bumper impacts — NOT the S102501 bearings!
    bw, bh = 0.020, 0.025
    bz = 0.028
    add_box("EPDM_Bumper_Front", (TABLE_W + 2 * bw, bw, bh), (TABLE_W * 0.5, -bw * 0.5, bz), col, mats["epdm"], bevel=0.003)
    add_box("EPDM_Bumper_Rear", (TABLE_W + 2 * bw, bw, bh), (TABLE_W * 0.5, TABLE_D + bw * 0.5, bz), col, mats["epdm"], bevel=0.003)
    add_box("EPDM_Bumper_Left", (bw, TABLE_D, bh), (-bw * 0.5, TABLE_D * 0.5, bz), col, mats["epdm"], bevel=0.003)
    add_box("EPDM_Bumper_Right", (bw, TABLE_D, bh), (TABLE_W + bw * 0.5, TABLE_D * 0.5, bz), col, mats["epdm"], bevel=0.003)

    # 3. 4 corner matte AprilTags (IDs 0..3, 50x50 mm)
    tag_corners = [
        (0, 0.042, 0.042),
        (1, 0.958, 0.042),
        (2, 0.958, 0.758),
        (3, 0.042, 0.758),
    ]
    for tid, tx, ty in tag_corners:
        add_apriltag(f"AprilTag_Corner_{tid:02d}", tid, 0.050, (tx, ty, 0.0004), col)

    # 4. Bosch Rexroth 45x90 T-slot extruded aluminum stand (Z = -0.100 to -0.710)
    # Kinematic 3-point leg triangle + rigid upper rectangular support frame
    top_z = -0.145
    # Upper support rails (directly under granite plate)
    add_tslot_beam("Stand_Top_Front", 0.045, 0.090, 0.900, (0.500, 0.110, top_z), col, mats["alu_clear"], mats["alu_dark"], rot=(0.0, math.pi / 2, 0.0))
    add_tslot_beam("Stand_Top_Rear", 0.045, 0.090, 0.900, (0.500, 0.690, top_z), col, mats["alu_clear"], mats["alu_dark"], rot=(0.0, math.pi / 2, 0.0))
    add_tslot_beam("Stand_Top_Left", 0.045, 0.090, 0.580, (0.095, 0.400, top_z), col, mats["alu_clear"], mats["alu_dark"], rot=(math.pi / 2, 0.0, 0.0))
    add_tslot_beam("Stand_Top_Right", 0.045, 0.090, 0.580, (0.905, 0.400, top_z), col, mats["alu_clear"], mats["alu_dark"], rot=(math.pi / 2, 0.0, 0.0))

    # 3 kinematic legs directly aligned with the 3 M16x1.0 leveling jacks
    legs_xy = [
        ("FL", 0.095, 0.110),
        ("FR", 0.905, 0.110),
        ("RC", 0.500, 0.690),
    ]
    leg_top, leg_bot = -0.100, -0.705
    leg_len = leg_top - leg_bot
    leg_zc = (leg_top + leg_bot) * 0.5
    for label, lx, ly in legs_xy:
        add_tslot_beam(f"Stand_Leg_{label}", 0.045, 0.090, leg_len, (lx, ly, leg_zc), col, mats["alu_clear"], mats["alu_dark"])
        # Rubber isolation mounting puck between granite and stand top
        add_cylinder(f"Stand_MountPad_{label}", 0.032, 0.012, (lx, ly, -0.106), col, mats["rubber_pad"], verts=24)
        # M16x1.0 threaded leveling jack, hex jam nuts, and Ø70 mm elastomeric foot
        add_cylinder(f"LevelJack_Shaft_{label}", 0.0085, 0.056, (lx, ly, -0.733), col, mats["steel"], verts=16)
        add_cylinder(f"LevelJack_HexNutTop_{label}", 0.016, 0.010, (lx, ly, -0.713), col, mats["brass"], verts=6)
        add_cylinder(f"LevelJack_HexNutBot_{label}", 0.016, 0.010, (lx, ly, -0.742), col, mats["brass"], verts=6)
        add_cylinder(f"LevelJack_Foot_{label}", 0.035, 0.016, (lx, ly, -0.764), col, mats["alu_dark"], verts=28, bevel=0.002)
        add_cylinder(f"LevelJack_VibPad_{label}", 0.036, 0.008, (lx, ly, -0.776), col, mats["rubber_pad"], verts=28)

    # Lower triangular bracing between the 3 kinematic legs (Z = -0.580)
    p_fl = Vector((0.095, 0.110, -0.580))
    p_fr = Vector((0.905, 0.110, -0.580))
    p_rc = Vector((0.500, 0.690, -0.580))
    add_strut("Stand_Brace_Front", p_fl, p_fr, 0.045, col, mats["alu_clear"], bevel=0.0015)
    add_strut("Stand_Brace_Left", p_fl, p_rc, 0.045, col, mats["alu_clear"], bevel=0.0015)
    add_strut("Stand_Brace_Right", p_fr, p_rc, 0.045, col, mats["alu_clear"], bevel=0.0015)

    # Rear corner vertical stub braces (subtle under-granite stability brackets)
    for sx, lbl in ((0.095, "RL"), (0.905, "RR")):
        add_box(f"Stand_CornerCap_{lbl}", (0.062, 0.062, 0.012), (sx, 0.690, -0.106), col, mats["rubber_pad"], bevel=0.002)

    # 5. Low-profile 3D-printed edge-cradle cassettes for upright solar wings
    for cname in ("solar_left", "solar_right"):
        pos = SPECIMEN_POS[cname]
        yaw = math.radians(SPECIMEN_YAW_DEG[cname])
        cr = bpy.data.objects.new(f"Cassette_{cname}", None)
        cr.location = (pos.x, pos.y, 0.0)
        cr.rotation_euler = (0.0, 0.0, yaw)
        col.objects.link(cr)
        # Base mounting flange (outside panel foot footprint, bottom at Z=0)
        for sx, lbl in ((-1, "L"), (1, "R")):
            # Low side cheek + flared foot (inner face at x = +-0.021 -> 5.0 mm/side clearance around 32 mm solar foot!)
            fl = add_box(f"Cassette_{cname}_Foot_{lbl}", (0.012, 0.118, 0.004), (sx * 0.027, 0.0, 0.002), col, mats["pla_charcoal"], bevel=0.0008)
            fl.parent = cr
            # Inner guide wall rising to Z=0.018 m (matches spec/staride_ssot.yaml!)
            w = add_box(f"Cassette_{cname}_Wall_{lbl}", (0.006, 0.096, 0.018), (sx * 0.024, 0.0, 0.009), col, mats["alu_blue"], bevel=0.0012)
            w.parent = cr
        # Front/rear end stops (keep 4 mm clearance around 120 mm panel Y extent)
        for sy, lbl in ((-1, "F"), (1, "B")):
            es = add_box(f"Cassette_{cname}_Stop_{lbl}", (0.036, 0.006, 0.016), (0.0, sy * 0.067, 0.008), col, mats["pla_charcoal"], bevel=0.0008)
            es.parent = cr


def build_gantry_vision_edge(col: bpy.types.Collection, mats: Dict[str, bpy.types.Material]) -> None:
    # Floor-standing decoupled 4040 aluminum gantry (x in [-0.04, 1.04], y in [-0.04, 0.84], z = -0.78 to 1.20)
    gx0, gx1 = -0.040, 1.040
    gy0, gy1 = -0.040, 0.840
    gz_top = 1.200
    col_len = gz_top - FLOOR_Z
    col_zc = (gz_top + FLOOR_Z) * 0.5
    p_sz = 0.040

    corners = [("FL", gx0, gy0), ("FR", gx1, gy0), ("RL", gx0, gy1), ("RR", gx1, gy1)]
    for lbl, cx, cy in corners:
        add_tslot_beam(f"Gantry_Col_{lbl}", p_sz, p_sz, col_len, (cx, cy, col_zc), col, mats["alu_dark"], mats["alu_silver"])
        # Floor anchor steel plate
        add_box(f"Gantry_BasePlate_{lbl}", (0.096, 0.096, 0.008), (cx, cy, FLOOR_Z + 0.004), col, mats["steel"], bevel=0.0015)

    # Top perimeter ring at Z = 1.200
    span_x = gx1 - gx0 + p_sz
    span_y = gy1 - gy0 - p_sz
    add_tslot_beam("Gantry_Top_Front", p_sz, p_sz, span_x, (0.500, gy0, gz_top), col, mats["alu_dark"], mats["alu_silver"], rot=(0.0, math.pi / 2, 0.0))
    add_tslot_beam("Gantry_Top_Rear", p_sz, p_sz, span_x, (0.500, gy1, gz_top), col, mats["alu_dark"], mats["alu_silver"], rot=(0.0, math.pi / 2, 0.0))
    add_tslot_beam("Gantry_Top_Left", p_sz, p_sz, span_y, (gx0, 0.400, gz_top), col, mats["alu_dark"], mats["alu_silver"], rot=(math.pi / 2, 0.0, 0.0))
    add_tslot_beam("Gantry_Top_Right", p_sz, p_sz, span_y, (gx1, 0.400, gz_top), col, mats["alu_dark"], mats["alu_silver"], rot=(math.pi / 2, 0.0, 0.0))

    # Central camera cross-beam at Y = 0.400, Z = 1.200
    add_tslot_beam("Gantry_CrossBeam_Cam", p_sz, p_sz, span_x - 0.08, (0.500, 0.400, gz_top), col, mats["alu_dark"], mats["alu_silver"], rot=(0.0, math.pi / 2, 0.0))

    # Lower decoupled bracing (rear + sides at Z = -0.640)
    add_tslot_beam("Gantry_Low_Rear", p_sz, p_sz, span_x - 0.08, (0.500, gy1, -0.640), col, mats["alu_dark"], mats["alu_silver"], rot=(0.0, math.pi / 2, 0.0))
    add_tslot_beam("Gantry_Low_Left", p_sz, p_sz, span_y, (gx0, 0.400, -0.640), col, mats["alu_dark"], mats["alu_silver"], rot=(math.pi / 2, 0.0, 0.0))
    add_tslot_beam("Gantry_Low_Right", p_sz, p_sz, span_y, (gx1, 0.400, -0.640), col, mats["alu_dark"], mats["alu_silver"], rot=(math.pi / 2, 0.0, 0.0))

    # Corner gusset brackets (4 top corners)
    for lbl, cx, cy, sx, sy in [
        ("FL", gx0, gy0, 1, 1), ("FR", gx1, gy0, -1, 1),
        ("RL", gx0, gy1, 1, -1), ("RR", gx1, gy1, -1, -1),
    ]:
        add_box(f"Gantry_GussetX_{lbl}", (0.042, 0.038, 0.042), (cx + sx * 0.040, cy, gz_top - 0.040), col, mats["alu_silver"], bevel=0.002)
        add_box(f"Gantry_GussetY_{lbl}", (0.038, 0.042, 0.042), (cx, cy + sy * 0.040, gz_top - 0.040), col, mats["alu_silver"], bevel=0.002)

    # Overhead FLIR Blackfly S BFS-U3-13Y3M-C + Edmund Optics 6 mm C-Mount Lens
    cam_mount = add_box("Cam_Bracket", (0.056, 0.056, 0.008), (0.500, 0.400, 1.176), col, mats["alu_silver"], bevel=0.0015)
    cam_body = add_box("FLIR_BlackflyS_Body", (0.029, 0.029, 0.030), (0.500, 0.400, 1.157), col, mats["alu_dark"], bevel=0.002)
    add_box("FLIR_StatusLED", (0.005, 0.002, 0.004), (0.500, 0.385, 1.162), col, mats["led_blue"])
    add_cylinder("Lens_6mm_Collar", 0.014, 0.012, (0.500, 0.400, 1.136), col, mats["alu_dark"], verts=28)
    add_cylinder("Lens_6mm_Barrel", 0.018, 0.037, (0.500, 0.400, 1.112), col, mats["alu_dark"], verts=32, bevel=0.0012)
    add_cylinder("Lens_6mm_FocusRing", 0.0186, 0.010, (0.500, 0.400, 1.106), col, mats["alu_silver"], verts=32)
    add_cylinder("Lens_6mm_Glass", 0.014, 0.002, (0.500, 0.400, 1.093), col, mats["lens_glass"], verts=28)

    # 2x CCS LDL2 5000K Polarized LED Bar Lights (front & rear, angled inward)
    for lbl, ly, tilt in (("Front", 0.105, -0.26), ("Rear", 0.695, 0.26)):
        bar = add_box(f"LED_Bar_{lbl}", (0.560, 0.032, 0.024), (0.500, ly, 1.148), col, mats["alu_dark"], bevel=0.002, rot=(tilt, 0.0, 0.0))
        diff = add_box(f"LED_Diffuser_{lbl}", (0.540, 0.022, 0.004), (0.0, 0.0, -0.011), col, mats["led_white"])
        diff.parent = bar
        for bx in (-0.23, 0.23):
            brkt = add_box(f"LED_Mount_{lbl}_{bx:+.2f}", (0.014, 0.022, 0.048), (0.500 + bx, ly, 1.178), col, mats["alu_silver"], bevel=0.001)

    # Edge Electronics Side Bracket on Front-Right Gantry Leg (outside granite table!)
    add_box("Edge_Bracket_Shelf", (0.175, 0.160, 0.006), (1.132, 0.035, -0.140), col, mats["alu_dark"], bevel=0.0015)
    add_strut("Edge_Bracket_Brace", Vector((1.055, -0.020, -0.230)), Vector((1.160, -0.020, -0.143)), 0.016, col, mats["alu_silver"])

    # ASUS/Intel NUC13ANHi5 Mini-PC (117 x 112 x 54 mm)
    nuc = add_box("Edge_NUC13_Body", (0.117, 0.112, 0.054), (1.132, 0.048, -0.110), col, mats["alu_dark"], bevel=0.004, segments=2)
    add_box("Edge_NUC13_TopCap", (0.113, 0.108, 0.004), (0.0, 0.0, 0.026), col, mats["pla_charcoal"], bevel=0.0015).parent = nuc
    add_box("Edge_NUC13_PowerLED", (0.012, 0.002, 0.004), (-0.038, -0.0565, -0.006), col, mats["led_blue"]).parent = nuc
    for px in (-0.010, 0.012, 0.032):
        add_box(f"Edge_NUC13_USB_{px:+.3f}", (0.012, 0.003, 0.006), (px, -0.056, -0.008), col, mats["alu_blue"]).parent = nuc

    # Schneider Electric XB4BS8442 E-Stop Enclosure + Ø40 mm Red Mushroom Head
    es_box = add_box("EStop_Enclosure", (0.072, 0.072, 0.054), (1.132, -0.012, -0.042), col, mats["estop_yellow"], bevel=0.004, segments=2)
    add_uv_plane("EStop_CollarDecal", 0.058, 0.058, (0.0, -0.0366, 0.0), col, mats["estop_plate"], rot=(math.pi / 2, 0.0, 0.0)).parent = es_box
    add_cylinder("EStop_ChromeBezel", 0.016, 0.010, (0.0, -0.040, 0.0), col, mats["chrome"], verts=28, rot=(math.pi / 2, 0.0, 0.0)).parent = es_box
    add_cylinder("EStop_Stem", 0.010, 0.022, (0.0, -0.050, 0.0), col, mats["alu_dark"], verts=24, rot=(math.pi / 2, 0.0, 0.0)).parent = es_box
    add_cylinder("EStop_MushroomHead", 0.020, 0.018, (0.0, -0.062, 0.0), col, mats["estop_red"], verts=32, rot=(math.pi / 2, 0.0, 0.0), bevel=0.006).parent = es_box


def build_robot_base_sled(col: bpy.types.Collection, mats: Dict[str, bpy.types.Material], origin: Vector) -> bpy.types.Object:
    """Build Robot Base Sled centered at `origin` with bottom of air bearings at origin.z.
    Returns an Empty parent object so it can be moved or exported at local (0,0,0).
    """
    root = bpy.data.objects.new("Robot_Sled_Root", None)
    root.location = origin
    col.objects.link(root)

    def attach(obj: bpy.types.Object) -> bpy.types.Object:
        obj.parent = root
        return obj

    # 1. 3x New Way S102501 air bearings (R_tripod = 125 mm equilateral)
    pads = [
        ("RobotPad_A", (0.0, 0.125), -math.pi / 2),
        ("RobotPad_B", (-0.10825, -0.0625), 0.35),
        ("RobotPad_C", (0.10825, -0.0625), math.pi - 0.35),
    ]
    for name, xy, ang in pads:
        attach(add_new_way_s102501(name, xy, col, mats, port_angle_rad=ang))

    # 2. CNC 6061-T6 Baseplate (300 x 220 x 8 mm, Z = 0.027..0.035) + beefed 46 mm Pad A ear (R23 mm around M16x2.0 S8013H03!)
    dz = PLATE_DZ
    attach(add_box("RobotSled_BasePlate", (0.300, 0.220, 0.008), (0.0, 0.0, 0.022 + dz), col, mats["alu_clear"], bevel=0.0018))
    attach(add_box("RobotSled_PadAEar_Stem", (0.046, 0.034, 0.008), (0.0, 0.110, 0.022 + dz), col, mats["alu_clear"], bevel=0.0014))
    attach(add_cylinder("RobotSled_PadAEar_Tip", 0.023, 0.008, (0.0, 0.125, 0.022 + dz), col, mats["alu_clear"], verts=32, bevel=0.0012))

    # 3. C36000 brass ballast slugs near Pads B and C (counterweight XY CoM!)
    attach(add_cylinder("RobotSled_BrassBallast_B", 0.020, 0.022, (-0.118, -0.016, 0.037 + dz), col, mats["brass"], verts=32, bevel=0.0015))
    attach(add_cylinder("RobotSled_BrassBallast_C", 0.020, 0.022, (0.118, -0.016, 0.037 + dz), col, mats["brass"], verts=32, bevel=0.0015))
    attach(add_cylinder("RobotSled_BallastBolt_B", 0.0045, 0.004, (-0.118, -0.016, 0.049 + dz), col, mats["steel"], verts=6))
    attach(add_cylinder("RobotSled_BallastBolt_C", 0.0045, 0.004, (0.118, -0.016, 0.049 + dz), col, mats["steel"], verts=6))

    # 4. 0.35 L 300-bar carbon-wrapped HPA cylinder (Ø58 x 235 mm) along X at rear y=-0.072
    attach(add_rounded_capsule_tank("RobotSled_HPA_Tank", 0.029, 0.228, (-0.010, -0.072, 0.061 + dz), col, mats["carbon_weave"], mats["alu_silver"], rot=(0.0, math.pi / 2, 0.0)))
    # Dual machined aluminum saddle cradles
    for cx in (-0.070, 0.050):
        attach(add_box(f"RobotSled_TankCradle_{cx:+.2f}", (0.014, 0.062, 0.028), (cx, -0.072, 0.040 + dz), col, mats["alu_dark"], bevel=0.0015))
        attach(add_cylinder(f"RobotSled_TankStrap_{cx:+.2f}", 0.0308, 0.010, (cx, -0.072, 0.061 + dz), col, mats["alu_blue"], verts=32, rot=(0.0, math.pi / 2, 0.0)))

    # 5. Dual-stage HPA regulator + pressure gauge dial (0-10 bar) + Festo 5 um filter bowl + 3-way brass manifold
    attach(add_cylinder("RobotSled_RegStage1", 0.013, 0.032, (0.118, -0.072, 0.061 + dz), col, mats["alu_dark"], verts=24, rot=(0.0, math.pi / 2, 0.0)))
    attach(add_box("RobotSled_RegStage2", (0.028, 0.032, 0.030), (0.125, -0.045, 0.061 + dz), col, mats["alu_dark"], bevel=0.002))
    # Pressure gauge dial: crisp circular face right-side-up facing outward (+X)
    gauge_body = add_cylinder("RobotSled_GaugeBody", 0.016, 0.012, (0.145, -0.045, 0.072 + dz), col, mats["steel"], verts=36, rot=(0.0, math.pi / 2, -0.20), bevel=0.0012)
    attach(gauge_body)
    gauge_face = add_uv_disk("RobotSled_GaugeDial", 0.0142, (0.0, 0.0, 0.0063), col, mats["gauge_dial"], verts=36, rot=(0.0, 0.0, math.pi / 2))
    gauge_face.parent = gauge_body

    # Festo MS4-LF-1/4-CRM 5 um filter with clear polycarbonate bowl
    attach(add_box("RobotSled_FestoHead", (0.032, 0.032, 0.016), (0.125, 0.022, 0.088 + dz), col, mats["alu_dark"], bevel=0.002))
    attach(add_cylinder("RobotSled_FestoFilterElem", 0.009, 0.028, (0.125, 0.022, 0.066 + dz), col, mats["brass"], verts=20))
    attach(add_cylinder("RobotSled_FestoBowl", 0.014, 0.042, (0.125, 0.022, 0.060 + dz), col, mats["pc_bowl"], verts=28, bevel=0.002))
    attach(add_cylinder("RobotSled_FestoDrain", 0.005, 0.010, (0.125, 0.022, 0.034 + dz), col, mats["alu_blue"], verts=16))

    # 3-way brass pneumatic manifold block + 3 push-in collars
    attach(add_box("RobotSled_Manifold", (0.024, 0.048, 0.018), (0.122, 0.072, 0.035 + dz), col, mats["brass"], bevel=0.0015))
    for my in (0.056, 0.072, 0.088):
        attach(add_cylinder(f"RobotSled_PushIn_{my:.3f}", 0.0042, 0.008, (0.110, my, 0.035 + dz), col, mats["alu_blue"], verts=16, rot=(0.0, math.pi / 2, 0.0)))

    # Blue PU Ø4 mm pneumatic tubing routing cleanly to SMC KQ2L04-M3G elbow push-in collars (z = 0.019 m)!
    attach(add_tube_curve("RobotSled_Tube_PadA", [(0.106, 0.088, 0.044), (0.072, 0.120, 0.042), (0.032, 0.120, 0.032), (0.010, 0.106, 0.025), (0.0, 0.101, 0.019)], 0.0020, col, mats["pu_tube_blue"]))
    attach(add_tube_curve("RobotSled_Tube_PadB", [(0.106, 0.072, 0.044), (0.020, 0.080, 0.041), (-0.060, 0.040, 0.038), (-0.082, -0.050, 0.030), (-0.0856, -0.0543, 0.019)], 0.0020, col, mats["pu_tube_blue"]))
    attach(add_tube_curve("RobotSled_Tube_PadC", [(0.106, 0.056, 0.044), (0.146, 0.048, 0.040), (0.140, -0.010, 0.032), (0.100, -0.050, 0.026), (0.0856, -0.0543, 0.019)], 0.0020, col, mats["pu_tube_blue"]))
    # Feed tube from Festo filter to manifold
    attach(add_tube_curve("RobotSled_Tube_Feed", [(0.125, 0.038, 0.082 + dz), (0.132, 0.058, 0.066 + dz), (0.124, 0.072, 0.044 + dz)], 0.0026, col, mats["pu_tube_blue"]))

    # 6. 12.8V 5Ah LiFePO4 battery pack (laid flat: 100 x 90 x 70 mm -> clears Z=0.121 deck!)
    bat = add_box("RobotSled_LiFePO4_Battery", (0.092, 0.098, 0.070), (-0.082, 0.026, 0.061 + dz), col, mats["battery_case"], bevel=0.004, segments=2)
    attach(bat)
    attach(add_uv_plane("RobotSled_BatteryLabel", 0.082, 0.042, (-0.082, 0.0755, 0.066 + dz), col, mats["battery_label"], rot=(-math.pi / 2, math.pi, 0.0)))
    attach(add_cylinder("RobotSled_BatTerm_Pos", 0.006, 0.008, (-0.110, 0.055, 0.098 + dz), col, mats["estop_red"], verts=16))
    attach(add_cylinder("RobotSled_BatTerm_Neg", 0.006, 0.008, (-0.054, 0.055, 0.098 + dz), col, mats["alu_dark"], verts=16))

    # 7. ESP32-S3 telemetry node enclosure (front-left)
    esp = add_box("RobotSled_ESP32_Box", (0.068, 0.034, 0.022), (-0.006, 0.078, 0.037 + dz), col, mats["pla_charcoal"], bevel=0.002)
    attach(esp)
    attach(add_box("RobotSled_ESP32_PCB", (0.060, 0.024, 0.002), (-0.006, 0.078, 0.0485 + dz), col, mats["pcb_green"]))
    attach(add_box("RobotSled_ESP32_LED", (0.004, 0.004, 0.002), (0.016, 0.078, 0.050 + dz), col, mats["led_green"]))
    attach(add_cylinder("RobotSled_ESP32_Antenna", 0.0032, 0.034, (-0.030, 0.096, 0.056 + dz), col, mats["alu_dark"], verts=16))

    # 8. Open structural standoffs & CNC top deck (Z = 0.121..0.129) so internals stay clearly visible!
    standoffs = [(-0.105, -0.068), (0.105, -0.068), (-0.105, 0.068), (0.105, 0.068)]
    for i, (sx, sy) in enumerate(standoffs):
        attach(add_cylinder(f"RobotSled_Standoff_{i}", 0.0065, 0.086, (sx, sy, 0.069 + dz), col, mats["alu_silver"], verts=6))
    attach(add_box("RobotSled_TopDeck", (0.240, 0.160, 0.008), (0.0, 0.0, 0.116 + dz), col, mats["alu_dark"], bevel=0.0018))

    # 9. AprilTags 10, 11, 12 on Top Deck (40 x 40 mm, clear of SO-101 base footprint)
    attach(add_apriltag("AprilTag_Robot_10", 10, 0.038, (-0.088, 0.048, 0.1204 + dz), col))
    attach(add_apriltag("AprilTag_Robot_11", 11, 0.038, (0.088, 0.048, 0.1204 + dz), col))
    attach(add_apriltag("AprilTag_Robot_12", 12, 0.038, (0.088, -0.048, 0.1204 + dz), col))
    return root


def build_target_sled_and_rail(col: bpy.types.Collection, mats: Dict[str, bpy.types.Material], origin: Vector) -> Tuple[bpy.types.Object, List[bpy.types.Object]]:
    """Build Target Sled + 340 mm V-groove rail centered at `origin`."""
    root = bpy.data.objects.new("Target_Sled_Root", None)
    root.location = origin
    col.objects.link(root)
    rail_parts: List[bpy.types.Object] = []

    def attach(obj: bpy.types.Object, is_rail: bool = False) -> bpy.types.Object:
        obj.parent = root
        if is_rail:
            rail_parts.append(obj)
        return obj

    # 1. 3x New Way S102501 air bearings flush inside 340 x 140 mm plate
    pads = [
        ("TargetPad_A", (0.0, 0.050), -math.pi / 2),
        ("TargetPad_B", (-0.130, -0.050), 0.35),
        ("TargetPad_C", (0.130, -0.050), math.pi - 0.35),
    ]
    for name, xy, ang in pads:
        attach(add_new_way_s102501(name, xy, col, mats, port_angle_rad=ang))

    # 2. CNC 6061-T6 Baseplate (340 x 140 x 8 mm, Z = 0.027..0.035)
    dz = PLATE_DZ
    attach(add_box("TargetSled_BasePlate", (0.340, 0.140, 0.008), (0.0, 0.0, 0.022 + dz), col, mats["alu_clear"], bevel=0.0018))

    # 3. Low risers & top deck (Z = 0.069..0.077)
    for i, (sx, sy) in enumerate([(-0.150, -0.052), (0.150, -0.052), (-0.150, 0.052), (0.150, 0.052)]):
        attach(add_cylinder(f"TargetSled_Standoff_{i}", 0.006, 0.034, (sx, sy, 0.043 + dz), col, mats["alu_silver"], verts=6))
    attach(add_box("TargetSled_TopDeck", (0.340, 0.140, 0.008), (0.0, 0.0, 0.064 + dz), col, mats["alu_dark"], bevel=0.0018))

    # Mini onboard HPA tank, manifold, brass ballast & ESP32 tucked cleanly between plate & deck
    attach(add_rounded_capsule_tank("TargetSled_MiniHPA", 0.016, 0.140, (-0.065, 0.012, 0.043 + dz), col, mats["carbon_weave"], mats["alu_silver"], rot=(0.0, math.pi / 2, 0.0)))
    attach(add_box("TargetSled_Manifold", (0.034, 0.022, 0.014), (0.040, 0.010, 0.033 + dz), col, mats["brass"], bevel=0.001))
    attach(add_cylinder("TargetSled_BrassBallast", 0.018, 0.016, (0.095, 0.024, 0.034 + dz), col, mats["brass"], verts=28, bevel=0.0012))
    attach(add_box("TargetSled_ESP32", (0.062, 0.026, 0.016), (0.085, -0.020, 0.034 + dz), col, mats["pcb_green"], bevel=0.001))
    attach(add_box("TargetSled_ESP32_LED", (0.004, 0.004, 0.002), (0.106, -0.020, 0.043 + dz), col, mats["led_green"]))

    attach(add_tube_curve("TargetSled_Tube_A", [(0.040, 0.022, 0.033 + dz), (0.022, 0.044, 0.026 + dz), (0.0, 0.026, 0.019)], 0.0018, col, mats["pu_tube_blue"]))
    attach(add_tube_curve("TargetSled_Tube_B", [(0.024, 0.006, 0.033 + dz), (-0.040, -0.032, 0.028 + dz), (-0.107, -0.042, 0.019)], 0.0018, col, mats["pu_tube_blue"]))
    attach(add_tube_curve("TargetSled_Tube_C", [(0.056, 0.006, 0.033 + dz), (0.098, -0.036, 0.024 + dz), (0.107, -0.042, 0.019)], 0.0018, col, mats["pu_tube_blue"]))

    # 4. 340 mm Anodized 45-degree V-Groove Assembly Rail (front -Y edge, Z = 0.077..0.107)
    rail_y = -0.054
    rail_z0 = 0.068 + dz
    # Build custom V-groove extruded cross-section along X (340 mm)
    bm = bmesh.new()
    # Cross section in YZ plane: base 24 mm wide, 30 mm high, top 45-deg V-groove opening
    prof = [
        (-0.012, 0.000), (0.012, 0.000),
        (0.012, 0.024), (0.009, 0.030),
        (0.006, 0.030), (0.000, 0.021),
        (-0.006, 0.030), (-0.009, 0.030),
        (-0.012, 0.024),
    ]
    v_left = [bm.verts.new((-0.170, py, pz)) for py, pz in prof]
    v_right = [bm.verts.new((0.170, py, pz)) for py, pz in prof]
    n = len(prof)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((v_left[i], v_right[i], v_right[j], v_left[j]))
    bm.faces.new(list(reversed(v_left)))
    bm.faces.new(v_right)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new("Assembly_Rail_340mm")
    bm.to_mesh(mesh)
    bm.free()
    rail = bpy.data.objects.new("Assembly_Rail_340mm", mesh)
    rail.location = (0.0, rail_y, rail_z0)
    rail.data.materials.append(mats["alu_silver"])
    col.objects.link(rail)
    attach(rail, is_rail=True)

    # 4 indexed slot pockets (80 mm pitch), 4 K&J D41 N42 disc magnets (Ø6.35 x 1.59 mm), 4 green Hall PCBs
    for i, sx in enumerate((-0.120, -0.040, 0.040, 0.120)):
        attach(add_box(f"Rail_SlotPocket_{i}", (0.032, 0.018, 0.004), (sx, rail_y, rail_z0 + 0.0285), col, mats["alu_dark"], bevel=0.0006), is_rail=True)
        attach(add_cylinder(f"Rail_Magnet_N42_{i}", 0.003175, 0.0018, (sx, rail_y, rail_z0 + 0.0298), col, mats["chrome"], verts=20), is_rail=True)
        # Small green Hall-effect sensor PCB (DRV5053) mounted on deck right behind slot
        attach(add_box(f"Rail_HallPCB_{i}", (0.018, 0.012, 0.0022), (sx, rail_y + 0.020, 0.0692 + dz), col, mats["pcb_green"]), is_rail=True)
        attach(add_box(f"Rail_HallIC_{i}", (0.0045, 0.0035, 0.002), (sx, rail_y + 0.020, 0.0713 + dz), col, mats["servo_black"]), is_rail=True)
        attach(add_box(f"Rail_HallLED_{i}", (0.0028, 0.0018, 0.0015), (sx + 0.005, rail_y + 0.020, 0.071 + dz), col, mats["led_amber"]), is_rail=True)

    # 5. AprilTags 20, 21, 22 (38x38 mm flat on Target Sled top deck)
    attach(add_apriltag("AprilTag_Target_20", 20, 0.038, (-0.120, 0.026, 0.0684 + dz), col))
    attach(add_apriltag("AprilTag_Target_21", 21, 0.038, (0.000, 0.026, 0.0684 + dz), col))
    attach(add_apriltag("AprilTag_Target_22", 22, 0.038, (0.120, 0.026, 0.0684 + dz), col))
    return root, rail_parts


def add_micro_grapple_thandle(
    name: str,
    base_z: float,
    col: bpy.types.Collection,
    mats: Dict[str, bpy.types.Material],
    attach,
    tag_id: Optional[int] = None,
) -> None:
    """Universal micro-grapple T-handle mounted centered on specimen roof (local Z=base_z).
    - Base collar: 30 x 30 x 4 mm anodized flange
    - Neck/stem: 16 x 16 x 36 mm high-friction rubberized grip surface
    - Top catch flange: 34 x 34 x 6 mm machined steel/orange catch cap (form closure!)
    """
    sx, sy, sh = THANDLE_STEM_SZ
    fx, fy, fh = THANDLE_FLANGE_SZ
    collar_h = 0.004
    attach(add_box(f"{name}_THandle_Collar", (0.032, 0.032, collar_h), (0.0, 0.0, base_z + collar_h * 0.5), col, mats["alu_silver"], bevel=0.0008))
    attach(add_box(f"{name}_THandle_Stem", (sx, sy, sh), (0.0, 0.0, base_z + collar_h + sh * 0.5), col, mats["rubber_pad"], bevel=0.0018, segments=2))
    flange_z = base_z + collar_h + sh + fh * 0.5
    attach(add_box(f"{name}_THandle_Flange", (fx, fy, fh), (0.0, 0.0, flange_z), col, mats["pla_orange"], bevel=0.0014, segments=2))
    # Bright cyan/silver anodized chamfer rim on top flange for crisp CV visibility
    attach(add_box(f"{name}_THandle_CapRing", (fx - 0.004, fy - 0.004, 0.0014), (0.0, 0.0, base_z + collar_h + sh + fh + 0.0007), col, mats["alu_silver"], bevel=0.0004))
    if tag_id is not None:
        attach(add_apriltag(f"AprilTag_{name}_Top_{tag_id:02d}", tag_id, 0.026, (0.0, 0.0, base_z + collar_h + sh + fh + 0.0016), col))


def build_truss(name: str, tag_id: int, col: bpy.types.Collection, mats: Dict[str, bpy.types.Material], origin: Vector, yaw_deg: float = 0.0) -> bpy.types.Object:
    """Real open structural lattice truss (120 x 120 x 140 mm, bottom at local Z=0) + top T-handle."""
    root = bpy.data.objects.new(name, None)
    root.location = origin
    root.rotation_euler = (0.0, 0.0, math.radians(yaw_deg))
    col.objects.link(root)

    def attach(obj: bpy.types.Object) -> bpy.types.Object:
        obj.parent = root
        return obj

    w, h, post = 0.120, 0.140, 0.011
    hw = (w - post) * 0.5  # 0.0545

    # Bottom latch foot plate + steel magnetic strike plate
    attach(add_box(f"{name}_BaseFoot", (w, w, 0.010), (0.0, 0.0, 0.005), col, mats["pla_charcoal"], bevel=0.0015))
    attach(add_box(f"{name}_StrikePlate", (0.050, 0.050, 0.003), (0.0, 0.0, 0.0015), col, mats["steel"], bevel=0.0005))
    # Top collar frame + inset recessed center pad
    attach(add_box(f"{name}_TopPlate", (w, w, 0.009), (0.0, 0.0, h - 0.0045), col, mats["pla_charcoal"], bevel=0.0015))

    # 4 corner vertical uprights (yellow PLA-CF!)
    corners_xy = [(-hw, -hw), (hw, -hw), (hw, hw), (-hw, hw)]
    for i, (cx, cy) in enumerate(corners_xy):
        attach(add_box(f"{name}_Post_{i}", (post, post, h - 0.016), (cx, cy, h * 0.5), col, mats["pla_yellow"], bevel=0.0012))

    # Mid-tier horizontal collar ring at Z = 0.070
    mid_z = 0.070
    for i in range(4):
        x0, y0 = corners_xy[i]
        x1, y1 = corners_xy[(i + 1) % 4]
        attach(add_strut(f"{name}_MidBar_{i}", Vector((x0, y0, mid_z)), Vector((x1, y1, mid_z)), 0.0085, col, mats["pla_charcoal"]))
        for bay, zb0, zb1 in (("Lo", 0.012, mid_z), ("Hi", mid_z, 0.128)):
            attach(add_strut(f"{name}_DiagA_{bay}_{i}", Vector((x0, y0, zb0)), Vector((x1, y1, zb1)), 0.0065, col, mats["pla_yellow"]))
            attach(add_strut(f"{name}_DiagB_{bay}_{i}", Vector((x1, y1, zb0)), Vector((x0, y0, zb1)), 0.0065, col, mats["pla_yellow"]))

    # Universal top micro-grapple T-handle (centered at Z = 0.140..0.186 m) + AprilTag on top flange
    add_micro_grapple_thandle(name, h, col, mats, attach, tag_id=tag_id)
    # Offset corner AprilTag on truss deck for redundant top-down vision
    attach(add_apriltag(f"AprilTag_{name}_Deck_{tag_id:02d}", tag_id, 0.036, (0.036, -0.036, h + 0.0004), col))
    return root


def build_solar_panel(name: str, tag_id: int, col: bpy.types.Collection, mats: Dict[str, bpy.types.Material], origin: Vector, yaw_deg: float = 0.0) -> bpy.types.Object:
    """Upright photovoltaic solar wing (8 mm X thick x 120 mm Y deep x 250 mm Z tall, bottom at local Z=0)
    with chamfered 24 x 64 x 8 mm rail docking foot and top micro-grapple T-handle.
    """
    root = bpy.data.objects.new(name, None)
    root.location = origin
    root.rotation_euler = (0.0, 0.0, math.radians(yaw_deg))
    col.objects.link(root)

    def attach(obj: bpy.types.Object) -> bpy.types.Object:
        obj.parent = root
        return obj

    T, D, H, rim = 0.008, 0.120, 0.250, 0.0065
    foot_h = 0.008
    panel_z0 = foot_h
    panel_h = H - foot_h  # 0.242 m above foot (total Z = 0..0.250 m)
    panel_zc = panel_z0 + panel_h * 0.5

    # Chamfered docking shoe foot (24 mm wide in X x 64 mm deep in Y x 8 mm tall) + magnetic strike plate
    attach(add_box(f"{name}_DockFoot", (0.024, 0.064, foot_h), (0.0, 0.0, foot_h * 0.5), col, mats["pla_charcoal"], bevel=0.0014))
    attach(add_box(f"{name}_StrikePlate", (0.020, 0.044, 0.002), (0.0, 0.0, 0.001), col, mats["steel"], bevel=0.0004))

    # Aluminum perimeter frame in YZ plane (8 mm thin in X!)
    attach(add_box(f"{name}_Frame_Bot", (T, D, rim), (0.0, 0.0, panel_z0 + rim * 0.5), col, mats["alu_silver"], bevel=0.0008))
    attach(add_box(f"{name}_Frame_Top", (T, D, rim), (0.0, 0.0, H - rim * 0.5), col, mats["alu_silver"], bevel=0.0008))
    attach(add_box(f"{name}_Frame_Front", (T, rim, panel_h - 2 * rim), (0.0, -D * 0.5 + rim * 0.5, panel_zc), col, mats["alu_silver"], bevel=0.0008))
    attach(add_box(f"{name}_Frame_Rear", (T, rim, panel_h - 2 * rim), (0.0, D * 0.5 - rim * 0.5, panel_zc), col, mats["alu_silver"], bevel=0.0008))
    # Core substrate
    attach(add_box(f"{name}_Backing", (0.0052, D - 2 * rim, panel_h - 2 * rim), (0.0, 0.0, panel_zc), col, mats["pla_charcoal"]))
    # Textured monocrystalline silicon cell arrays on BOTH faces (+X and -X)
    attach(add_uv_plane(f"{name}_Cells_PosX", panel_h - 2 * rim, D - 2 * rim, (0.0034, 0.0, panel_zc), col, mats["solar_cells"], rot=(0.0, math.pi / 2, 0.0)))
    attach(add_uv_plane(f"{name}_Cells_NegX", panel_h - 2 * rim, D - 2 * rim, (-0.0034, 0.0, panel_zc), col, mats["solar_cells"], rot=(0.0, -math.pi / 2, 0.0)))

    # Universal top micro-grapple T-handle (centered at Z = 0.250..0.296 m)
    add_micro_grapple_thandle(name, H, col, mats, attach, tag_id=tag_id)
    return root


def build_cal_cube(name: str, tag_id: int, col: bpy.types.Collection, mats: Dict[str, bpy.types.Material], origin: Vector) -> bpy.types.Object:
    """Machined brushed-steel & red-anodized 60x60x60 mm calibration cube + top T-handle."""
    root = bpy.data.objects.new(name, None)
    root.location = origin
    col.objects.link(root)

    def attach(obj: bpy.types.Object) -> bpy.types.Object:
        obj.parent = root
        return obj

    s = 0.060
    attach(add_box(f"{name}_Body", (s, s, s), (0.0, 0.0, s * 0.5), col, mats["alu_red"], bevel=0.0032, segments=2))
    attach(add_box(f"{name}_SteelBand", (s + 0.001, s + 0.001, 0.012), (0.0, 0.0, s * 0.5), col, mats["steel"], bevel=0.001))
    attach(add_cylinder(f"{name}_SlugCap", 0.026, 0.002, (0.0, 0.0, s - 0.0004), col, mats["steel"], verts=28))
    for bx, by in ((-0.023, -0.023), (0.023, -0.023), (0.023, 0.023), (-0.023, 0.023)):
        attach(add_cylinder(f"{name}_Bolt_{bx:+.3f}_{by:+.3f}", 0.0022, 0.002, (bx, by, s + 0.0005), col, mats["alu_dark"], verts=6))
    # Top micro-grapple T-handle matching all specimens
    add_micro_grapple_thandle(name, s, col, mats, attach, tag_id=tag_id)
    return root


# ---------------------------------------------------------------------------
# Official LeRobot SO-101 URDF Importer
# ---------------------------------------------------------------------------
def urdf_tf(xyz: List[float], rpy: List[float]) -> Matrix:
    rot = Euler((rpy[0], rpy[1], rpy[2]), "XYZ").to_matrix().to_4x4()
    trans = Matrix.Translation(Vector(xyz))
    return trans @ rot


def parse_so101_urdf() -> Tuple[Dict[str, List[dict]], Dict[str, dict]]:
    tree = ET.parse(URDF_PATH)
    root = tree.getroot()
    links: Dict[str, List[dict]] = {}
    for link in root.findall("link"):
        lname = link.attrib["name"]
        visuals = []
        for vis in link.findall("visual"):
            org = vis.find("origin")
            xyz = [float(x) for x in org.attrib["xyz"].split()] if org is not None else [0.0, 0.0, 0.0]
            rpy = [float(x) for x in org.attrib["rpy"].split()] if org is not None else [0.0, 0.0, 0.0]
            mesh_rel = vis.find("geometry/mesh").attrib["filename"]
            mat_el = vis.find("material")
            mat_name = mat_el.attrib["name"] if mat_el is not None else "3d_printed"
            visuals.append({"mesh_path": URDF_DIR / mesh_rel, "xyz": xyz, "rpy": rpy, "material": mat_name})
        if visuals:
            links[lname] = visuals

    joints: Dict[str, dict] = {}
    for j in root.findall("joint"):
        child = j.find("child").attrib["link"]
        org = j.find("origin")
        xyz = [float(x) for x in org.attrib["xyz"].split()] if org is not None else [0.0, 0.0, 0.0]
        rpy = [float(x) for x in org.attrib["rpy"].split()] if org is not None else [0.0, 0.0, 0.0]
        joints[child] = {
            "name": j.attrib["name"],
            "type": j.attrib["type"],
            "parent": j.find("parent").attrib["link"],
            "xyz": xyz,
            "rpy": rpy,
        }
    return links, joints


def import_stl_object(path: Path) -> bpy.types.Object:
    before = set(bpy.data.objects)
    bpy.ops.wm.stl_import(filepath=str(path))
    after = set(bpy.data.objects)
    new_objs = list(after - before)
    if not new_objs:
        raise RuntimeError(f"STL import produced no objects: {path}")
    obj = new_objs[0]
    for p in obj.data.polygons:
        p.use_smooth = False
    # Check unit sanity (catch mm-exported STLs like wrist_camera_mount_so101_v1.stl)
    ext = max(obj.dimensions)
    if ext > 1.0:
        print(f"[WARN] STL {path.name} max extent {ext:.2f} > 1.0 m -> scaling by 0.001")
        obj.scale = (0.001, 0.001, 0.001)
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        obj.select_set(False)
    return obj


def build_so101_arm(
    col: bpy.types.Collection,
    mats: Dict[str, bpy.types.Material],
    pose_q: Dict[str, float],
) -> Tuple[Dict[str, bpy.types.Object], List[str]]:
    """Import ALL 7 real SO-101 follower links from official URDF into exact
    forward-kinematic pose on the Robot Base Sled top deck (Z = 0.120 m, facing +Y).
    Also returns link objects keyed by link name.
    """
    links_def, joints_def = parse_so101_urdf()
    order = [
        "base_link",
        "shoulder_link",
        "upper_arm_link",
        "lower_arm_link",
        "wrist_link",
        "gripper_link",
        "moving_jaw_so101_v1_link",
    ]

    # Material accent map for authentic matte PLA-CF orange/charcoal + STS3215 black + brass accents
    charcoal_stls = {"waveshare_mounting_plate_so101_v2.stl", "base_motor_holder_so101_v1.stl", "motor_holder_so101_base_v1.stl", "motor_holder_so101_wrist_v1.stl"}

    # Compute exact FK world matrices in Blender Z-up
    R_mount = urdf_tf(
        [ROBOT_SLED_POS.x, ROBOT_SLED_POS.y - SO101_PAN_OFFSET_X, SO101_BASE_DECK_Z + SO101_BASE_Z_OFFSET],
        [0.0, 0.0, math.pi / 2],
    )
    T_map: Dict[str, Matrix] = {"base_link": Matrix.Identity(4)}
    for child in order[1:]:
        jd = joints_def[child]
        T_rel = urdf_tf(jd["xyz"], jd["rpy"])
        if jd["type"] == "revolute":
            T_rel = T_rel @ Matrix.Rotation(pose_q.get(jd["name"], 0.0), 4, "Z")
        T_map[child] = T_map[jd["parent"]] @ T_rel

    link_roots: Dict[str, bpy.types.Object] = {}
    for lname in order:
        lroot = bpy.data.objects.new(f"SO101_{lname}", None)
        lroot.matrix_world = R_mount @ T_map[lname]
        col.objects.link(lroot)
        link_roots[lname] = lroot

        for idx, vis in enumerate(links_def[lname]):
            mpath = vis["mesh_path"]
            obj = import_stl_object(mpath)
            obj.name = f"SO101_{lname}_{idx}_{mpath.stem}"
            obj.matrix_basis = urdf_tf(vis["xyz"], vis["rpy"])
            link_to(obj, col)
            obj.parent = lroot

            if vis["material"] == "sts3215" or "sts3215" in mpath.name:
                obj.data.materials.clear()
                obj.data.materials.append(mats["servo_black"])
            elif mpath.name in charcoal_stls:
                obj.data.materials.clear()
                obj.data.materials.append(mats["pla_charcoal"])
            else:
                obj.data.materials.clear()
                obj.data.materials.append(mats["pla_orange"])

            # Add subtle brass servo horn accent ring on STS3215 horn face
            if "sts3215_03a_v1" in mpath.name:
                horn = add_cylinder(f"{obj.name}_BrassHorn", 0.0085, 0.0025, (0.0115, 0.0, 0.0198), col, mats["brass"], verts=20, rot=(0.0, math.pi / 2, 0.0))
                horn.parent = obj

    return link_roots, order


# ---------------------------------------------------------------------------
# Export Helpers
# ---------------------------------------------------------------------------
def gather_hierarchy(root: bpy.types.Object) -> List[bpy.types.Object]:
    out = [root]
    for ch in root.children:
        out.extend(gather_hierarchy(ch))
    return out


def compute_bounds_world(objs: List[bpy.types.Object]) -> Tuple[List[float], List[float], int, int]:
    deps = bpy.context.evaluated_depsgraph_get()
    xs, ys, zs = [], [], []
    verts_tot = 0
    faces_tot = 0
    for o in objs:
        if o.type not in ("MESH", "CURVE"):
            continue
        eval_o = o.evaluated_get(deps)
        mesh = eval_o.to_mesh()
        verts_tot += len(mesh.vertices)
        faces_tot += len(mesh.polygons)
        mw = o.matrix_world
        for v in mesh.vertices:
            p = mw @ v.co
            xs.append(p.x)
            ys.append(p.y)
            zs.append(p.z)
        eval_o.to_mesh_clear()
    if not xs:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0, 0
    return [round(min(xs), 5), round(min(ys), 5), round(min(zs), 5)], [round(max(xs), 5), round(max(ys), 5), round(max(zs), 5)], verts_tot, faces_tot


def export_glb(objs: List[bpy.types.Object], out_path: Path, shift_to_origin: Optional[Matrix] = None) -> dict:
    """Export selected objects to glTF 2.0 binary (.glb), optionally rebasing by shift_to_origin."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    # Temporarily duplicate into a clean transform if shifting to local frame
    bpy.ops.object.select_all(action="DESELECT")

    orig_mats = {}
    if shift_to_origin is not None:
        inv = shift_to_origin.inverted()
        for o in objs:
            if o.parent is None or o.parent not in objs:
                orig_mats[o] = o.matrix_world.copy()
                o.matrix_world = inv @ o.matrix_world
        bpy.context.view_layer.update()

    bmin, bmax, vcount, fcount = compute_bounds_world(objs)
    for o in objs:
        o.select_set(True)

    bpy.ops.export_scene.gltf(
        filepath=str(out_path),
        export_format="GLB",
        use_selection=True,
        export_apply=True,
        export_yup=True,
        export_materials="EXPORT",
        export_texcoords=True,
        export_normals=True,
    )

    if orig_mats:
        for o, m in orig_mats.items():
            o.matrix_world = m
        bpy.context.view_layer.update()

    return {
        "path": str(out_path.relative_to(ROOT)).replace("\\", "/"),
        "size_bytes": out_path.stat().st_size,
        "verts": vcount,
        "faces": fcount,
        "bbox_min_zup_m": bmin,
        "bbox_max_zup_m": bmax,
    }


def export_decimated_stl(
    objs: List[bpy.types.Object],
    out_path: Path,
    target_faces: int,
    shift_to_origin: Optional[Matrix] = None,
) -> dict:
    """Join duplicated mesh copies, rebase to local frame, decimate cleanly, and export STL."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_meshes = []
    inv = shift_to_origin.inverted() if shift_to_origin is not None else Matrix.Identity(4)
    deps = bpy.context.evaluated_depsgraph_get()

    for o in objs:
        if o.type != "MESH":
            continue
        eval_o = o.evaluated_get(deps)
        m = bpy.data.meshes.new_from_object(eval_o)
        m.transform(inv @ o.matrix_world)
        dup = bpy.data.objects.new(f"_col_tmp_{o.name}", m)
        bpy.context.scene.collection.objects.link(dup)
        tmp_meshes.append(dup)

    if not tmp_meshes:
        raise RuntimeError(f"No mesh objects for collision STL: {out_path}")

    bpy.ops.object.select_all(action="DESELECT")
    for o in tmp_meshes:
        o.select_set(True)
    bpy.context.view_layer.objects.active = tmp_meshes[0]
    if len(tmp_meshes) > 1:
        bpy.ops.object.join()
    joined = bpy.context.view_layer.objects.active

    # Triangulate & decimate if above budget
    tri = joined.modifiers.new("Tri", type="TRIANGULATE")
    bpy.ops.object.modifier_apply(modifier=tri.name)
    cur_faces = len(joined.data.polygons)
    if cur_faces > target_faces:
        dec = joined.modifiers.new("Dec", type="DECIMATE")
        dec.ratio = max(0.02, min(1.0, target_faces / float(cur_faces)))
        bpy.ops.object.modifier_apply(modifier=dec.name)

    bmin, bmax, vcount, fcount = compute_bounds_world([joined])
    bpy.ops.object.select_all(action="DESELECT")
    joined.select_set(True)
    bpy.ops.wm.stl_export(filepath=str(out_path), export_selected_objects=True, ascii_format=False)

    mesh_data = joined.data
    bpy.data.objects.remove(joined, do_unlink=True)
    bpy.data.meshes.remove(mesh_data, do_unlink=True)

    return {
        "path": str(out_path.relative_to(ROOT)).replace("\\", "/"),
        "size_bytes": out_path.stat().st_size,
        "verts": vcount,
        "faces": fcount,
        "bbox_min_zup_m": bmin,
        "bbox_max_zup_m": bmax,
    }


def make_collision_box_stl(name: str, boxes: List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]], out_path: Path) -> dict:
    """Create crisp low-poly watertight box-union collision STL in local frame."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    bm = bmesh.new()
    for sz, loc in boxes:
        res = bmesh.ops.create_cube(bm, size=1.0)
        verts = res["verts"]
        bmesh.ops.scale(bm, vec=sz, verts=verts)
        bmesh.ops.translate(bm, vec=loc, verts=verts)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    bmin, bmax, vcount, fcount = compute_bounds_world([obj])
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.ops.wm.stl_export(filepath=str(out_path), export_selected_objects=True, ascii_format=False)
    bpy.data.objects.remove(obj, do_unlink=True)
    bpy.data.meshes.remove(mesh, do_unlink=True)
    return {
        "path": str(out_path.relative_to(ROOT)).replace("\\", "/"),
        "size_bytes": out_path.stat().st_size,
        "verts": vcount,
        "faces": fcount,
        "bbox_min_zup_m": bmin,
        "bbox_max_zup_m": bmax,
    }


# ---------------------------------------------------------------------------
# Studio Lighting & Cameras
# ---------------------------------------------------------------------------
def setup_studio(col: bpy.types.Collection, mats: Dict[str, bpy.types.Material]) -> Dict[str, bpy.types.Object]:
    scene = bpy.context.scene
    # Studio floor plane at Z = -0.780 (excluded from GLB assembly export)
    floor = add_box("Studio_Floor", (12.0, 12.0, 0.02), (0.50, 0.40, FLOOR_Z - 0.01), col, mats["floor"], box_uv=False)

    # World: clean subtle studio dark-slate vertical gradient
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    if world.node_tree is None:
        world.use_nodes = True
    nt = world.node_tree
    bg = nt.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.085, 0.098, 0.120, 1.0)
    bg.inputs["Strength"].default_value = 0.65

    def add_area(name: str, loc: Tuple[float, float, float], target: Tuple[float, float, float], energy: float, size: float, size_y: float, color: Tuple[float, float, float]):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.shape = "RECTANGLE"
        ldata.size = size
        ldata.size_y = size_y
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        lobj.location = loc
        direction = Vector(target) - Vector(loc)
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        col.objects.link(lobj)
        return lobj

    # Three-point studio softbox rig for high-contrast metallic/granite definition
    add_area("Key_Softbox", (1.65, -0.85, 1.95), (0.50, 0.40, 0.10), 150.0, 1.8, 1.2, (1.0, 0.97, 0.93))
    add_area("Fill_Cool", (-1.15, -0.55, 1.25), (0.50, 0.40, 0.15), 78.0, 1.6, 1.4, (0.82, 0.90, 1.0))
    add_area("Rim_Back", (0.40, 1.95, 1.60), (0.50, 0.40, 0.15), 115.0, 1.9, 0.8, (0.94, 0.96, 1.0))
    add_area("Sled_DetailFill", (0.92, 0.08, 0.24), (0.55, 0.34, 0.04), 11.0, 0.45, 0.30, (1.0, 0.95, 0.88))

    def add_cam(name: str, loc: Tuple[float, float, float], target: Tuple[float, float, float], lens: float = 35.0, ortho: bool = False, ortho_scale: float = 1.25):
        cdata = bpy.data.cameras.new(name=name)
        cdata.clip_start = 0.01
        cdata.clip_end = 50.0
        if ortho:
            cdata.type = "ORTHO"
            cdata.ortho_scale = ortho_scale
        else:
            cdata.type = "PERSP"
            cdata.lens = lens
        cobj = bpy.data.objects.new(name, cdata)
        cobj.location = loc
        direction = Vector(target) - Vector(loc)
        cobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        col.objects.link(cobj)
        return cobj

    cams = {
        "hero_3quarter": add_cam("Cam_Hero3Quarter", (0.98, -2.75, 1.18), (0.52, 0.38, 0.22), lens=26.0),
        "top_orthographic": add_cam("Cam_TopOrtho", (0.50, 0.40, 1.85), (0.50, 0.40, 0.00), ortho=True, ortho_scale=1.40),
        "sled_airbearing_detail": add_cam("Cam_SledDetail", (0.76, 0.19, 0.042), (0.608, 0.262, 0.018), lens=50.0),
        "so101_arm_detail": add_cam("Cam_SO101Detail", (1.06, 0.18, 0.44), (0.50, 0.45, 0.24), lens=36.0),
    }
    cams["top_orthographic"].rotation_euler = (0.0, 0.0, 0.0)
    return cams


def configure_cycles() -> str:
    scene = bpy.context.scene
    bpy.ops.preferences.addon_enable(module="cycles")
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 22
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.035
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 3
    scene.cycles.transmission_bounces = 4
    scene.cycles.transparent_max_bounces = 4
    try:
        scene.cycles.use_denoising = True
        scene.cycles.denoiser = "OPENIMAGEDENOISE"
    except Exception as exc:
        print(f"[WARN] OIDN unavailable: {exc}")

    scene.render.resolution_x = 1280
    scene.render.resolution_y = 800
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    scene.view_settings.exposure = -0.15
    return scene.render.engine


# ---------------------------------------------------------------------------
# Main Pipeline
# ---------------------------------------------------------------------------
def main() -> None:
    print("=== Staride SO-101 Testbed Blender 5.3.1 Asset Builder ===")
    print(f"Blender version: {bpy.app.version_string}")
    clear_scene()
    VIS_DIR.mkdir(parents=True, exist_ok=True)
    COL_DIR.mkdir(parents=True, exist_ok=True)
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    BLEND_OUT.parent.mkdir(parents=True, exist_ok=True)

    mats = create_materials()

    col_table = make_collection("01_Table_Stand")
    col_gantry = make_collection("02_Gantry_Vision_Edge")
    col_robot_sled = make_collection("03_Robot_Base_Sled")
    col_arm = make_collection("04_SO101_Arm")
    col_target_sled = make_collection("05_Target_Sled_Rail")
    col_specimens = make_collection("06_Specimens")
    col_studio = make_collection("07_Studio_Lights_Cameras")

    print("[1/6] Building granite table, EPDM bumpers, AprilTags 0-3 & 4590 kinematic stand...")
    build_table_and_stand(col_table, mats)

    print("[2/6] Building decoupled 4040 gantry, FLIR camera, 5000K LED bars, NUC13 & E-stop...")
    build_gantry_vision_edge(col_gantry, mats)

    print("[3/6] Building Robot Base Sled (S102501, Pad A ear, HPA, reg, Festo, brass, LiFePO4, ESP32)...")
    robot_sled_root = build_robot_base_sled(col_robot_sled, mats, ROBOT_SLED_POS)

    print("[4/6] Importing official LeRobot SO-101 URDF follower arm (7 real links)...")
    so101_links, so101_order = build_so101_arm(col_arm, mats, SO101_HERO_POSE)

    print("[5/6] Building Target Sled + 340 mm 45-deg V-groove rail + magnets + Hall sensors...")
    target_sled_root, rail_parts = build_target_sled_and_rail(col_target_sled, mats, TARGET_SLED_POS)

    print("[6/6] Building lattice trusses, upright solar wings + T-handles & calibration cube...")
    truss_l = build_truss("Truss_Left", 30, col_specimens, mats, SPECIMEN_POS["truss_left"], yaw_deg=SPECIMEN_YAW_DEG["truss_left"])
    truss_r = build_truss("Truss_Right", 31, col_specimens, mats, SPECIMEN_POS["truss_right"], yaw_deg=SPECIMEN_YAW_DEG["truss_right"])
    solar_l = build_solar_panel("Solar_Left", 32, col_specimens, mats, SPECIMEN_POS["solar_left"], yaw_deg=SPECIMEN_YAW_DEG["solar_left"])
    solar_r = build_solar_panel("Solar_Right", 33, col_specimens, mats, SPECIMEN_POS["solar_right"], yaw_deg=SPECIMEN_YAW_DEG["solar_right"])
    cal_cube = build_cal_cube("Cal_Cube", 34, col_specimens, mats, SPECIMEN_POS["cal_cube"])

    cams = setup_studio(col_studio, mats)
    engine = configure_cycles()
    bpy.context.view_layer.update()

    # Save master .blend
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_OUT))
    print(f"[OK] Saved master Blender file: {BLEND_OUT}")

    # Export visual GLBs & collision STLs
    manifest = {
        "schema_version": "1.0.0",
        "blender_version": bpy.app.version_string,
        "render_engine": engine,
        "coordinate_convention": {
            "blender_and_stl": "Z-up, right-handed, 1 unit = 1 meter",
            "glb": "glTF 2.0 standard Y-up (exported via export_yup=True)",
        },
        "table_usable_top_z_m": 0.0,
        "nominal_placements_m": {
            "robot_sled": list(ROBOT_SLED_POS),
            "target_sled": list(TARGET_SLED_POS),
            "so101_base_link": [ROBOT_SLED_POS.x, round(ROBOT_SLED_POS.y - SO101_PAN_OFFSET_X, 6), round(SO101_BASE_DECK_Z + SO101_BASE_Z_OFFSET, 6)],
            "so101_base_yaw_rad": round(math.pi / 2, 6),
            "specimens": {k: list(v) for k, v in SPECIMEN_POS.items()},
            "specimen_yaw_deg": SPECIMEN_YAW_DEG,
            "thandle_stem_sz_m": list(THANDLE_STEM_SZ),
            "thandle_flange_sz_m": list(THANDLE_FLANGE_SZ),
        },
        "visual_glb": {},
        "collision_stl": {},
        "stl_unit_notes": [
            "All 13 follower STLs referenced in so101_new_calib.urdf verified in meters (max extent 0.051..0.142 m).",
            "wrist_camera_mount_so101_v1.stl (optional accessory, not in base follower URDF) is exported in mm (66093x42593x35000) and auto-scaled x0.001 by importer.",
        ],
    }

    print("[EXPORT] Writing visual .glb assets...")
    manifest["visual_glb"]["granite_table"] = export_glb(list(col_table.objects), VIS_DIR / "granite_table.glb")
    manifest["visual_glb"]["granite_table"]["local_origin"] = "world (0,0,0), usable granite top Z=0"

    manifest["visual_glb"]["gantry_vision"] = export_glb(list(col_gantry.objects), VIS_DIR / "gantry_vision.glb")
    manifest["visual_glb"]["gantry_vision"]["local_origin"] = "world (0,0,0), gantry feet Z=-0.780"

    manifest["visual_glb"]["robot_sled"] = export_glb(gather_hierarchy(robot_sled_root), VIS_DIR / "robot_sled.glb", shift_to_origin=Matrix.Translation(ROBOT_SLED_POS))
    manifest["visual_glb"]["robot_sled"]["local_origin"] = "sled center (0,0,0), bottom of air bearings Z=0"

    manifest["visual_glb"]["target_sled"] = export_glb(gather_hierarchy(target_sled_root), VIS_DIR / "target_sled.glb", shift_to_origin=Matrix.Translation(TARGET_SLED_POS))
    manifest["visual_glb"]["target_sled"]["local_origin"] = "sled center (0,0,0), bottom of air bearings Z=0"

    manifest["visual_glb"]["truss"] = export_glb(gather_hierarchy(truss_l), VIS_DIR / "truss.glb", shift_to_origin=truss_l.matrix_world.copy())
    manifest["visual_glb"]["truss"]["local_origin"] = "specimen XY center, bottom foot Z=0, yaw=0"

    manifest["visual_glb"]["solar_panel"] = export_glb(gather_hierarchy(solar_l), VIS_DIR / "solar_panel.glb", shift_to_origin=solar_l.matrix_world.copy())
    manifest["visual_glb"]["solar_panel"]["local_origin"] = "upright wing XY center, bottom foot Z=0, yaw=0"

    manifest["visual_glb"]["cal_cube"] = export_glb(gather_hierarchy(cal_cube), VIS_DIR / "cal_cube.glb", shift_to_origin=cal_cube.matrix_world.copy())
    manifest["visual_glb"]["cal_cube"]["local_origin"] = "cube XY center, bottom face Z=0, yaw=0"

    # Export each real SO-101 link strictly in its local URDF link frame!
    for lname in so101_order:
        lroot = so101_links[lname]
        info = export_glb(gather_hierarchy(lroot), VIS_DIR / f"so101_{lname}.glb", shift_to_origin=lroot.matrix_world.copy())
        info["local_origin"] = f"exact URDF {lname} frame"
        manifest["visual_glb"][f"so101_{lname}"] = info

    # Full assembly GLB (excluding studio floor/lights/cameras)
    full_objs = (
        list(col_table.objects)
        + list(col_gantry.objects)
        + list(col_robot_sled.objects)
        + list(col_arm.objects)
        + list(col_target_sled.objects)
        + list(col_specimens.objects)
    )
    manifest["visual_glb"]["staride_full_assembly"] = export_glb(full_objs, VIS_DIR / "staride_full_assembly.glb")
    manifest["visual_glb"]["staride_full_assembly"]["local_origin"] = "world (0,0,0), usable granite top Z=0"

    print("[EXPORT] Writing clean low-poly watertight collision .stl assets...")
    # Export standalone COTS New Way S102501 + S8013B06 + S8013H03 + SMC KQ2L04-M3G GLB & STL!
    pad_c_obj = bpy.data.objects.get("RobotPad_C_housing")
    if pad_c_obj is not None:
        manifest["visual_glb"]["air_bearing_s102501"] = export_glb(
            gather_hierarchy(pad_c_obj),
            VIS_DIR / "air_bearing_s102501.glb",
            shift_to_origin=pad_c_obj.matrix_world.copy(),
        )
        manifest["visual_glb"]["air_bearing_s102501"]["local_origin"] = "carbon face center Z=0, ball center Z=13.51 mm"
    manifest["collision_stl"]["air_bearing_s102501"] = make_collision_box_stl(
        "Col_S102501",
        [
            ((0.025, 0.025, 0.013), (0.0, 0.0, 0.0065)),
            ((0.013, 0.013, 0.014), (0.0, 0.0, 0.0200)),
        ],
        COL_DIR / "air_bearing_s102501.stl",
    )
    dz = PLATE_DZ
    manifest["collision_stl"]["robot_sled"] = make_collision_box_stl(
        "Col_RobotSled",
        [
            ((0.300, 0.220, 0.008), (0.0, 0.0, 0.022 + dz)),
            ((0.046, 0.046, 0.008), (0.0, 0.125, 0.022 + dz)),
            ((0.240, 0.160, 0.094), (0.0, 0.0, 0.073 + dz)),
            ((0.025, 0.025, 0.027), (0.0, 0.125, 0.0135)),
            ((0.025, 0.025, 0.027), (-0.10825, -0.0625, 0.0135)),
            ((0.025, 0.025, 0.027), (0.10825, -0.0625, 0.0135)),
        ],
        COL_DIR / "robot_sled.stl",
    )
    manifest["collision_stl"]["target_sled"] = make_collision_box_stl(
        "Col_TargetSled",
        [
            ((0.340, 0.140, 0.050), (0.0, 0.0, 0.043 + dz)),
            ((0.025, 0.025, 0.027), (0.0, 0.050, 0.0135)),
            ((0.025, 0.025, 0.027), (-0.130, -0.050, 0.0135)),
            ((0.025, 0.025, 0.027), (0.130, -0.050, 0.0135)),
        ],
        COL_DIR / "target_sled.stl",
    )
    manifest["collision_stl"]["assembly_rail"] = export_decimated_stl(
        [o for o in rail_parts if o.name == "Assembly_Rail_340mm"],
        COL_DIR / "assembly_rail.stl",
        target_faces=120,
        shift_to_origin=Matrix.Translation(TARGET_SLED_POS + Vector((0.0, -0.054, 0.068 + dz))),
    )
    manifest["collision_stl"]["truss"] = make_collision_box_stl(
        "Col_Truss",
        [
            ((0.120, 0.120, 0.140), (0.0, 0.0, 0.070)),
            ((0.032, 0.032, 0.004), (0.0, 0.0, 0.142)),
            ((0.016, 0.016, 0.036), (0.0, 0.0, 0.162)),
            ((0.034, 0.034, 0.006), (0.0, 0.0, 0.183)),
        ],
        COL_DIR / "truss.stl",
    )
    manifest["collision_stl"]["solar_panel"] = make_collision_box_stl(
        "Col_SolarPanel",
        [
            ((0.024, 0.064, 0.008), (0.0, 0.0, 0.004)),
            ((0.008, 0.120, 0.242), (0.0, 0.0, 0.129)),
            ((0.032, 0.032, 0.004), (0.0, 0.0, 0.252)),
            ((0.016, 0.016, 0.036), (0.0, 0.0, 0.272)),
            ((0.034, 0.034, 0.006), (0.0, 0.0, 0.293)),
        ],
        COL_DIR / "solar_panel.stl",
    )
    manifest["collision_stl"]["cal_cube"] = make_collision_box_stl(
        "Col_CalCube",
        [
            ((0.060, 0.060, 0.060), (0.0, 0.0, 0.030)),
            ((0.032, 0.032, 0.004), (0.0, 0.0, 0.062)),
            ((0.016, 0.016, 0.036), (0.0, 0.0, 0.082)),
            ((0.034, 0.034, 0.006), (0.0, 0.0, 0.103)),
        ],
        COL_DIR / "cal_cube.stl",
    )

    for lname in so101_order:
        lroot = so101_links[lname]
        info = export_decimated_stl(
            [o for o in gather_hierarchy(lroot) if o.type == "MESH" and "_BrassHorn" not in o.name],
            COL_DIR / f"so101_{lname}.stl",
            target_faces=1600,
            shift_to_origin=lroot.matrix_world.copy(),
        )
        manifest["collision_stl"][f"so101_{lname}"] = info

    MANIFEST_OUT.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"[OK] Wrote mesh manifest: {MANIFEST_OUT}")

    # Render 4 proof PNGs (1280x800)
    # Hide top gantry cross-beam & LED bars ONLY in top_orthographic so plan view matches quote drawing!
    gantry_top_hide = [
        o for o in col_gantry.objects
        if any(k in o.name for k in ("Gantry_Top_", "Gantry_CrossBeam", "LED_", "Cam_", "FLIR_", "Lens_"))
    ]

    for shot_name, cam_obj in cams.items():
        bpy.context.scene.camera = cam_obj
        hidden_restore = []
        if shot_name == "top_orthographic":
            for o in gantry_top_hide:
                if not o.hide_render:
                    o.hide_render = True
                    hidden_restore.append(o)
        out_png = RENDER_DIR / f"{shot_name}.png"
        bpy.context.scene.render.filepath = str(out_png)
        print(f"[RENDER] {shot_name}.png ({engine}, 1280x800)...")
        bpy.ops.render.render(write_still=True)
        for o in hidden_restore:
            o.hide_render = False
        print(f"[OK] Saved {out_png} ({out_png.stat().st_size} bytes)")

    print("=== Phase 2 Blender build COMPLETE ===")


if __name__ == "__main__":
    main()
