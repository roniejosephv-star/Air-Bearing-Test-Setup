#!/usr/bin/env python3
"""
Deterministic SSOT Generator for the Staride Air-Bearing POC Test Bench (Gate G1).

Reads spec/staride_ssot.yaml + upstream so101_new_calib.urdf and emits:
  1. sim/generated/staride_bench_1g.xml    (canonical 1-G MuJoCo bench MJCF; leaves legacy XML read-only!)
  2. config/generated/scene_descriptor.json (consumed by HTML5 viewer & parity validator)
  3. Synchronized poses/cassettes in urdf/staride_so101_testbed.urdf
  4. Synchronized poses/cassettes (with fixed >=5mm/side gap!) in usd/staride_so101_testbed.usda
  5. Updated assets/meshes/mesh_manifest.json (exact STL face counts from disk + SSOT poses)

Usage:
  .venv\\Scripts\\python.exe scripts/generate_from_ssot.py
"""
from __future__ import annotations

import json
import math
import re
from pathlib import Path

import trimesh
import yaml

ROOT = Path(__file__).resolve().parent.parent
SSOT_PATH = ROOT / "spec" / "staride_ssot.yaml"
OUT_MJCF = ROOT / "sim" / "generated" / "staride_bench_1g.xml"
OUT_DESC = ROOT / "config" / "generated" / "scene_descriptor.json"
URDF_PATH = ROOT / "urdf" / "staride_so101_testbed.urdf"
USD_PATH = ROOT / "usd" / "staride_so101_testbed.usda"
MANIFEST_PATH = ROOT / "assets" / "meshes" / "mesh_manifest.json"
COL_DIR = ROOT / "assets" / "meshes" / "collision"


def fmt_vec(vals) -> str:
    return " ".join(f"{float(v):.6g}" for v in vals)


def generate_mjcf(ssot: dict) -> None:
    OUT_MJCF.parent.mkdir(parents=True, exist_ok=True)
    act = ssot["actuators"]["st3215_c047"]
    env = ssot["environment"]
    gt = env["granite_table"]
    gantry = env["gantry_vision"]
    rs = ssot["sleds"]["robot_base_sled"]
    ts = ssot["sleds"]["target_sled"]
    cass = ssot["cassettes"]
    th = ssot["thandle"]
    specs = ssot["specimens"]

    tcx, tcy, tcz = gt["center_m"]
    zh = env["air_fly_height_m"]
    damp_xy = env["air_film_damping_ns_m"]
    damp_yaw = env["air_film_yaw_damping_nms_rad"]

    # Cassette XML blocks
    cass_xml = []
    for cname, ccfg in cass["placements"].items():
        wx, wy = ccfg["world_xy_m"]
        lx, ly = wx - tcx, wy - tcy
        lz = -tcz  # world Z = 0
        pf = "cass_l" if "left" in cname else "cass_r"
        wxm = cass["wall_x_m"]
        wht = cass["wall_half_t_m"]
        whl = cass["wall_half_len_m"]
        whh = cass["wall_half_h_m"]
        stopy = cass["stop_y_m"]
        cass_xml.append(f"""      <!-- {cname}: inner face +-{(wxm-wht)*1000:.1f} mm around 32 mm foot ({((wxm-wht)-0.016)*1000:.1f} mm/side clearance) -->
      <body name="{cname}" pos="{lx:.4f} {ly:.4f} {lz:.4f}" euler="0 0 {ccfg['yaw_rad']:.6f}">
        <geom name="{pf}_foot_l" type="box" pos="-{wxm+0.003:.4f} 0 0.002" size="0.006 0.059 0.002" material="pla_charcoal" friction="0.08 0.001 0.001"/>
        <geom name="{pf}_foot_r" type="box" pos=" {wxm+0.003:.4f} 0 0.002" size="0.006 0.059 0.002" material="pla_charcoal" friction="0.08 0.001 0.001"/>
        <geom name="{pf}_wall_l" type="box" pos="-{wxm:.4f} 0 {whh:.4f}" size="{wht:.4f} {whl:.4f} {whh:.4f}" material="cassette_blue" friction="0.08 0.001 0.001"/>
        <geom name="{pf}_wall_r" type="box" pos=" {wxm:.4f} 0 {whh:.4f}" size="{wht:.4f} {whl:.4f} {whh:.4f}" material="cassette_blue" friction="0.08 0.001 0.001"/>
        <geom name="{pf}_stop_f" type="box" pos="0 -{stopy:.4f} 0.007" size="0.018 0.003 0.007" material="pla_charcoal" friction="0.08 0.001 0.001"/>
        <geom name="{pf}_stop_b" type="box" pos="0  {stopy:.4f} 0.007" size="0.018 0.003 0.007" material="pla_charcoal" friction="0.08 0.001 0.001"/>
      </body>""")

    tag_xml = []
    for ct in gantry["corner_tags"]:
        wx, wy, wz = ct["pos_world_m"]
        tag_xml.append(
            f'      <site name="tag_corner_{ct["id"]}" pos="{wx-tcx:.4f} {wy-tcy:.4f} {wz-tcz:.4f}" size="0.015" rgba="1 1 1 0.6"/>'
        )

    # Specimens XML blocks
    spec_xml = []
    for sname, s in specs.items():
        sx, sy, sz = s["pos_world_m"]
        hz = s["handle_z_local_m"]
        sr = th["stem_radius_m"]
        sh = th["stem_half_h_m"]
        csz = fmt_vec(th["collar_half_m"])
        fsz = fmt_vec(th["flange_half_m"])
        if "solar" in sname:
            fh = s["foot_half_size_m"]
            wh = s["wing_half_size_m"]
            col_top = fh[2] * 2 + wh[2] * 2
            spec_xml.append(f"""    <body name="{sname}" pos="{sx:.4f} {sy:.4f} {sz:.4f}" euler="0 0 {s['yaw_rad']:.6f}">
      <freejoint name="fj_{sname}"/>
      <inertial pos="0 0 0.125" mass="{s['mass_kg']:.4f}" diaginertia="0.00090 0.00073 0.00017"/>
      <geom name="vis_{sname}" type="mesh" mesh="solar_panel_mesh" material="solar_dark" class="visual_only"/>
      <geom name="col_{sname}_foot" type="box" pos="0 0 {fh[2]:.4f}" size="{fmt_vec(fh)}" material="pla_charcoal" friction="0.9 0.03 0.02"/>
      <geom name="col_{sname}_wing" type="box" pos="0 0 {fh[2]*2+wh[2]:.4f}" size="{fmt_vec(wh)}" material="solar_dark" friction="0.6 0.01 0.01"/>
      <geom name="col_{sname}_collar" type="box" pos="0 0 {col_top+th['collar_half_m'][2]:.4f}" size="{csz}" material="alu_silver" class="thandle_col"/>
      <geom name="col_{sname}_stem" type="cylinder" pos="0 0 {hz:.4f}" size="{sr:.4f} {sh:.4f}" material="grip_rubber" class="thandle_col"/>
      <geom name="col_{sname}_flange" type="box" pos="0 0 {hz+sh+th['flange_half_m'][2]:.4f}" size="{fsz}" material="so101_orange" class="thandle_col"/>
      <site name="handle_{sname}" pos="0 0 {hz:.4f}" size="0.004" rgba="0.2 0.9 1 0.9"/>
    </body>""")
        else:
            bh = s["body_half_size_m"]
            mesh_key = "truss_mesh" if "truss" in sname else "cal_cube_mesh"
            mat_key = "truss_yellow" if "truss" in sname else "cal_red"
            iner = "0.00034 0.00034 0.000288" if "truss" in sname else "0.00024 0.00024 0.00024"
            col_top = bh[2] * 2
            spec_xml.append(f"""    <body name="{sname}" pos="{sx:.4f} {sy:.4f} {sz:.4f}" euler="0 0 {s['yaw_rad']:.6f}">
      <freejoint name="fj_{sname}"/>
      <inertial pos="0 0 {bh[2]+0.002:.4f}" mass="{s['mass_kg']:.4f}" diaginertia="{iner}"/>
      <geom name="vis_{sname}" type="mesh" mesh="{mesh_key}" material="{mat_key}" class="visual_only"/>
      <geom name="col_{sname}_body" type="box" pos="0 0 {bh[2]:.4f}" size="{fmt_vec(bh)}" material="{mat_key}" friction="0.8 0.02 0.01"/>
      <geom name="col_{sname}_collar" type="box" pos="0 0 {col_top+th['collar_half_m'][2]:.4f}" size="{csz}" material="alu_silver" class="thandle_col"/>
      <geom name="col_{sname}_stem" type="cylinder" pos="0 0 {hz:.4f}" size="{sr:.4f} {sh:.4f}" material="grip_rubber" class="thandle_col"/>
      <geom name="col_{sname}_flange" type="box" pos="0 0 {hz+sh+th['flange_half_m'][2]:.4f}" size="{fsz}" material="so101_orange" class="thandle_col"/>
      <site name="handle_{sname}" pos="0 0 {hz:.4f}" size="0.004" rgba="1 0.8 0 0.9"/>
    </body>""")

    cpx, cpy, cpz = gantry["camera_pos_world_m"]
    rx, ry = rs["home_xy_m"]
    tx, ty = ts["home_xy_m"]
    rlx, rly, rlz = ts["rail_local_pos_m"]
    pallet_sz = fmt_vec(ts["pallet_half_size_m"])
    slots_xml = "\n".join(
        f'        <site name="rail_slot_{i+1}" pos="{sx:.4f} 0.0 {ts["rail_top_local_z_m"]:.4f}" size="0.008" rgba="0 1 0.5 1"/>'
        for i, sx in enumerate(ts["dock_slots_local_x_m"])
    )
    fn = ts.get("dock_funnel")
    funnel_xml = ""
    if fn:
        ang = math.radians(float(fn["chamfer_deg"]))
        lh = float(fn["lip_half_h_m"])
        lt = float(fn["lip_half_t_m"])
        yt = float(fn["y_throat_m"])
        xt = float(fn["x_outer_throat_m"])
        zt = float(ts["rail_top_local_z_m"])
        yc = yt + lt * math.cos(ang) + lh * math.sin(ang)
        xc = xt + lt * math.cos(ang) + lh * math.sin(ang)
        zc = zt + lh * math.cos(ang) - lt * math.sin(ang)
        funnel_xml = f"""
        <!-- 35° Chamfered Dock Funnels (Y front/rear + outer X stops; clear of 4mm truss-solar gap) -->
        <geom name="col_rail_funnel_front" type="box" pos="0 -{yc:.4f} {zc:.4f}" size="0.185 {lt:.4f} {lh:.4f}" euler="{ang:.5f} 0 0" material="cassette_blue" friction="0.18 0.005 0.005"/>
        <geom name="col_rail_funnel_rear"  type="box" pos="0  {yc:.4f} {zc:.4f}" size="0.185 {lt:.4f} {lh:.4f}" euler="-{ang:.5f} 0 0" material="cassette_blue" friction="0.18 0.005 0.005"/>
        <geom name="col_rail_funnel_left"  type="box" pos="-{xc:.4f} 0 {zc:.4f}" size="{lt:.4f} 0.058 {lh:.4f}" euler="0 -{ang:.5f} 0" material="cassette_blue" friction="0.18 0.005 0.005"/>
        <geom name="col_rail_funnel_right" type="box" pos=" {xc:.4f} 0 {zc:.4f}" size="{lt:.4f} 0.058 {lh:.4f}" euler="0 {ang:.5f} 0" material="cassette_blue" friction="0.18 0.005 0.005"/>"""

    bz_local = float(gt["bumper_center_z_world_m"]) - tcz
    ab = env.get("air_bearing_stack", {})
    arm_mount_xyz = fmt_vec(ssot["upstream_arm"]["mount_pos_on_robot_sled_m"])
    ab_xml_robot = "\n".join(
        f'      <geom name="vis_robot_pad_{pn}_s102501" type="cylinder" pos="{px:.5f} {py:.5f} 0.0065" size="0.0125 0.0065" material="pla_charcoal" class="visual_only"/>\n'
        f'      <geom name="vis_robot_pad_{pn}_s8013b06" type="sphere" pos="{px:.5f} {py:.5f} 0.01351" size="0.0065" material="alu_silver" class="visual_only"/>\n'
        f'      <geom name="vis_robot_pad_{pn}_nut" type="cylinder" pos="{px:.5f} {py:.5f} 0.02485" size="0.0092 0.00215" material="alu_silver" class="visual_only"/>'
        for pn, (px, py) in rs["pads_local_xy_m"].items()
    )
    ab_xml_target = "\n".join(
        f'      <geom name="vis_target_pad_{pn}_s102501" type="cylinder" pos="{px:.5f} {py:.5f} 0.0065" size="0.0125 0.0065" material="pla_charcoal" class="visual_only"/>\n'
        f'      <geom name="vis_target_pad_{pn}_s8013b06" type="sphere" pos="{px:.5f} {py:.5f} 0.01351" size="0.0065" material="alu_silver" class="visual_only"/>\n'
        f'      <geom name="vis_target_pad_{pn}_nut" type="cylinder" pos="{px:.5f} {py:.5f} 0.02485" size="0.0092 0.00215" material="alu_silver" class="visual_only"/>'
        for pn, (px, py) in ts["pads_local_xy_m"].items()
    )

    xml = f"""<?xml version="1.0" encoding="utf-8"?>
<!-- GENERATED BY scripts/generate_from_ssot.py FROM spec/staride_ssot.yaml — DO NOT HAND-EDIT! -->
<!-- Earth 1-G Air-Bearing POC Test Bench (MuJoCo 4.2.0, zero contype=0 cheats!) -->
<mujoco model="staride_bench_1g">
  <compiler angle="radian" meshdir="../../assets/meshes/collision" inertiafromgeom="false" autolimits="true"/>
  <option timestep="{env['timestep_s']}" gravity="{fmt_vec(env['gravity_m_s2'])}" integrator="implicitfast" iterations="80" tolerance="1e-9"/>

  <size memory="64M"/>

  <default>
    <joint damping="0.05"/>
    <geom friction="0.45 0.01 0.01" condim="3" solref="0.006 1" solimp="0.92 0.98 0.001" margin="0"/>
    <motor ctrllimited="true"/>
    <default class="visual_only">
      <geom group="1" contype="0" conaffinity="0" mass="0"/>
    </default>
    <default class="grip_pad">
      <geom condim="4" friction="1.8 0.025 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.10 0.14 0.18 1"/>
    </default>
    <default class="thandle_col">
      <geom condim="4" friction="1.8 0.025 0.01" solref="0.004 1" solimp="0.95 0.99 0.001"/>
    </default>
    <default class="air_pad_site">
      <site type="cylinder" size="0.0125 0.002" rgba="0.1 0.95 0.45 0.85"/>
    </default>
    <default class="sts3215_joint">
      <!-- Mechanical viscous damping ONLY (0.02 N·m·s/rad); electrical back-EMF (0.60) is applied by so101_sim2real ServoBank! -->
      <joint damping="{act['mjcf_mechanical_damping_nm_s_rad']}" frictionloss="{act['mjcf_frictionloss_nm']}" armature="{act['mjcf_armature_kgm2']}"/>
    </default>
  </default>

  <asset>
    <texture name="tex_tag0" type="2d" builtin="checker" rgb1="0.05 0.05 0.06" rgb2="0.95 0.95 0.95" width="64" height="64"/>
    <mesh name="air_bearing_s102501_mesh" file="air_bearing_s102501.stl"/>
    <mesh name="robot_sled_mesh" file="robot_sled.stl"/>
    <mesh name="target_sled_mesh" file="target_sled.stl"/>
    <mesh name="assembly_rail_mesh" file="assembly_rail.stl"/>
    <mesh name="truss_mesh" file="truss.stl"/>
    <mesh name="solar_panel_mesh" file="solar_panel.stl"/>
    <mesh name="cal_cube_mesh" file="cal_cube.stl"/>
    <mesh name="so101_base_link_mesh" file="so101_base_link.stl"/>
    <mesh name="so101_shoulder_link_mesh" file="so101_shoulder_link.stl"/>
    <mesh name="so101_upper_arm_link_mesh" file="so101_upper_arm_link.stl"/>
    <mesh name="so101_lower_arm_link_mesh" file="so101_lower_arm_link.stl"/>
    <mesh name="so101_wrist_link_mesh" file="so101_wrist_link.stl"/>
    <mesh name="so101_gripper_link_mesh" file="so101_gripper_link.stl"/>
    <mesh name="so101_moving_jaw_so101_v1_link_mesh" file="so101_moving_jaw_so101_v1_link.stl"/>

    <material name="granite" rgba="0.14 0.16 0.20 1"/>
    <material name="bumper" rgba="0.06 0.06 0.07 1"/>
    <material name="alu_6061" rgba="0.72 0.75 0.79 1"/>
    <material name="alu_silver" rgba="0.76 0.78 0.81 1"/>
    <material name="target_blue" rgba="0.18 0.52 0.85 1"/>
    <material name="so101_orange" rgba="0.72 0.135 0.010 1"/>
    <material name="pla_charcoal" rgba="0.08 0.09 0.10 1"/>
    <material name="truss_yellow" rgba="0.86 0.56 0.025 1"/>
    <material name="solar_dark" rgba="0.10 0.22 0.48 1"/>
    <material name="cal_red" rgba="0.68 0.10 0.11 1"/>
    <material name="grip_rubber" rgba="0.10 0.12 0.14 1"/>
    <material name="cassette_blue" rgba="0.14 0.36 0.68 1"/>
  </asset>

  <worldbody>
    <light pos="0.5 0.4 1.5" dir="0 0 -1" diffuse="0.9 0.9 0.9"/>
    <light pos="0.1 0.1 1.1" dir="0.3 0.3 -1" diffuse="0.45 0.48 0.55"/>

    <!-- Overhead Gantry Calibration Camera (feeds Gate G3 AprilTag detector!) -->
    <camera name="gantry_overhead" pos="{cpx:.4f} {cpy:.4f} {cpz:.4f}" xyaxes="1 0 0 0 1 0" fovy="{gantry['camera_fovy_deg']}"/>

    <!-- Grade 0 Granite Table: 1000 x 800 x 100 mm, top surface at Z = 0 -->
    <body name="granite_table" pos="{tcx:.4f} {tcy:.4f} {tcz:.4f}">
      <geom name="table_top" type="box" size="{fmt_vec(gt['size_half_m'])}" material="granite" friction="0.5 0.01 0.01"/>
      <geom name="bumper_front" type="box" pos="0 -0.410 {bz_local:.4f}" size="0.520 0.010 0.0125" material="bumper" friction="0.6 0.01 0.01"/>
      <geom name="bumper_rear"  type="box" pos="0  0.410 {bz_local:.4f}" size="0.520 0.010 0.0125" material="bumper" friction="0.6 0.01 0.01"/>
      <geom name="bumper_left"  type="box" pos="-0.510 0 {bz_local:.4f}" size="0.010 0.400 0.0125" material="bumper" friction="0.6 0.01 0.01"/>
      <geom name="bumper_right" type="box" pos=" 0.510 0 {bz_local:.4f}" size="0.010 0.400 0.0125" material="bumper" friction="0.6 0.01 0.01"/>
{chr(10).join(cass_xml)}
{chr(10).join(tag_xml)}
    </body>

    <!-- Floating Robot Base Sled ({rs['mass_kg']} kg + 0.632 kg SO-101) -->
    <body name="robot_base_sled" pos="{rx:.4f} {ry:.4f} {zh:.6f}">
      <joint name="robot_sled_x" type="slide" axis="1 0 0" damping="{damp_xy}"/>
      <joint name="robot_sled_y" type="slide" axis="0 1 0" damping="{damp_xy}"/>
      <joint name="robot_sled_yaw" type="hinge" axis="0 0 1" damping="{damp_yaw}"/>
      <inertial pos="{fmt_vec(rs['com_local_m'])}" mass="{rs['mass_kg']:.4f}" diaginertia="{fmt_vec(rs['diaginertia_kgm2'])}"/>
      <geom name="robot_sled_geom" type="mesh" mesh="robot_sled_mesh" material="alu_6061" friction="0.001 0.0001 0.0001"/>
      <site name="robot_pad_A" class="air_pad_site" pos=" 0.00000  0.1250 0.004"/>
      <site name="robot_pad_B" class="air_pad_site" pos="-0.10825 -0.0625 0.004"/>
      <site name="robot_pad_C" class="air_pad_site" pos=" 0.10825 -0.0625 0.004"/>
{ab_xml_robot}
      <site name="robot_sled_tag_site" pos="{fmt_vec(gantry['robot_sled_tag']['local_pos_m'])}" size="0.004" rgba="0 1 1 0.6"/>

      <!-- Official LeRobot SO-101 6-DOF Manipulator (so101_new_calib.urdf verbatim!) -->
      <body name="base_link" pos="{arm_mount_xyz}" quat="0.7071067812 0 0 0.7071067812">
        <inertial pos="0.0137179 -5.19711e-05 0.0334843" mass="0.147" fullinertia="0.000114686 0.000136117 0.000130364 -4.59787e-07 4.97151e-06 9.75275e-08"/>
        <geom name="so101_base_link_geom" type="mesh" mesh="so101_base_link_mesh" material="pla_charcoal"/>
        <body name="shoulder_link" pos="0.0388353 -8.97657e-09 0.0624" quat="1.760363785e-12 1.326794897e-06 -1 -1.326794897e-06">
          <joint name="shoulder_pan" type="hinge" axis="0 0 1" range="-1.91986 1.91986" class="sts3215_joint"/>
          <inertial pos="-0.0307604 -1.66727e-05 -0.0252713" mass="0.100006" fullinertia="8.3759e-05 8.10403e-05 2.39783e-05 7.55525e-08 -1.16342e-06 1.54663e-07"/>
          <geom name="so101_shoulder_link_geom" type="mesh" mesh="so101_shoulder_link_mesh" material="pla_charcoal"/>
          <body name="upper_arm_link" pos="-0.0303992 -0.0182778 -0.0542" quat="0.4999981634 -0.5 -0.5 -0.5000018366">
            <joint name="shoulder_lift" type="hinge" axis="0 0 1" range="-1.74533 1.74533" class="sts3215_joint"/>
            <inertial pos="-0.0898471 -0.00838224 0.0184089" mass="0.103" fullinertia="4.08002e-05 0.000147318 0.000142487 -1.97819e-05 -4.03016e-08 8.97326e-09"/>
            <geom name="so101_upper_arm_link_geom" type="mesh" mesh="so101_upper_arm_link_mesh" material="so101_orange"/>
            <body name="lower_arm_link" pos="-0.11257 -0.028 1.73763e-16" quat="0.7071054825 -4.376672558e-16 1.805564379e-16 0.7071080799">
              <joint name="elbow_flex" type="hinge" axis="0 0 1" range="-1.69 1.69" class="sts3215_joint"/>
              <inertial pos="-0.0980701 0.00324376 0.0182831" mass="0.104" fullinertia="2.87438e-05 0.000159844 0.00014529 7.41152e-06 1.26409e-06 -4.90188e-08"/>
              <geom name="so101_lower_arm_link_geom" type="mesh" mesh="so101_lower_arm_link_mesh" material="so101_orange"/>
              <body name="wrist_link" pos="-0.1349 0.0052 3.62355e-17" quat="0.7071054825 1.72955356e-15 -1.116241234e-15 -0.7071080799">
                <joint name="wrist_flex" type="hinge" axis="0 0 1" range="-1.65806 1.65806" class="sts3215_joint"/>
                <inertial pos="-0.000103312 -0.0386143 0.0281156" mass="0.079" fullinertia="3.68263e-05 2.5391e-05 2.1e-05 1.7893e-08 -5.28128e-08 3.6412e-06"/>
                <geom name="so101_wrist_link_geom" type="mesh" mesh="so101_wrist_link_mesh" material="so101_orange"/>
                <body name="gripper_link" pos="5.55112e-17 -0.0611 0.0181" quat="0.01721007249 -0.01720813346 0.7068986593 0.7068960171">
                  <joint name="wrist_roll" type="hinge" axis="0 0 1" range="-2.74385 2.84121" class="sts3215_joint"/>
                  <inertial pos="0.000213627 0.000245138 -0.025187" mass="0.087" fullinertia="2.75087e-05 4.33657e-05 3.45059e-05 -3.35241e-07 -5.7352e-06 -5.17847e-08"/>
                  <geom name="so101_gripper_link_vis" type="mesh" mesh="so101_gripper_link_mesh" material="so101_orange" class="visual_only"/>
                  <geom name="col_gripper_palm" type="box" pos="0.002 -0.001 -0.026" size="0.029 0.022 0.022" rgba="0.72 0.135 0.010 0.0" group="3"/>
                  <geom name="col_fixed_finger" type="box" pos="-0.0155 0.0 -0.078" size="0.0055 0.0075 0.024" rgba="0.72 0.135 0.010 0.0" group="3"/>
                  <geom name="pad_fixed_jaw" type="box" pos="-0.0085 0.0 -0.088" size="0.0015 0.0080 0.014" class="grip_pad"/>
                  <site name="gripperframe" pos="-0.0079 -0.000218121 -0.0981274" quat="1.326794897e-06 0 1 0" size="0.004" rgba="0 1 1 0.5"/>
                  <site name="so101_tcp" pos="-0.0079 -0.000218121 -0.0981274" quat="1.326794897e-06 0 1 0" size="0.004" rgba="0 0.8 1 0.4"/>
                  <site name="pinch_tcp" pos="0.0 0.0 -0.089" size="0.005" rgba="0.1 1 0.3 0.9"/>
                  <body name="moving_jaw_so101_v1_link" pos="0.0202 0.0188 -0.0234" quat="0.7071054825 0.7071080799 0 0">
                    <joint name="gripper" type="hinge" axis="0 0 1" range="-0.174533 1.74533" class="sts3215_joint"/>
                    <inertial pos="-0.00157495 -0.0300244 0.0192755" mass="0.012" fullinertia="6.61427e-06 1.89032e-06 5.28738e-06 -3.19807e-07 -5.90717e-09 -1.09945e-07"/>
                    <geom name="so101_moving_jaw_vis" type="mesh" mesh="so101_moving_jaw_so101_v1_link_mesh" material="so101_orange" class="visual_only"/>
                    <geom name="col_moving_finger" type="box" pos="-0.0047 -0.0546 0.0188" size="0.0055 0.024 0.0075" rgba="0.72 0.135 0.010 0.0" group="3"/>
                    <geom name="pad_moving_jaw" type="box" pos="-0.0117 -0.0646 0.0188" size="0.0015 0.014 0.0080" class="grip_pad"/>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>

    <!-- Floating Target Sled ({ts['mass_kg']} kg + {ts['rail_mass_kg']} kg rail) -->
    <body name="target_sled" pos="{tx:.4f} {ty:.4f} {zh:.6f}">
      <joint name="target_sled_x" type="slide" axis="1 0 0" damping="{damp_xy}"/>
      <joint name="target_sled_y" type="slide" axis="0 1 0" damping="{damp_xy}"/>
      <joint name="target_sled_yaw" type="hinge" axis="0 0 1" damping="{damp_yaw}"/>
      <inertial pos="{fmt_vec(ts['com_local_m'])}" mass="{ts['mass_kg']:.4f}" diaginertia="{fmt_vec(ts['diaginertia_kgm2'])}"/>
      <geom name="target_sled_geom" type="mesh" mesh="target_sled_mesh" material="target_blue" friction="0.001 0.0001 0.0001"/>
      <site name="target_pad_A" class="air_pad_site" pos=" 0.000  0.050 0.004"/>
      <site name="target_pad_B" class="air_pad_site" pos="-0.130 -0.050 0.004"/>
      <site name="target_pad_C" class="air_pad_site" pos=" 0.130 -0.050 0.004"/>
{ab_xml_target}
      <site name="target_sled_tag_site" pos="{fmt_vec(gantry['target_sled_tag']['local_pos_m'])}" size="0.004" rgba="0 1 1 0.6"/>
      <body name="assembly_rail" pos="{rlx:.4f} {rly:.4f} {rlz:.4f}">
        <inertial pos="0.0 0.0 0.015" mass="{ts['rail_mass_kg']:.4f}" diaginertia="3.075e-05 0.0024271 0.0024203"/>
        <geom name="assembly_rail_vis" type="mesh" mesh="assembly_rail_mesh" material="alu_silver" class="visual_only"/>
        <geom name="col_rail_core" type="box" pos="0 0 0.013" size="0.170 0.012 0.013" material="alu_silver" friction="0.8 0.02 0.01"/>
        <geom name="col_rail_pallet" type="box" pos="0 0 0.028" size="{pallet_sz}" material="alu_silver" friction="0.9 0.02 0.01"/>{funnel_xml}
{slots_xml}
      </body>
    </body>

{chr(10).join(spec_xml)}
  </worldbody>

  <contact>
    <exclude body1="robot_base_sled" body2="base_link"/>
    <exclude body1="robot_base_sled" body2="shoulder_link"/>
    <exclude body1="base_link" body2="shoulder_link"/>
    <exclude body1="shoulder_link" body2="upper_arm_link"/>
    <exclude body1="upper_arm_link" body2="lower_arm_link"/>
    <exclude body1="lower_arm_link" body2="wrist_link"/>
    <exclude body1="wrist_link" body2="gripper_link"/>
    <exclude body1="gripper_link" body2="moving_jaw_so101_v1_link"/>
    <exclude body1="target_sled" body2="assembly_rail"/>
  </contact>

  <actuator>
    <motor name="act_shoulder_pan"  joint="shoulder_pan"  ctrlrange="-{act['stall_torque_nm']} {act['stall_torque_nm']}"/>
    <motor name="act_shoulder_lift" joint="shoulder_lift" ctrlrange="-{act['stall_torque_nm']} {act['stall_torque_nm']}"/>
    <motor name="act_elbow_flex"    joint="elbow_flex"    ctrlrange="-{act['stall_torque_nm']} {act['stall_torque_nm']}"/>
    <motor name="act_wrist_flex"    joint="wrist_flex"    ctrlrange="-{act['stall_torque_nm']} {act['stall_torque_nm']}"/>
    <motor name="act_wrist_roll"    joint="wrist_roll"    ctrlrange="-{act['stall_torque_nm']} {act['stall_torque_nm']}"/>
    <motor name="act_gripper"       joint="gripper"       ctrlrange="-{act['stall_torque_nm']} {act['stall_torque_nm']}"/>
  </actuator>

  <sensor>
    <framepos name="robot_sled_pos" objtype="body" objname="robot_base_sled"/>
    <framepos name="target_sled_pos" objtype="body" objname="target_sled"/>
    <framepos name="tcp_pos" objtype="site" objname="gripperframe"/>
    <framepos name="pinch_tcp_pos" objtype="site" objname="pinch_tcp"/>
    <jointpos name="s_shoulder_pan"  joint="shoulder_pan"/>
    <jointpos name="s_shoulder_lift" joint="shoulder_lift"/>
    <jointpos name="s_elbow_flex"    joint="elbow_flex"/>
    <jointpos name="s_wrist_flex"    joint="wrist_flex"/>
    <jointpos name="s_wrist_roll"    joint="wrist_roll"/>
    <jointpos name="s_gripper"       joint="gripper"/>
    <actuatorfrc name="s_shoulder_lift_torque" actuator="act_shoulder_lift"/>
  </sensor>
</mujoco>
"""
    OUT_MJCF.write_text(xml, encoding="utf-8")
    print(f"[GEN] Wrote {OUT_MJCF.relative_to(ROOT)} ({len(xml):,} bytes)")


def sync_urdf(ssot: dict) -> None:
    txt = URDF_PATH.read_text(encoding="utf-8")
    specs = ssot["specimens"]
    for sname, s in specs.items():
        sx, sy, sz = s["pos_world_m"]
        yaw = s["yaw_rad"]
        pat = rf'(<joint name="fj_{sname}"[^>]*>\s*<origin xyz=")[^"]+(" rpy=")[^"]+(")'
        txt, n = re.subn(pat, rf'\g<1>{sx:.6f} {sy:.6f} {sz:.6f}\g<2>0 0 {yaw:.6f}\g<3>', txt, count=1, flags=re.S)
        assert n == 1, f"URDF joint fj_{sname} not updated (n={n})"
    # Sync raised EPDM bumpers, SO-101 base mount Z (+9 mm COTS air-bearing stackup), rail Z, and sled CoMs
    gt = ssot["environment"]["granite_table"]
    bz_local = float(gt["bumper_center_z_world_m"]) - float(gt["center_m"][2])
    txt = re.sub(r'(<origin xyz="0 -0\.410 )[\d\.]+(" rpy="0 0 0"/><geometry><box size="1\.040 0\.020 0\.025"/>)', rf'\g<1>{bz_local:.4f}\g<2>', txt)
    txt = re.sub(r'(<origin xyz="0 0\.410 )[\d\.]+(" rpy="0 0 0"/><geometry><box size="1\.040 0\.020 0\.025"/>)', rf'\g<1>{bz_local:.4f}\g<2>', txt)
    txt = re.sub(r'(<origin xyz="-0\.510 0 )[\d\.]+(" rpy="0 0 0"/><geometry><box size="0\.020 0\.800 0\.025"/>)', rf'\g<1>{bz_local:.4f}\g<2>', txt)
    txt = re.sub(r'(<origin xyz="0\.510 0 )[\d\.]+(" rpy="0 0 0"/><geometry><box size="0\.020 0\.800 0\.025"/>)', rf'\g<1>{bz_local:.4f}\g<2>', txt)
    arm_xyz = fmt_vec(ssot["upstream_arm"]["mount_pos_on_robot_sled_m"])
    txt = re.sub(r'(<joint name="so101_base_mount_joint" type="fixed">\s*<origin xyz=")[^"]+(")', rf'\g<1>{arm_xyz}\g<2>', txt, count=1, flags=re.S)
    rail_xyz = fmt_vec(ssot["sleds"]["target_sled"]["rail_local_pos_m"])
    txt = re.sub(r'(<joint name="target_rail_fixed" type="fixed">\s*<origin xyz=")[^"]+(")', rf'\g<1>{rail_xyz}\g<2>', txt, count=1, flags=re.S)
    rs_com = fmt_vec(ssot["sleds"]["robot_base_sled"]["com_local_m"])
    ts_com = fmt_vec(ssot["sleds"]["target_sled"]["com_local_m"])
    txt = re.sub(r'(<link name="robot_base_sled">\s*<inertial>\s*<origin xyz=")[^"]+(")', rf'\g<1>{rs_com}\g<2>', txt, count=1, flags=re.S)
    txt = re.sub(r'(<link name="target_sled">\s*<inertial>\s*<origin xyz=")[^"]+(")', rf'\g<1>{ts_com}\g<2>', txt, count=1, flags=re.S)
    # Remove any previously injected air-bearing block then add fresh S102501/S8013B06/S8013H03 pad links
    txt = re.sub(r'\n  <!-- COTS New Way S102501.*?<!-- /COTS New Way S102501 -->\n', "\n", txt, flags=re.S)
    ab_urdf = ['  <!-- COTS New Way S102501 + S8013B06 + S8013H03 + SMC KQ2L04-M3G -->']
    for parent_l, key in (("robot_base_sled", "robot_base_sled"), ("target_sled", "target_sled")):
        for pname, (px, py) in ssot["sleds"][key]["pads_local_xy_m"].items():
            ln = f"{parent_l}_pad_{pname}_s102501"
            ab_urdf.append(
                f'  <joint name="j_{ln}" type="fixed"><origin xyz="{px:.5f} {py:.5f} 0.0" rpy="0 0 0"/><parent link="{parent_l}"/><child link="{ln}"/></joint>\n'
                f'  <link name="{ln}"><visual><geometry><mesh filename="../assets/meshes/collision/air_bearing_s102501.stl"/></geometry><material name="pla_charcoal"/></visual></link>'
            )
    ab_urdf.append('  <!-- /COTS New Way S102501 -->')
    txt = txt.replace("</robot>", "\n" + "\n".join(ab_urdf) + "\n</robot>")
    URDF_PATH.write_text(txt, encoding="utf-8")
    print(f"[GEN] Synced COTS S102501 pads, bumpers, mount Z & specimens in {URDF_PATH.relative_to(ROOT)}")


def sync_usd(ssot: dict) -> None:
    from pxr import Gf, Usd, UsdGeom

    stage = Usd.Stage.Open(str(USD_PATH))
    assert stage is not None, f"Failed to open {USD_PATH}"
    stage.SetMetadata("upAxis", "Z")

    def set_xform(prim_path: str, pos_xyz, yaw_rad: float) -> None:
        prim = stage.GetPrimAtPath(prim_path)
        assert prim.IsValid(), f"USD prim missing: {prim_path}"
        t_attr = prim.GetAttribute("xformOp:translate")
        if t_attr:
            t_attr.Set(Gf.Vec3d(float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])))
        o_attr = prim.GetAttribute("xformOp:orient")
        if o_attr:
            o_attr.Set(Gf.Quatf(math.cos(yaw_rad / 2.0), 0.0, 0.0, math.sin(yaw_rad / 2.0)))

    cass = ssot["cassettes"]
    for cname, ccfg in cass["placements"].items():
        cap = cname[0].upper() + cname[1:]  # cassette_solar_left -> Cassette_solar_left
        cpath = None
        for p in stage.Traverse():
            if p.GetName().lower() == cname.lower():
                cpath = str(p.GetPath())
                break
        assert cpath is not None, f"USD cassette missing: {cname} ({cap})"
        wx, wy = ccfg["world_xy_m"]
        set_xform(cpath, [wx, wy, 0.0], ccfg["yaw_rad"])
        for wname, sign in (("Wall_L", -1.0), ("Wall_R", 1.0)):
            wp = stage.GetPrimAtPath(f"{cpath}/{wname}")
            if wp.IsValid():
                wp.GetAttribute("xformOp:translate").Set(Gf.Vec3d(sign * cass["wall_x_m"], 0.0, 0.013))

    for sname, s in ssot["specimens"].items():
        spath = None
        for p in stage.Traverse():
            if p.GetName() == sname:
                spath = str(p.GetPath())
                break
        assert spath is not None, f"USD specimen missing: {sname}"
        set_xform(spath, s["pos_world_m"], s["yaw_rad"])

    stage.GetRootLayer().Save()
    print(f"[GEN] Synced USD via pxr (cassette walls ±{cass['wall_x_m']*1000:.1f} mm, all 5 specimens) -> {USD_PATH.relative_to(ROOT)}")


def sync_mesh_manifest(ssot: dict) -> None:
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    manifest["ssot_schema_version"] = ssot["schema_version"]
    specs = ssot["specimens"]
    np_m = manifest.setdefault("nominal_placements_m", {})
    np_m["specimens"] = {k: list(v["pos_world_m"]) for k, v in specs.items()}
    np_m["specimen_yaw_deg"] = {k: round(math.degrees(v["yaw_rad"]), 3) for k, v in specs.items()}
    np_m["robot_sled"] = list(ssot["sleds"]["robot_base_sled"]["home_xy_m"]) + [0.0]
    np_m["target_sled"] = list(ssot["sleds"]["target_sled"]["home_xy_m"]) + [0.0]
    # Sync exact disk STL metadata (fixes stale 1599 -> 152 faces on so101_shoulder_link.stl!)
    for name, info in manifest.get("collision_stl", {}).items():
        stl_p = COL_DIR / f"{name}.stl"
        if stl_p.exists():
            m = trimesh.load(str(stl_p), force="mesh")
            info["verts"] = int(len(m.vertices))
            info["faces"] = int(len(m.faces))
            info["watertight"] = bool(m.is_watertight)
            info["size_bytes"] = int(stl_p.stat().st_size)
    MANIFEST_PATH.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"[GEN] Synced {MANIFEST_PATH.relative_to(ROOT)} from disk STLs + SSOT")


def write_scene_descriptor(ssot: dict) -> None:
    OUT_DESC.parent.mkdir(parents=True, exist_ok=True)
    OUT_DESC.write_text(json.dumps(ssot, indent=2), encoding="utf-8")
    print(f"[GEN] Wrote {OUT_DESC.relative_to(ROOT)} ({OUT_DESC.stat().st_size:,} bytes)")


def main() -> None:
    ssot = yaml.safe_load(SSOT_PATH.read_text(encoding="utf-8"))
    generate_mjcf(ssot)
    sync_urdf(ssot)
    sync_usd(ssot)
    sync_mesh_manifest(ssot)
    write_scene_descriptor(ssot)
    print("[GEN] SSOT generation complete.")


if __name__ == "__main__":
    main()
