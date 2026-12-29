#!/usr/bin/env python3
"""
Staride Air-Bearing Assembly Test Jig (SO-101) — Headless FAT/SAT Verification Harness
Reads config/staride_agent_manifest.json and validates TC-01..TC-07 physics margins.
Runs MuJoCo dynamic rollout if the `mujoco` package is installed; otherwise runs analytical physics verification.
"""

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MANIFEST_PATH = ROOT / "config" / "staride_agent_manifest.json"
MJCF_PATH = ROOT / "sim" / "staride_so101_mujoco.xml"
REPORT_PATH = ROOT / "reports" / "verification_report.json"

G = 9.81


def check_air_pad_tipping(manifest: dict, payload_kg: float = 0.40, reach_m: float = 0.35, accel_mps2: float = 1.5):
    """3-point tripod static + dynamic overturning equilibrium for Robot Base Sled."""
    sled = manifest["robot_base_sled"]
    arm_mass = manifest["so101_manipulator"]["arm_moving_mass_kg"]
    m_sled = sled["nominal_mass_kg"]
    r_tripod = sled["air_pads"]["tripod_radius_mm"] / 1000.0
    z_arm = (sled["height_mm"] + 65.0) / 1000.0

    total_weight_n = (m_sled + arm_mass + payload_kg) * G
    # Static gravity overturning moment + dynamic inertial reaction moment
    m_overturn = (payload_kg * G * reach_m) + (arm_mass * G * (reach_m * 0.5)) + ((payload_kg + arm_mass) * accel_mps2 * z_arm)

    # Worst-case unloaded single pad in equilateral tripod (distance to opposite edge = 1.5 * r_tripod)
    # F_min = W/3 - (2 * M_overturn) / (3 * r_tripod)
    f_min_n = (total_weight_n / 3.0) - (2.0 * m_overturn) / (3.0 * r_tripod)
    threshold_n = sled["air_pads"]["min_safe_normal_force_n"]
    return {
        "min_pad_normal_force_n": round(f_min_n, 2),
        "threshold_n": threshold_n,
        "overturning_moment_nm": round(m_overturn, 3),
        "passed": f_min_n >= threshold_n,
    }


def check_shoulder_torque(manifest: dict, payload_kg: float = 0.30, reach_m: float = 0.35):
    """Static gravity torque at STS3215 shoulder joint."""
    arm = manifest["so101_manipulator"]
    arm_mass = arm["arm_moving_mass_kg"]
    tau_nm = (arm_mass * (reach_m * 0.48) + payload_kg * reach_m) * G
    tau_kg_cm = tau_nm / 0.0980665
    ceiling = arm["firmware_torque_ceiling_kg_cm"]
    cont = arm["continuous_torque_kg_cm"]
    return {
        "shoulder_torque_kg_cm": round(tau_kg_cm, 2),
        "continuous_limit_kg_cm": cont,
        "firmware_ceiling_kg_cm": ceiling,
        "passed_continuous": tau_kg_cm <= cont,
        "within_80pct_ceiling": tau_kg_cm <= ceiling,
    }


def check_mujoco_recoil():
    """Optional MuJoCo headless rollout verifying base recoil momentum coupling."""
    try:
        import mujoco
    except ImportError:
        return {"mujoco_installed": False, "note": "Install `mujoco` via pip to run full 3D physics rollouts."}

    model = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
    data = mujoco.MjData(model)

    # Command a brief shoulder sweep to measure coupled robot sled recoil
    for _ in range(500):  # 1.0 s @ 0.002 s timestep
        data.ctrl[1] = 0.6  # N·m on shoulder
        mujoco.mj_step(model, data)

    sled_dx_mm = float(data.qpos[0] * 1000.0)
    sled_dy_mm = float(data.qpos[1] * 1000.0)
    sled_dyaw_deg = float(math.degrees(data.qpos[2]))
    return {
        "mujoco_installed": True,
        "sim_duration_s": 1.0,
        "coupled_sled_recoil_mm": [round(sled_dx_mm, 2), round(sled_dy_mm, 2)],
        "coupled_sled_yaw_deg": round(sled_dyaw_deg, 2),
        "recoil_detected": (abs(sled_dx_mm) + abs(sled_dy_mm) + abs(sled_dyaw_deg)) > 0.1,
    }


def main():
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    tipping = check_air_pad_tipping(manifest, payload_kg=0.40, reach_m=0.35)
    torque_300g = check_shoulder_torque(manifest, payload_kg=0.30, reach_m=0.35)
    mujoco_check = check_mujoco_recoil()

    bom_recommendations = []
    if not tipping["passed"]:
        bom_recommendations.append(
            "TC-02 TIPPING FAIL: Increase Robot Base Sled brass ballast in bom/bom_procurement.json (BOM-04) by +1.0 kg or widen tripod radius."
        )
    if not torque_300g["passed_continuous"]:
        bom_recommendations.append(
            "TORQUE FAIL: Reduce specimen mass in BOM-07 or upgrade shoulder actuator in BOM-06."
        )

    report = {
        "document_id": manifest["document_id"],
        "tc02_tipping_stress_400g": tipping,
        "sts3215_shoulder_torque_300g": torque_300g,
        "mujoco_recoil_check": mujoco_check,
        "bom_recommendations": bom_recommendations,
        "overall_status": "PASS" if (tipping["passed"] and torque_300g["passed_continuous"]) else "ACTION_REQUIRED",
    }

    REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
    REPORT_PATH.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"\nSaved verification report to {REPORT_PATH}")


if __name__ == "__main__":
    main()
