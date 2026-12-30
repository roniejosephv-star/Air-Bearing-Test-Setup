#!/usr/bin/env python3
"""
Staride 1-G Air-Bearing POC Test Bench — Perturbation & Robustness Sweep Matrix (Gate G8)

Sweeps Stage 3 (dual-floating) across real physical lab disturbances:
  - Granite micro-slope (0.0 -> 0.005 mm/m -> 0.02 mm/m -> 0.087 mm/m stress)
  - Umbilical/tether rotational stiffness (0.0 -> 0.6 -> 1.2 -> 2.5 N·m/rad)
  - Robot sled mass (4.0 kg baseline vs 5.0 kg with +1.0 kg brass ballast)
  - AprilTag overhead latency & dropout (0 ms / 0% -> 24 ms / 2% -> 48 ms / 5% stress)

Usage:
  .venv\\Scripts\\python.exe -u sim/run_perturbation_sweep.py
"""
from __future__ import annotations

import concurrent.futures
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))

from run_bench_stage import run_bench_stage

OUT_JSON = ROOT / "reports" / "perturbation_sweep_report.json"

SWEEP_CASES = [
    {"id": "S3_baseline_clean", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.0, "tether_k_nm": 1.2, "noisy_vision": False, "lat_steps": 0, "drop_p": 0.0},
    {"id": "S3_nominal_noisy", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.000286, "tether_k_nm": 1.2, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
    {"id": "S3_ballast_5kg", "stage": 3, "sled_mass_kg": 5.0, "micro_slope_deg": 0.000286, "tether_k_nm": 1.2, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
    {"id": "S3_slope_0p02mmm", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.001146, "tether_k_nm": 1.2, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
    {"id": "S3_slope_stress", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.005, "tether_k_nm": 1.2, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
    {"id": "S3_tether_soft_0p6", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.0, "tether_k_nm": 0.6, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
    {"id": "S3_tether_stiff_2p5", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.0, "tether_k_nm": 2.5, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
    {"id": "S3_untethered_0", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.0, "tether_k_nm": 0.0, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
    {"id": "S3_vision_stress_48ms", "stage": 3, "sled_mass_kg": 4.0, "micro_slope_deg": 0.000286, "tether_k_nm": 1.2, "noisy_vision": True, "lat_steps": 6, "drop_p": 0.05},
    {"id": "S2_ballast_5kg", "stage": 2, "sled_mass_kg": 5.0, "micro_slope_deg": 0.000286, "tether_k_nm": 1.2, "noisy_vision": True, "lat_steps": 3, "drop_p": 0.02},
]


def _run_case(case: dict) -> dict:
    # Write to temp report & traj so canonical bench_stage* & staride_replay_v2_stage* are NEVER overwritten!
    tmp_rep = ROOT / "reports" / f"_sweep_{case['id']}.json"
    tmp_traj = ROOT / "reports" / "trajectories" / f"_sweep_{case['id']}.json"
    rep = run_bench_stage(
        stage=case["stage"],
        record_video=False,
        sled_mass_kg=case["sled_mass_kg"],
        micro_slope_deg=case["micro_slope_deg"],
        tether_k_nm=case["tether_k_nm"],
        noisy_vision=case["noisy_vision"],
        vision_latency_steps=case["lat_steps"],
        vision_dropout_prob=case["drop_p"],
        report_out=tmp_rep,
        traj_out=tmp_traj,
    )
    if tmp_rep.exists():
        tmp_rep.unlink()
    if tmp_traj.exists():
        tmp_traj.unlink()
    tr = rep["modules"]["truss_right"]
    return {
        "id": case["id"],
        "stage": case["stage"],
        "sled_mass_kg": case["sled_mass_kg"],
        "micro_slope_deg": case["micro_slope_deg"],
        "tether_k_nm": case["tether_k_nm"],
        "noisy_vision": case["noisy_vision"],
        "lat_ms": case["lat_steps"] * 8,
        "dropout_pct": round(case["drop_p"] * 100, 1),
        "picked": rep["picked_count"],
        "docked": rep["docked_count"],
        "rms_tau2_kgcm": rep["rms_tau2_kgcm"],
        "peak_tau2_kgcm": rep["peak_tau2_kgcm"],
        "recoil_r_mm": rep["max_sled_recoil_mm"],
        "recoil_r_deg": rep["max_sled_yaw_deg"],
        "recoil_t_mm": rep["max_target_recoil_mm"],
        "min_pad_fz_n": rep["min_pad_fz_n"],
        "worst_pen_mm": rep["worst_penetration_mm"],
        "max_knock_mm": rep["max_knock_mm"],
        "truss_right_pinch_n": [tr["pinch_fixed_n"], tr["pinch_moving_n"]],
        "truss_right_xy_mm": tr["slot_xy_err_mm"],
        "truss_right_tilt_deg": tr["upright_tilt_deg"],
        "pass": bool(
            rep["picked_count"] == 4
            and rep["docked_count"] == 4
            and rep["min_pad_fz_n"] >= 1.5
            and rep["worst_penetration_mm"] <= 2.0
            and rep["max_knock_mm"] <= 3.0
        ),
    }


def main() -> None:
    t0 = time.time()
    print(f"Running {len(SWEEP_CASES)} perturbation sweep cases (max_workers=4)...")
    results = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=4) as ex:
        futs = {ex.submit(_run_case, c): c["id"] for c in SWEEP_CASES}
        for fut in concurrent.futures.as_completed(futs):
            res = fut.result()
            results.append(res)
            tag = "PASS" if res["pass"] else "FAIL"
            print(
                f"  [{tag}] {res['id']:22s} | {res['picked']}/4 {res['docked']}/4 | "
                f"R={res['recoil_r_mm']:5.1f}mm/{res['recoil_r_deg']:4.1f}° T={res['recoil_t_mm']:4.1f}mm | "
                f"Fz={res['min_pad_fz_n']:5.2f}N | tr_pinch={res['truss_right_pinch_n']} tilt={res['truss_right_tilt_deg']:.2f}°"
            )

    order = {c["id"]: i for i, c in enumerate(SWEEP_CASES)}
    results.sort(key=lambda r: order[r["id"]])
    payload = {
        "schema": "staride_perturbation_sweep_v1",
        "cases": results,
        "pass_count": sum(1 for r in results if r["pass"]),
        "total_cases": len(results),
        "wall_time_s": round(time.time() - t0, 1),
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\nSweep complete: {payload['pass_count']}/{payload['total_cases']} PASS in {payload['wall_time_s']} s -> {OUT_JSON.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
