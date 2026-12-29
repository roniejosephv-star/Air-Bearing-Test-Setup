#!/usr/bin/env python3
"""
Staride 1-G Air-Bearing POC Test Bench — ST-3215 Bench SysID Wrapper (Option B)

Thin wrapper around pinned upstream `Aron0709/so101-sim2real` (`so101_sim2real.sysid`
and `so101_sim2real.feetech`). Enforces the 12.0 kg·cm (40% stall) safety ceiling on
all 6 Feetech ST-3215-C047 servos before energizing torque!

Usage:
  # Dry-run self-test in sim (verifies fit_servo pipeline end-to-end without hardware):
  .venv\\Scripts\\python.exe scripts/hw_bringup/run_real_sysid.py --dry-run

  # Real hardware (air bearings OFF, robot clamped, E-stop in hand):
  .venv\\Scripts\\python.exe scripts/hw_bringup/run_real_sysid.py --port COM4 --joint 1 --output reports/real_sysid_fit.json
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from so101_sim2real.feetech import STS3215
from so101_sim2real.robot import JOINT_NAMES, N_JOINTS
from so101_sim2real.servo import NOMINAL
from so101_sim2real.sim import ARM_XML, SimRobot, load_model
from so101_sim2real.sysid import StepLog, StepSimulator, fit_servo, run_step, step_profile

PRD_TORQUE_LIMIT_PER_MILLE = 400  # 40% of 30 kg·cm stall = 12.0 kg·cm PRD safety ceiling


def enforce_torque_cap_hint() -> str:
    return f"STS3215.TORQUE_LIMIT (addr={STS3215.TORQUE_LIMIT.address}) <= {PRD_TORQUE_LIMIT_PER_MILLE} (12.0 kg·cm)"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=str, default=None, help="Serial port (e.g. COM4 or /dev/ttyACM0)")
    ap.add_argument("--joint", type=int, default=1, help="Joint index 0..5 (1 = shoulder_lift)")
    ap.add_argument("--amplitude-rad", type=float, default=0.18)
    ap.add_argument("--dry-run", action="store_true", help="Run synthetic closed-loop SysID verification")
    ap.add_argument("--output", type=Path, default=None)
    args = ap.parse_args()

    print(f"[SYSID] Safety invariant: {enforce_torque_cap_hint()}")
    q0 = np.array([0.0, -0.45, 0.35, 0.15, -1.57, 0.0], dtype=float)

    if args.dry_run or not args.port:
        if not args.dry_run:
            print("[SYSID] No --port supplied; running --dry-run synthetic verification.")
        sim_true = SimRobot(model=load_model(ARM_XML))
        true_p = NOMINAL.with_(kp=24.0, kd=1.1, latency=0.012)
        servos = [NOMINAL] * N_JOINTS
        servos[args.joint] = true_p
        sim_true.set_servo_params(servos)
        t, q_cmd = step_profile(args.joint, q0, amplitude=args.amplitude_rad, duration=0.5, rate=50.0, t_step=0.08)
        q_meas = run_step(sim_true, args.joint, t, q_cmd, q0)
        log = StepLog(joint=args.joint, t=t, q_cmd=q_cmd, q_meas=q_meas, q0=q0)
        res = fit_servo(
            [log],
            base=NOMINAL,
            kp_grid=(15.0, 25.0, 35.0),
            kd_grid=(0.6, 1.1, 1.8),
            latency_grid=(0.008, 0.012, 0.016),
            refine_top=1,
            maxiter=20,
            sim=StepSimulator(NOMINAL),
        )
        out = {
            "mode": "dry-run",
            "joint": JOINT_NAMES[args.joint],
            "true": {"kp": true_p.kp, "kd": true_p.kd, "latency_s": true_p.latency},
            "fitted": {"kp": round(res.params.kp, 3), "kd": round(res.params.kd, 3), "latency_s": round(res.params.latency, 4)},
            "rmse_rad": round(res.rmse, 5),
            "safety_torque_limit_per_mille": PRD_TORQUE_LIMIT_PER_MILLE,
            "pass": bool(res.rmse < 0.015),
        }
        print(f"[SYSID] dry-run {out['joint']} | fit kp={out['fitted']['kp']} kd={out['fitted']['kd']} lat={out['fitted']['latency_s']}s | rmse={out['rmse_rad']} rad | {'PASS' if out['pass'] else 'FAIL'}")
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(out, indent=2), encoding="utf-8")
        sys.exit(0 if out["pass"] else 1)

    # Real hardware path: explicitly invoke upstream Feetech serial recorder safely
    import serial
    from so101_sim2real.feetech import FeetechBus
    from so101_sim2real.real import RealRobot

    ser = serial.Serial(args.port, baudrate=1_000_000, timeout=0.02)
    try:
        bus = FeetechBus(ser)
        for sid in range(1, 7):
            bus.write_register(sid, STS3215.TORQUE_LIMIT, PRD_TORQUE_LIMIT_PER_MILLE)
        robot = RealRobot(bus)
        t, q_cmd = step_profile(args.joint, q0, amplitude=args.amplitude_rad, duration=0.8, rate=50.0, t_step=0.1)
        robot.write_joint_targets(q0)
        time.sleep(1.0)
        q_meas = np.empty_like(t)
        target = q0.copy()
        t0 = time.time()
        for i, ti in enumerate(t):
            while time.time() - t0 < ti:
                time.sleep(0.001)
            q_meas[i] = robot.read_joint_positions()[args.joint]
            target[args.joint] = q_cmd[i]
            robot.write_joint_targets(target)
        log = StepLog(joint=args.joint, t=t, q_cmd=q_cmd, q_meas=q_meas, q0=q0)
        res = fit_servo([log], base=NOMINAL, sim=StepSimulator(NOMINAL))
        out = {
            "mode": f"hardware:{args.port}",
            "joint": JOINT_NAMES[args.joint],
            "fitted": {"kp": round(res.params.kp, 3), "kd": round(res.params.kd, 3), "latency_s": round(res.params.latency, 4)},
            "rmse_rad": round(res.rmse, 5),
            "safety_torque_limit_per_mille": PRD_TORQUE_LIMIT_PER_MILLE,
        }
        print(json.dumps(out, indent=2))
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(out, indent=2), encoding="utf-8")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
