#!/usr/bin/env python3
"""
Staride Air-Bearing POC Testbed — Strict Binary Gate Checker (G0..G7)
Usage:
  .venv\\Scripts\\python.exe scripts/check_gate.py --gate G0
  .venv\\Scripts\\python.exe scripts/check_gate.py --all
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PY = str(ROOT / ".venv" / "Scripts" / "python.exe")


def check_g0() -> tuple[bool, str]:
    checks = []
    pj = ROOT / ".agents" / "plugins" / "staride-orbital-robotics" / "plugin.json"
    if not pj.exists():
        return False, "Missing plugin.json"
    data = json.loads(pj.read_text(encoding="utf-8"))
    allowed = {"name", "displayName", "version", "description", "logo", "suggestedPrompts", "author", "homepage", "repository", "disabled"}
    extra = set(data.keys()) - allowed
    if extra:
        return False, f"Invalid plugin.json top-level fields: {extra}"
    skills = list((pj.parent / "skills").glob("*/SKILL.md"))
    if len(skills) != 5:
        return False, f"Expected 5 plugin skills, found {len(skills)}"
    checks.append("plugin(5 skills)")

    if not (ROOT / "third_party" / "LOCK.md").exists():
        return False, "Missing third_party/LOCK.md"
    if not (ROOT / "docs" / "TASK_GATES.md").exists():
        return False, "Missing docs/TASK_GATES.md"
    checks.append("LOCK+TASK_GATES")

    code = (
        "import mujoco, pxr, cv2, yaml, pytest, so101_sim2real; "
        "assert mujoco.__version__ == '4.2.0', mujoco.__version__; "
        "assert hasattr(cv2, 'aruco'), 'missing cv2.aruco'; "
        "print('IMPORTS_OK')"
    )
    r = subprocess.run([PY, "-c", code], capture_output=True, text=True)
    if r.returncode != 0 or "IMPORTS_OK" not in r.stdout:
        return False, f"venv import check failed: {r.stderr.strip() or r.stdout.strip()}"
    checks.append("venv(mujoco=4.2.0,so101_sim2real,aruco)")
    return True, " | ".join(checks)


def check_g1() -> tuple[bool, str]:
    if not (ROOT / "spec" / "staride_ssot.yaml").exists():
        return False, "Missing spec/staride_ssot.yaml"
    r = subprocess.run([PY, str(ROOT / "scripts" / "validate_asset_parity.py")], capture_output=True, text=True)
    if r.returncode != 0:
        return False, f"validate_asset_parity failed (exit {r.returncode})"
    rep = json.loads((ROOT / "reports" / "asset_parity_report.json").read_text(encoding="utf-8"))
    ok = bool(rep.get("all_checks_passed"))
    n_pass = sum(1 for v in rep.get("checks", {}).values() if v)
    n_tot = len(rep.get("checks", {}))
    return ok, f"parity {n_pass}/{n_tot}"


def check_pytest(test_file: str) -> tuple[bool, str]:
    p = ROOT / "tests" / test_file
    if not p.exists():
        return False, f"Missing tests/{test_file}"
    r = subprocess.run([PY, "-m", "pytest", str(p), "-q"], capture_output=True, text=True)
    msg = (r.stdout.strip().splitlines() or [r.stderr.strip()])[-1]
    return r.returncode == 0, msg


def check_stage_report(stage: int) -> tuple[bool, str]:
    rp = ROOT / "reports" / f"bench_stage{stage}_report.json"
    if not rp.exists():
        return False, f"Missing {rp.name}"
    rep = json.loads(rp.read_text(encoding="utf-8"))
    ok = (
        rep.get("picked_count") == 4
        and rep.get("docked_count") == 4
        and rep.get("worst_penetration_mm", 99) <= 2.0
        and rep.get("max_knock_mm", 99) <= 3.0
        and rep.get("min_pad_fz_n", 0.0) >= 1.5
    )
    return ok, (
        f"pick={rep.get('picked_count')}/4 dock={rep.get('docked_count')}/4 "
        f"pen={rep.get('worst_penetration_mm')}mm knock={rep.get('max_knock_mm')}mm "
        f"min_fz={rep.get('min_pad_fz_n')}N"
    )


def check_g7() -> tuple[bool, str]:
    tp = ROOT / "tests" / "test_html_fk_parity.mjs"
    if not tp.exists():
        return False, "Missing tests/test_html_fk_parity.mjs"
    r = subprocess.run(["node", str(tp)], capture_output=True, text=True)
    msg = (r.stdout.strip().splitlines() or [r.stderr.strip()])[-1]
    return r.returncode == 0, msg


GATES = {
    "G0": check_g0,
    "G1": check_g1,
    "G2": lambda: check_pytest("test_g2_st3215.py"),
    "G3": lambda: check_pytest("test_g3_apriltag.py"),
    "G4": lambda: check_stage_report(1),
    "G5": lambda: check_stage_report(2),
    "G6": lambda: check_stage_report(3),
    "G7": check_g7,
}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gate", choices=list(GATES.keys()))
    ap.add_argument("--all", action="store_true")
    args = ap.parse_args()
    targets = list(GATES.keys()) if args.all else ([args.gate] if args.gate else ["G0"])
    all_ok = True
    for g in targets:
        ok, detail = GATES[g]()
        status = "PASS" if ok else "FAIL"
        print(f"[{status}] {g}: {detail}")
        if not ok:
            all_ok = False
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
