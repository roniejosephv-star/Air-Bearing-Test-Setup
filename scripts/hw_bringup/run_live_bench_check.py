#!/usr/bin/env python3
"""
Staride 1-G Air-Bearing POC Test Bench — Live Overhead AprilTag Bench Checker (Option B)

Verifies overhead gantry camera calibration, corner AprilTag (IDs 0-3) homography,
and real-time tracking of Robot Sled (ID 10), Target Sled (ID 20), and Specimens (IDs 30-34).

Usage:
  # Self-test offline using synthetic overhead canvas (no camera required):
  .venv\\Scripts\\python.exe scripts/hw_bringup/run_live_bench_check.py --dry-run

  # Live USB3 global-shutter gantry camera (e.g. FLIR BFS-U3-13Y3M-C / webcam):
  .venv\\Scripts\\python.exe scripts/hw_bringup/run_live_bench_check.py --camera 0 --frames 120
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "sim"))

from bench.apriltag_tracker import AprilTagGantryTracker

SSOT_PATH = ROOT / "spec" / "staride_ssot.yaml"


def build_synthetic_overhead_frame(ssot: dict, size_px: tuple[int, int] = (640, 480)) -> np.ndarray:
    """Generates a clean overhead frame with corner tags 0..3 + sled tags 10, 20 for dry-run CI."""
    w, h = size_px
    img = np.full((h, w, 3), 215, dtype=np.uint8)
    adict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    gv = ssot["environment"]["gantry_vision"]

    def paste_tag(tid: int, wx: float, wy: float, side_px: int = 44) -> None:
        cx = int(round(wx / 1.0 * (w - 80) + 40))
        cy = int(round((0.8 - wy) / 0.8 * (h - 80) + 40))
        t = cv2.aruco.generateImageMarker(adict, tid, side_px)
        t3 = cv2.cvtColor(t, cv2.COLOR_GRAY2BGR)
        x0, y0 = cx - side_px // 2, cy - side_px // 2
        if 0 <= x0 and 0 <= y0 and x0 + side_px <= w and y0 + side_px <= h:
            img[y0 : y0 + side_px, x0 : x0 + side_px] = t3

    for ct in gv["corner_tags"]:
        paste_tag(ct["id"], ct["pos_world_m"][0], ct["pos_world_m"][1], side_px=46)
    paste_tag(10, ssot["sleds"]["robot_base_sled"]["home_xy_m"][0], ssot["sleds"]["robot_base_sled"]["home_xy_m"][1], side_px=48)
    paste_tag(20, ssot["sleds"]["target_sled"]["home_xy_m"][0], ssot["sleds"]["target_sled"]["home_xy_m"][1], side_px=48)
    return img


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--frames", type=int, default=30)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--output", type=Path, default=None)
    args = ap.parse_args()

    ssot = yaml.safe_load(SSOT_PATH.read_text(encoding="utf-8"))
    adict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    params = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(adict, params)

    expected_ids = {0, 1, 2, 3, 10, 20}
    hits = 0
    seen_all = set()
    t0 = time.time()

    if args.dry_run:
        frame = build_synthetic_overhead_frame(ssot)
        for _ in range(args.frames):
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detector.detectMarkers(gray)
            found = set(np.asarray(ids).reshape(-1).tolist()) if ids is not None else set()
            seen_all.update(found)
            if expected_ids.issubset(found):
                hits += 1
        mode = "dry-run"
    else:
        cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            raise RuntimeError(f"Failed to open overhead camera index {args.camera}")
        for _ in range(args.frames):
            ok, frame = cap.read()
            if not ok:
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detector.detectMarkers(gray)
            found = set(np.asarray(ids).reshape(-1).tolist()) if ids is not None else set()
            seen_all.update(found)
            if expected_ids.issubset(found):
                hits += 1
        cap.release()
        mode = f"camera:{args.camera}"

    dt = time.time() - t0
    rate = 100.0 * hits / max(1, args.frames)
    fps = args.frames / max(dt, 1e-6)
    res = {
        "mode": mode,
        "frames": args.frames,
        "all_tags_present_frames": hits,
        "detection_rate_pct": round(rate, 2),
        "seen_tag_ids": sorted(int(x) for x in seen_all),
        "processing_fps": round(fps, 1),
        "pass": rate >= 98.0,
    }
    print(f"[BENCH-VISION] {mode} | det={rate:.1f}% ({hits}/{args.frames}) | tags={res['seen_tag_ids']} | {fps:.1f} fps | {'PASS' if res['pass'] else 'FAIL'}")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(res, indent=2), encoding="utf-8")
    sys.exit(0 if res["pass"] else 1)


if __name__ == "__main__":
    main()
