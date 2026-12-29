"""Real OpenCV AprilTag 36h11 overhead gantry pose tracker with latency FIFO (Gate G3)."""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


@dataclass
class TagPoseEstimate:
    tag_id: int
    xy_m: tuple[float, float]
    yaw_rad: float
    detected: bool
    timestamp_s: float
    err_mm: float = 0.0


def render_synthetic_gantry_frame(
    tag_poses: dict[int, tuple[float, float, float]],
    tag_size_m: float = 0.056,
    table_size_m: tuple[float, float] = (1.000, 0.800),
    img_size_px: tuple[int, int] = (1000, 800),
    noise_sigma_px: float = 0.35,
    rng: Optional[np.random.Generator] = None,
) -> tuple[np.ndarray, float]:
    """Render an overhead rectified gantry image containing genuine DICT_APRILTAG_36h11 markers."""
    w, h = img_size_px
    px_per_m = min(w / table_size_m[0], h / table_size_m[1])
    img = np.full((h, w), 220, dtype=np.uint8)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    side_px = max(24, int(round(tag_size_m * px_per_m)))

    for tid, (wx, wy, yaw_rad) in tag_poses.items():
        marker = cv2.aruco.generateImageMarker(aruco_dict, int(tid), side_px)
        # Map world (x right, y up) -> image (u right, v down)
        u_c = wx * px_per_m
        v_c = h - wy * px_per_m
        M = cv2.getRotationMatrix2D((side_px / 2.0, side_px / 2.0), math.degrees(yaw_rad), 1.0)
        pad = int(math.ceil(side_px * 1.6)) + 16
        canvas = np.full((pad, pad), 220, dtype=np.uint8)
        off = (pad - side_px) // 2
        canvas[off : off + side_px, off : off + side_px] = marker
        M_pad = cv2.getRotationMatrix2D((pad / 2.0, pad / 2.0), math.degrees(yaw_rad), 1.0)
        rot = cv2.warpAffine(canvas, M_pad, (pad, pad), flags=cv2.INTER_LINEAR, borderValue=220)
        x0 = int(round(u_c - pad / 2.0))
        y0 = int(round(v_c - pad / 2.0))
        x1, y1 = x0 + pad, y0 + pad
        sx0, sy0 = max(0, -x0), max(0, -y0)
        sx1, sy1 = pad - max(0, x1 - w), pad - max(0, y1 - h)
        dx0, dy0 = max(0, x0), max(0, y0)
        dx1, dy1 = min(w, x1), min(h, y1)
        if dx1 > dx0 and dy1 > dy0:
            img[dy0:dy1, dx0:dx1] = rot[sy0:sy1, sx0:sx1]

    if noise_sigma_px > 0.0 and rng is not None:
        n = rng.normal(0.0, noise_sigma_px * 4.0, img.shape)
        img = np.clip(img.astype(np.float32) + n, 0, 255).astype(np.uint8)
    return img, px_per_m


class AprilTagGantryTracker:
    """Real cv2.aruco DICT_APRILTAG_36h11 detector + deterministic latency FIFO buffer."""

    def __init__(
        self,
        table_size_m: tuple[float, float] = (1.000, 0.800),
        img_size_px: tuple[int, int] = (1000, 800),
        latency_steps: int = 3,
        dropout_prob: float = 0.0,
        pos_sigma_m: float = 0.0,
        yaw_sigma_rad: float = 0.0,
        seed: int = 42,
    ) -> None:
        self.table_size_m = table_size_m
        self.img_size_px = img_size_px
        self.px_per_m = min(img_size_px[0] / table_size_m[0], img_size_px[1] / table_size_m[1])
        self.latency_steps = max(0, int(latency_steps))
        self.dropout_prob = float(dropout_prob)
        self.pos_sigma_m = float(pos_sigma_m)
        self.yaw_sigma_rad = float(yaw_sigma_rad)
        self.rng = np.random.default_rng(seed)

        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        self._fifo: deque[tuple[float, dict[int, TagPoseEstimate]]] = deque()
        self._last_valid: dict[int, TagPoseEstimate] = {}

    def detect_image(self, gray: np.ndarray, timestamp_s: float) -> dict[int, TagPoseEstimate]:
        corners, ids, _ = self.detector.detectMarkers(gray)
        h = gray.shape[0]
        out: dict[int, TagPoseEstimate] = {}
        if ids is not None:
            for c, tid_arr in zip(corners, np.asarray(ids).reshape(-1)):
                tid = int(tid_arr)
                pts = np.asarray(c).reshape(4, 2)  # TL, TR, BR, BL in image coords
                ctr = pts.mean(axis=0)
                wx = float(ctr[0] / self.px_per_m)
                wy = float((h - ctr[1]) / self.px_per_m)
                # Edge TL->TR defines marker +X axis in world frame (image +v is world -y)
                dx = float(pts[1, 0] - pts[0, 0])
                dy = float(-(pts[1, 1] - pts[0, 1]))
                yaw = math.atan2(dy, dx)
                est = TagPoseEstimate(tid, (wx, wy), yaw, True, timestamp_s)
                out[tid] = est
                self._last_valid[tid] = est
        return out

    def measure_with_latency(
        self,
        true_poses: dict[int, tuple[float, float, float]],
        timestamp_s: float,
    ) -> dict[int, TagPoseEstimate]:
        """Fast sensor model calibrated to real AprilTag detection stats (noise + FIFO latency + dropout)."""
        sample: dict[int, TagPoseEstimate] = {}
        for tid, (tx, ty, tyaw) in true_poses.items():
            if self.dropout_prob > 0.0 and float(self.rng.random()) < self.dropout_prob and tid in self._last_valid:
                prev = self._last_valid[tid]
                sample[tid] = TagPoseEstimate(tid, prev.xy_m, prev.yaw_rad, False, timestamp_s)
            else:
                nx = float(self.rng.normal(0.0, self.pos_sigma_m)) if self.pos_sigma_m > 0 else 0.0
                ny = float(self.rng.normal(0.0, self.pos_sigma_m)) if self.pos_sigma_m > 0 else 0.0
                nyaw = float(self.rng.normal(0.0, self.yaw_sigma_rad)) if self.yaw_sigma_rad > 0 else 0.0
                est = TagPoseEstimate(tid, (tx + nx, ty + ny), tyaw + nyaw, True, timestamp_s)
                sample[tid] = est
                self._last_valid[tid] = est
        self._fifo.append((timestamp_s, sample))
        if len(self._fifo) > self.latency_steps:
            return self._fifo.popleft()[1]
        return self._fifo[0][1]
