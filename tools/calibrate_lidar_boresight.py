#!/usr/bin/env python3
"""
CartMate Stationary LiDAR-Only Boresight Calibration Utility (CAL-01 .. CAL-05)
================================================================================
- Opens ONLY /dev/ttyUSB0 via production `ObstacleDetector(scan_type='boost')`.
- NEVER accesses /dev/ttyACM0, NEVER sends motor commands, NEVER moves the cart.
- Uses background differencing against a stationary empty-room Boost baseline to
  isolate a placed physical calibration target (e.g. cardboard box / flat board /
  cylinder) and report exact target bearing (deg) and median distance (mm).

Usage:
  1. Capture clean room baseline (no calibration target):
     python3 tools/calibrate_lidar_boresight.py --mode baseline --out logs/boresight_cal/baseline.csv

  2. Place physical target at known location and measure bearing + distance:
     python3 tools/calibrate_lidar_boresight.py --mode target \
         --baseline logs/boresight_cal/baseline.csv \
         --label CAL01_FRONT_100CM \
         --expected-angle-deg 0.0 \
         --expected-dist-mm 1000.0
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import config
from navigation.obstacle_detector import ObstacleDetector


def _capture_boost_revs(
    port: str,
    num_revs: int = 8,
    max_wait_s: float = 18.0,
) -> Tuple[List[List[Tuple[int, float, float]]], Dict[str, Any]]:
    det = ObstacleDetector(
        port=port,
        safe_distance_m=0.20,
        scan_type=config.LIDAR_SCAN_TYPE,
        boost_angle_offset_deg=config.LIDAR_BOOST_ANGLE_OFFSET_DEG,
    )
    revs: List[List[Tuple[int, float, float]]] = []
    cleanup: Dict[str, Any] = {}
    try:
        if not det.connect():
            raise RuntimeError(f"Failed to connect ObstacleDetector on {port}")
        last_seq = 0
        t0 = time.monotonic()
        while len(revs) < num_revs and (time.monotonic() - t0) < max_wait_s:
            rec = det.get_latest_scan_record()
            if rec is not None and rec.sequence_number > last_seq:
                last_seq = rec.sequence_number
                revs.append(list(rec.raw_points))
            else:
                time.sleep(0.01)
    finally:
        cleanup = det.stop()
    return revs, cleanup


def _save_revs_csv(path: str, revs: List[List[Tuple[int, float, float]]]) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["revolution_index", "quality", "angle_deg", "distance_mm"])
        for ri, pts in enumerate(revs, start=1):
            for q, a, d in pts:
                w.writerow([ri, q, round(float(a), 4), round(float(d), 2)])


def _load_revs_csv(path: str) -> List[List[Tuple[int, float, float]]]:
    by_rev: Dict[int, List[Tuple[int, float, float]]] = {}
    with open(path, "r", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            ri = int(row["revolution_index"])
            by_rev.setdefault(ri, []).append(
                (int(float(row["quality"])), float(row["angle_deg"]), float(row["distance_mm"]))
            )
    return [by_rev[k] for k in sorted(by_rev)]


def _build_1deg_median_profile(revs: List[List[Tuple[int, float, float]]]) -> np.ndarray:
    bins: List[List[float]] = [[] for _ in range(360)]
    for pts in revs:
        for _, a, d in pts:
            if 100.0 <= d <= 7500.0:
                bins[int(round(a)) % 360].append(float(d))
    prof = np.full(360, np.nan)
    for i in range(360):
        if len(bins[i]) >= 2:
            prof[i] = float(np.median(bins[i]))
    return prof


def _circular_mean_deg(angles_deg: List[float]) -> float:
    s = sum(math.sin(math.radians(a)) for a in angles_deg)
    c = sum(math.cos(math.radians(a)) for a in angles_deg)
    return math.degrees(math.atan2(s, c)) % 360.0


def _signed_diff_deg(a_deg: float, b_deg: float) -> float:
    d = ((a_deg - b_deg + 180.0) % 360.0) - 180.0
    return 180.0 if d == -180.0 else d


def detect_target_cluster(
    baseline_revs: List[List[Tuple[int, float, float]]],
    target_revs: List[List[Tuple[int, float, float]]],
    *,
    min_closer_mm: float = 120.0,
    min_range_mm: float = 160.0,
    max_range_mm: float = 3500.0,
) -> Dict[str, Any]:
    """
    Finds the dominant newly placed foreground target cluster by comparing the
    target Boost capture against the stationary empty-room baseline.
    """
    base_prof = _build_1deg_median_profile(baseline_revs)
    fg_pts: List[Tuple[float, float]] = []  # (angle_deg, dist_mm)

    for pts in target_revs:
        for _, a, d in pts:
            if not (min_range_mm <= d <= max_range_mm):
                continue
            b_idx = int(round(a)) % 360
            # Check +-1 deg neighborhood in baseline to reject wall-edge jitter
            neigh = [base_prof[(b_idx + off) % 360] for off in (-1, 0, 1)]
            valid_neigh = [v for v in neigh if not math.isnan(v)]
            if not valid_neigh:
                fg_pts.append((a % 360.0, d))
            else:
                if d <= (min(valid_neigh) - min_closer_mm):
                    fg_pts.append((a % 360.0, d))

    if len(fg_pts) < 10:
        return {"detected": False, "foreground_points": len(fg_pts), "reason": "Fewer than 10 foreground points detected."}

    # Cluster foreground 1-deg angular bins into contiguous circular arcs (<= 4 deg gap)
    bin_pts: Dict[int, List[Tuple[float, float]]] = {}
    for a, d in fg_pts:
        bin_pts.setdefault(int(round(a)) % 360, []).append((a, d))

    occupied = sorted(bin_pts.keys())
    clusters: List[List[int]] = []
    for b in occupied:
        if not clusters or (b - clusters[-1][-1]) > 4:
            clusters.append([b])
        else:
            clusters[-1].append(b)
    # Merge wrap-around cluster straddling 359 -> 0
    if len(clusters) >= 2 and ((360 - clusters[-1][-1]) + clusters[0][0]) <= 4:
        clusters[0] = clusters[-1] + clusters[0]
        clusters.pop()

    # Select largest foreground cluster by point count
    best_bins = max(clusters, key=lambda c: sum(len(bin_pts[b]) for b in c))
    cluster_pts = [pt for b in best_bins for pt in bin_pts[b]]
    angles = [p[0] for p in cluster_pts]
    dists = [p[1] for p in cluster_pts]

    center_deg = _circular_mean_deg(angles)
    signed_center_deg = ((center_deg + 180.0) % 360.0) - 180.0
    med_dist_mm = float(statistics.median(dists))
    min_dist_mm = float(min(dists))

    return {
        "detected": True,
        "foreground_points_total": len(fg_pts),
        "cluster_points": len(cluster_pts),
        "cluster_angular_width_deg": len(best_bins),
        "center_bearing_deg_360": round(center_deg, 2),
        "center_bearing_signed_deg": round(signed_center_deg, 2),
        "median_distance_mm": round(med_dist_mm, 1),
        "min_distance_mm": round(min_dist_mm, 1),
        "num_clusters": len(clusters),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="CartMate Stationary LiDAR Boresight Calibration Tool")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--mode", choices=("baseline", "target"), required=True)
    parser.add_argument("--revs", type=int, default=8)
    parser.add_argument("--out", default=None)
    parser.add_argument("--baseline", default=None)
    parser.add_argument("--label", default="TARGET")
    parser.add_argument("--expected-angle-deg", type=float, default=None)
    parser.add_argument("--expected-dist-mm", type=float, default=None)
    args = parser.parse_args()

    revs, cleanup = _capture_boost_revs(args.port, num_revs=args.revs)
    if args.out:
        _save_revs_csv(args.out, revs)

    if args.mode == "baseline":
        print(json.dumps({
            "mode": "baseline",
            "captured_revs": len(revs),
            "out": args.out,
            "cleanup_ok": bool(cleanup.get("motor_stop_ok") and cleanup.get("disconnect_ok")),
        }, indent=2))
        return 0 if len(revs) >= args.revs else 1

    if not args.baseline or not os.path.exists(args.baseline):
        print(json.dumps({"error": f"Baseline CSV not found: {args.baseline}"}), file=sys.stderr)
        return 2

    base_revs = _load_revs_csv(args.baseline)
    det = detect_target_cluster(base_revs, revs)
    out_obj: Dict[str, Any] = {
        "mode": "target",
        "label": args.label,
        "captured_revs": len(revs),
        "boost_angle_offset_deg": config.LIDAR_BOOST_ANGLE_OFFSET_DEG,
        "detection": det,
        "cleanup_ok": bool(cleanup.get("motor_stop_ok") and cleanup.get("disconnect_ok")),
    }
    if det.get("detected"):
        if args.expected_angle_deg is not None:
            err_deg = _signed_diff_deg(det["center_bearing_deg_360"], args.expected_angle_deg)
            out_obj["angle_error_deg"] = round(err_deg, 2)
            out_obj["recommended_lidar_angle_offset_deg"] = round(-err_deg, 2)
        if args.expected_dist_mm is not None:
            out_obj["distance_error_mm"] = round(det["median_distance_mm"] - args.expected_dist_mm, 1)

    print(json.dumps(out_obj, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
