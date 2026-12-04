#!/usr/bin/env python3
"""
CartMate — Focused Offline Tests for Forward-Only Straight LiDAR Coverage
=========================================================================
Verifies all 6 required safety & occlusion properties strictly offline (zero
serial port access, zero motor actuation, zero live hardware calls):

1. Clear & sufficiently observed forward corridor ([-60, +60] deg) PASSES
   straight-forward movement even when rear and side sectors have huge blind gaps.
2. Real obstacle in the forward corridor (LiDAR close/mid-range or <=20 cm
   ultrasonic) causes STOP.
3. Forward-sector coverage gap > 10.0 deg causes STOP (unchanged 10.0 deg limit).
4. Stale (>1.5 s) or unsynchronized LiDAR data causes STOP.
5. Turning / curved paths (TURN_LEFT, TURN_RIGHT, CURVING_LEFT, CURVING_RIGHT)
   with insufficient side/rear coverage remain strictly blocked (STOP / UNKNOWN_SPACE).
6. Metal-bar (left/right side) and Raspberry-Pi (rear) self-occlusion outside the
   forward corridor does NOT block straight-forward movement (both synthetic and
   real captured hardware scans from 092905 Mode 2 Boost vs Mode 0 Standard).
7. Coverage geometry cache strictly isolates forward-only vs full swept-path keys.
"""

from __future__ import annotations

import csv
import math
import os
import sys
import time
import unittest
from collections import defaultdict
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from navigation.active_path_planner import ActiveShadowPathPlanner
from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
)
from navigation.coverage_validator import (
    CandidateCoverageValidator,
    CoverageStatus,
    DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
    DEFAULT_FREE_SPACE_EPSILON_M,
    DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG,
)
from navigation.geometry import CartDimensions, Point2D, Pose2D, local_to_lidar
from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner

DIAG_092905_DIR = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "logs",
        "lidar_mode_diagnostic_20261125_092905",
    )
)


def _fresh_healthy_us(dist_cm: float = 250.0) -> Dict[str, object]:
    """Fresh healthy ultrasonic telemetry (default NO_ECHO = 250 cm clear)."""
    return {
        "F": dist_cm,
        "B": dist_cm,
        "L": dist_cm,
        "R": dist_cm,
        "is_fresh": True,
        "age_s": 0.05,
        "arduino_connected": True,
    }


def _make_nav_controller(**kwargs) -> NavigationController:
    planner = PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0)
    detector = ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0)
    tracker = LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0)
    return NavigationController(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        **kwargs,
    )


def _make_forward_only_scan(
    *,
    half_angle_deg: float = 60.0,
    step_deg: float = 2.0,
    range_mm: float = 3000.0,
    skip_signed_ranges: Optional[List[Tuple[float, float]]] = None,
    extra_points: Optional[List[Tuple[int, float, float]]] = None,
) -> List[Tuple[int, float, float]]:
    """
    Creates a scan containing valid points ONLY inside [-half_angle_deg, +half_angle_deg]
    (leaving the entire side/rear arc outside +-half_angle_deg completely unobserved).
    """
    pts: List[Tuple[int, float, float]] = []
    n_steps = int(round((2.0 * half_angle_deg) / step_deg))
    for i in range(n_steps + 1):
        signed = -half_angle_deg + i * step_deg
        if skip_signed_ranges:
            if any(lo <= signed <= hi for lo, hi in skip_signed_ranges):
                continue
        ang_360 = signed % 360.0
        pts.append((15, ang_360, range_mm))

    if extra_points:
        pts.extend(extra_points)
    return pts


def _make_cartmate_self_occluded_scan(
    *,
    range_mm: float = 3000.0,
    step_deg: float = 2.0,
) -> List[Tuple[int, float, float]]:
    """
    Replicates CartMate's measured physical self-occlusion geometry:
    - Forward sector [-60, +60] deg clearly observed at 2 deg spacing.
    - Right metal support bar blind gap [-75, -62.5] deg + close structural return
      at -70 deg (290 deg), r=180 mm (x=0.302m <= x_front=0.310m).
    - Left metal support bar blind gap [+65, +80] deg + close structural return
      at +70 deg, r=180 mm (x=0.302m <= x_front=0.310m).
    - Rear Raspberry Pi blind gap [+150, +215] deg + exact measured rear chassis
      self-returns from 092905 Mode 2 Boost (166.1 deg @ 299 mm, 202.4 deg @ 300 mm).
    """
    pts: List[Tuple[int, float, float]] = []
    for i in range(int(round(360.0 / step_deg))):
        ang = (i * step_deg) % 360.0
        signed = ((ang + 180.0) % 360.0) - 180.0
        # Omit blind sectors behind metal bars and Raspberry Pi
        if -75.0 <= signed <= -62.5:
            continue
        if 65.0 <= signed <= 80.0:
            continue
        if 150.0 <= ang <= 215.0:
            continue
        pts.append((15, ang, range_mm))

    # Add close structural self-returns outside forward sector (at/behind x_front)
    pts.extend([
        (15, 290.0, 180.0),   # Right metal bar on side of chassis (x=0.302 <= 0.310)
        (15, 70.0, 180.0),    # Left metal bar on side of chassis (x=0.302 <= 0.310)
        (15, 166.1, 299.0),   # Rear Raspberry Pi return (x=-0.050, y=+0.072)
        (15, 202.4, 300.0),   # Rear Raspberry Pi return (x=-0.037, y=-0.115)
    ])
    return pts


def _load_092905_revs(filename: str) -> Dict[int, List[Tuple[int, float, float]]]:
    path = os.path.join(DIAG_092905_DIR, filename)
    revs: Dict[int, List[Tuple[int, float, float]]] = defaultdict(list)
    with open(path, "r", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            ri = int(row["revolution_index"])
            if ri < 1:
                continue
            d = float(row["distance_mm"])
            if d > 0.0:
                q_raw = row.get("quality_wire", "")
                q = int(float(q_raw)) if q_raw not in ("", None) else 15
                revs[ri].append((q, float(row["angle_deg"]), d))
    return revs


class TestForwardOnlyLidarCoverage(unittest.TestCase):
    """Focused verification of forward-only straight LiDAR coverage safety rules."""

    def test_thresholds_preserved_unchanged(self) -> None:
        self.assertEqual(DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG, 10.0)
        self.assertEqual(DEFAULT_FREE_SPACE_EPSILON_M, 0.05)
        self.assertEqual(DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG, 60.0)

    # ------------------------------------------------------------------ #
    # Test 1: Clear forward corridor PASSES even with blind rear & sides #
    # ------------------------------------------------------------------ #
    def test_01_clear_forward_corridor_passes_with_large_rear_and_side_gaps(self) -> None:
        # Entire rear & side arc (60..300 deg = 240 deg blind!) has ZERO points
        scan = _make_forward_only_scan(half_angle_deg=60.0, step_deg=2.0, range_mm=3000.0)
        snap = LidarScanSnapshot.from_raw_scan(scan, sequence_number=1, timestamp_monotonic=100.0)

        # 1a. ObstacleDetector: 360-deg completeness is False, forward readiness is True
        det = ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0)
        comp_360 = det.assess_scan_completeness(scan)
        fwd_ready = det.assess_forward_scan_readiness(scan)
        self.assertFalse(comp_360["is_complete"])
        self.assertTrue(fwd_ready["is_ready"])
        self.assertLessEqual(fwd_ready["max_forward_gap_deg"], 2.01)

        # 1b. _iter_synchronized_scans accepts forward-ready synchronized revolution
        class _FakeForwardLidar:
            def iter_measures(self, scan_type="normal", max_buf_meas=6000):
                for idx, (q, a, d) in enumerate(scan):
                    yield (idx == 0, q, a, d)
                yield (True, 15, 0.0, 3000.0)  # Closing sync boundary

        det.lidar = _FakeForwardLidar()
        det.is_running = True
        yielded = list(det._iter_synchronized_scans())
        self.assertEqual(len(yielded), 1)
        self.assertTrue(det.is_synchronized)

        # 1c. CandidateCoverageValidator: full swept fails on rear/side gap, forward-only PASSES
        cov = CandidateCoverageValidator()
        gen = CandidateTrajectoryGenerator(
            coverage_validator=cov,
            straight_forward_sector_deg=DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
        )
        straight_traj = gen.generate_straight_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.60)

        full_cov = cov.validate_trajectory_coverage(straight_traj, snap, margin=0.05)
        self.assertFalse(full_cov.is_covered)

        fwd_cov = cov.validate_trajectory_coverage(
            straight_traj,
            snap,
            margin=0.05,
            forward_only_sector_deg=DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
        )
        self.assertTrue(fwd_cov.is_covered)
        self.assertEqual(fwd_cov.status, CoverageStatus.ADEQUATE_PROVISIONAL_COVERAGE)
        self.assertLessEqual(fwd_cov.max_encountered_gap_deg, 10.0)
        self.assertGreaterEqual(fwd_cov.required_bearing_min_deg, -60.01)
        self.assertLessEqual(fwd_cov.required_bearing_max_deg, 60.01)

        # 1d. NavigationController authorizes MOVE_FORWARD straight ahead
        nav = _make_nav_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd, act, diag = nav.compute_step(
            scan=scan,
            us_data=_fresh_healthy_us(250.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(act, "DRIVING_FORWARD")
        self.assertTrue(diag["coverage_is_covered"])
        self.assertEqual(diag["coverage_mode"], "FORWARD_ONLY_60DEG")

        # 1e. ActiveShadowPathPlanner authorizes MOVE_FORWARD straight ahead
        active_planner = ActiveShadowPathPlanner(enabled=True)
        active_planner.set_destination(1.8, 0.0, shelf_id="SHELF_A", order_id="ORD_FWD1")
        dec = active_planner.evaluate_step(
            snapshot=snap,
            us_data=_fresh_healthy_us(250.0),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec.command, "MOVE_FORWARD")
        self.assertEqual(dec.action_tag, "DRIVING_FORWARD")
        self.assertTrue(dec.authorizes_movement)
        self.assertEqual(dec.selected_candidate, CandidatePathType.STRAIGHT_FORWARD)

    # ------------------------------------------------------------------ #
    # Test 2: Real obstacle in forward corridor causes STOP              #
    # ------------------------------------------------------------------ #
    def test_02_real_obstacle_in_forward_corridor_causes_stop(self) -> None:
        # 2a. Close LiDAR obstacle (15 cm ahead, <= 20 cm threshold)
        scan_close = [
            (q, a, 150.0 if (a <= 8.0 or a >= 352.0) else d)
            for q, a, d in _make_forward_only_scan(half_angle_deg=60.0, step_deg=2.0, range_mm=3000.0)
        ]
        nav = _make_nav_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd_close, act_close, diag_close = nav.compute_step(
            scan=scan_close,
            us_data=_fresh_healthy_us(250.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_close, "STOP")
        self.assertIn(act_close, ("OBSTACLE_HALT", "OBSTACLE_BLOCKED"))
        self.assertTrue(diag_close["is_blocked"])

        # 2b. Mid-range obstacle inside forward swept corridor (450 mm ahead of LiDAR -> x=0.69 m)
        scan_mid = [
            (q, a, 450.0 if (a <= 6.0 or a >= 354.0) else d)
            for q, a, d in _make_forward_only_scan(half_angle_deg=60.0, step_deg=2.0, range_mm=3000.0)
        ]
        nav_mid = _make_nav_controller()
        nav_mid.reset_target(1.8, 0.0, now=10.0)
        cmd_mid, act_mid, diag_mid = nav_mid.compute_step(
            scan=scan_mid,
            us_data=_fresh_healthy_us(250.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=2,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_mid, "STOP")
        self.assertEqual(act_mid, "UNKNOWN_SPACE_COVERAGE")
        self.assertFalse(diag_mid["coverage_is_covered"])

        # Same mid-range obstacle in CandidateTrajectoryGenerator & ActiveShadowPathPlanner -> COLLISION / STOP
        snap_mid = LidarScanSnapshot.from_raw_scan(scan_mid, sequence_number=2, timestamp_monotonic=100.0)
        gen = CandidateTrajectoryGenerator(
            default_margin=0.05,
            straight_forward_sector_deg=DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
        )
        traj = gen.generate_straight_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.60)
        ev = gen.evaluate_candidate(
            CandidatePathType.STRAIGHT_FORWARD, traj, snap_mid, now_monotonic=100.1
        )
        self.assertEqual(ev.evaluation, CandidateSafetyEvaluation.COLLISION)
        self.assertFalse(ev.is_geometrically_clear)

        active_planner = ActiveShadowPathPlanner(enabled=True)
        active_planner.set_destination(1.8, 0.0)
        dec_mid = active_planner.evaluate_step(
            snapshot=snap_mid,
            us_data=_fresh_healthy_us(250.0),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_mid.command, "STOP")
        self.assertFalse(dec_mid.authorizes_movement)

        # 2c. 20 cm Ultrasonic emergency-stop protection preserved even when LiDAR is clear
        clear_scan = _make_forward_only_scan(half_angle_deg=60.0, step_deg=2.0, range_mm=3000.0)
        us_18cm = {"F": 250.0, "B": 18.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.05, "arduino_connected": True}
        nav_us = _make_nav_controller()
        nav_us.reset_target(1.8, 0.0, now=10.0)
        cmd_us, act_us, diag_us = nav_us.compute_step(
            scan=clear_scan,
            us_data=us_18cm,
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=3,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_us, "STOP")
        self.assertEqual(act_us, "OBSTACLE_BLOCKED")
        self.assertTrue(diag_us["ultrasonic_blocked"])

        snap_clear = LidarScanSnapshot.from_raw_scan(clear_scan, sequence_number=3, timestamp_monotonic=100.0)
        dec_us = active_planner.evaluate_step(
            snapshot=snap_clear,
            us_data=us_18cm,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_us.command, "STOP")
        self.assertEqual(dec_us.action_tag, "ULTRASONIC_OBSTACLE_STOP")
        self.assertFalse(dec_us.authorizes_movement)

    # ------------------------------------------------------------------ #
    # Test 3: Forward-sector coverage gap > 10.0 deg causes STOP         #
    # ------------------------------------------------------------------ #
    def test_03_forward_sector_gap_over_10_deg_causes_stop(self) -> None:
        gap_cases = [
            ("front_left_12deg_gap", [(10.0, 22.0)]),     # 14 deg gap between 8 and 24 deg
            ("center_seam_12deg_gap", [(-5.0, 5.0)]),     # 12 deg gap across 0/360 seam (-6 to +6)
            ("front_right_edge_12deg_gap", [(-52.0, -40.0)]),  # 14 deg gap in right forward corridor
        ]
        for label, skip_ranges in gap_cases:
            with self.subTest(case=label):
                scan = _make_forward_only_scan(
                    half_angle_deg=60.0,
                    step_deg=2.0,
                    range_mm=3000.0,
                    skip_signed_ranges=skip_ranges,
                )
                nav = _make_nav_controller()
                nav.reset_target(1.8, 0.0, now=10.0)
                cmd, act, diag = nav.compute_step(
                    scan=scan,
                    us_data=_fresh_healthy_us(250.0),
                    target_x=1.8,
                    target_y=0.0,
                    now=10.1,
                    scan_sequence=1,
                    scan_timestamp_monotonic=100.0,
                )
                self.assertEqual(cmd, "STOP", label)
                self.assertEqual(act, "UNKNOWN_SPACE_COVERAGE", label)
                self.assertFalse(diag["coverage_is_covered"], label)
                self.assertGreater(diag["coverage_max_gap_deg"], 10.0, label)

                # ActiveShadowPathPlanner also fails closed with UNKNOWN_SPACE_STOP
                snap = LidarScanSnapshot.from_raw_scan(scan, sequence_number=1, timestamp_monotonic=100.0)
                ap = ActiveShadowPathPlanner(enabled=True)
                ap.set_destination(1.8, 0.0)
                dec = ap.evaluate_step(
                    snapshot=snap,
                    us_data=_fresh_healthy_us(250.0),
                    cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
                    now_monotonic=100.1,
                )
                self.assertEqual(dec.command, "STOP", label)
                self.assertEqual(dec.action_tag, "UNKNOWN_SPACE_STOP", label)
                self.assertFalse(dec.authorizes_movement, label)

    # ------------------------------------------------------------------ #
    # Test 4: Stale or unsynchronized LiDAR data causes STOP             #
    # ------------------------------------------------------------------ #
    def test_04_stale_or_unsynchronized_lidar_causes_stop(self) -> None:
        clear_scan = _make_forward_only_scan(half_angle_deg=60.0, step_deg=2.0, range_mm=3000.0)

        # 4a. Stale LiDAR (> 1.5 s) in NavigationController
        nav_stale = _make_nav_controller()
        nav_stale.detector.is_running = True
        nav_stale.detector.is_synchronized = True
        nav_stale.detector.scan_count = 5
        nav_stale.detector.last_scan_monotonic = time.monotonic() - 2.5
        nav_stale.reset_target(1.8, 0.0, now=10.0)
        cmd_s, act_s, _ = nav_stale.compute_step(
            scan=clear_scan,
            us_data=_fresh_healthy_us(250.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=5,
        )
        self.assertEqual(cmd_s, "STOP")
        self.assertEqual(act_s, "WAITING_FOR_SENSORS")

        # 4b. Unsynchronized LiDAR (is_synchronized=False) in NavigationController
        nav_unsync = _make_nav_controller()
        nav_unsync.detector.is_running = True
        nav_unsync.detector.is_synchronized = False
        nav_unsync.detector.scan_count = 5
        nav_unsync.detector.last_scan_monotonic = time.monotonic() - 0.05
        nav_unsync.reset_target(1.8, 0.0, now=10.0)
        cmd_u, act_u, diag_u = nav_unsync.compute_step(
            scan=clear_scan,
            us_data=_fresh_healthy_us(250.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=5,
        )
        self.assertEqual(cmd_u, "STOP")
        self.assertEqual(act_u, "WAITING_FOR_SENSORS")
        self.assertFalse(diag_u["lidar_synchronized"])

        # 4c. Stale snapshot in ActiveShadowPathPlanner -> STOP / WAITING_FOR_SENSORS
        snap_stale = LidarScanSnapshot.from_raw_scan(clear_scan, sequence_number=5, timestamp_monotonic=100.0)
        ap = ActiveShadowPathPlanner(enabled=True)
        ap.set_destination(1.8, 0.0)
        dec_stale = ap.evaluate_step(
            snapshot=snap_stale,
            us_data=_fresh_healthy_us(250.0),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=102.5,  # 2.5 s > 1.5 s max age
        )
        self.assertEqual(dec_stale.command, "STOP")
        self.assertEqual(dec_stale.action_tag, "WAITING_FOR_SENSORS")
        self.assertFalse(dec_stale.authorizes_movement)

    # ------------------------------------------------------------------ #
    # Test 5: Turning path with insufficient coverage remains blocked    #
    # ------------------------------------------------------------------ #
    def test_05_turning_path_with_insufficient_coverage_remains_blocked(self) -> None:
        # Exact same scan where straight-forward PASSES, but sides/rear (60..300 deg) are blind!
        fwd_only_scan = _make_forward_only_scan(half_angle_deg=60.0, step_deg=2.0, range_mm=3000.0)
        snap = LidarScanSnapshot.from_raw_scan(fwd_only_scan, sequence_number=1, timestamp_monotonic=100.0)

        # 5a. NavigationController: cart heading -60 deg toward target (2.0, 0.0) -> TURN_LEFT blocked!
        nav_left = _make_nav_controller()
        nav_left.reset_target(2.0, 0.0, now=10.0)
        nav_left.tracker.theta = -60.0
        cmd_l, act_l, diag_l = nav_left.compute_step(
            scan=fwd_only_scan,
            us_data=_fresh_healthy_us(250.0),
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_l, "STOP")
        self.assertEqual(act_l, "UNKNOWN_SPACE_COVERAGE")
        self.assertEqual(diag_l["coverage_mode"], "FULL_SWEPT_PATH")
        self.assertFalse(diag_l["coverage_is_covered"])

        # 5b. NavigationController: cart heading +60 deg toward target (2.0, 0.0) -> TURN_RIGHT blocked!
        nav_right = _make_nav_controller()
        nav_right.reset_target(2.0, 0.0, now=10.0)
        nav_right.tracker.theta = 60.0
        cmd_r, act_r, diag_r = nav_right.compute_step(
            scan=fwd_only_scan,
            us_data=_fresh_healthy_us(250.0),
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_r, "STOP")
        self.assertEqual(act_r, "UNKNOWN_SPACE_COVERAGE")
        self.assertEqual(diag_r["coverage_mode"], "FULL_SWEPT_PATH")
        self.assertFalse(diag_r["coverage_is_covered"])

        # 5c. CandidateTrajectoryGenerator enforces full swept-path coverage for CURVING_*
        #     even if forward_only_sector_deg=60.0 is explicitly passed!
        gen = CandidateTrajectoryGenerator(
            default_margin=0.05,
            straight_forward_sector_deg=DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
        )
        left_traj = gen.generate_curving_candidate(
            Pose2D(0.0, 0.0, 0.0), direction="left", turning_radius_m=0.65, arc_length_m=0.60
        )
        right_traj = gen.generate_curving_candidate(
            Pose2D(0.0, 0.0, 0.0), direction="right", turning_radius_m=0.65, arc_length_m=0.60
        )
        ev_left = gen.evaluate_candidate(
            CandidatePathType.CURVING_LEFT,
            left_traj,
            snap,
            now_monotonic=100.1,
            forward_only_sector_deg=60.0,  # MUST be ignored for curving paths!
        )
        ev_right = gen.evaluate_candidate(
            CandidatePathType.CURVING_RIGHT,
            right_traj,
            snap,
            now_monotonic=100.1,
            forward_only_sector_deg=60.0,  # MUST be ignored for curving paths!
        )
        self.assertEqual(ev_left.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(ev_left.is_geometrically_clear)
        self.assertEqual(ev_right.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(ev_right.is_geometrically_clear)

        # 5d. ActiveShadowPathPlanner: alignment turn into blind side stays STOPPED
        ap = ActiveShadowPathPlanner(enabled=True)
        ap.set_destination(0.0, 2.0)  # Requires left turn into blind side
        dec_turn = ap.evaluate_step(
            snapshot=snap,
            us_data=_fresh_healthy_us(250.0),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_turn.command, "STOP")
        self.assertEqual(dec_turn.action_tag, "TURN_BLOCKED_OR_UNCOVERED")
        self.assertFalse(dec_turn.authorizes_movement)

    # ------------------------------------------------------------------ #
    # Test 6: Metal-bar & Raspberry-Pi self-occlusion does NOT block     #
    #         straight-forward movement (synthetic + real 092905 scans)  #
    # ------------------------------------------------------------------ #
    def test_06_metal_bar_and_raspberry_pi_self_occlusion_allows_straight_only(self) -> None:
        # 6a. Synthetic CartMate self-occlusion profile (both metal bars + rear Pi returns & blind gaps)
        self_occ_scan = _make_cartmate_self_occluded_scan(range_mm=3000.0, step_deg=2.0)
        snap = LidarScanSnapshot.from_raw_scan(self_occ_scan, sequence_number=1, timestamp_monotonic=100.0)

        # NavigationController straight-forward PASSES
        nav = _make_nav_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd, act, diag = nav.compute_step(
            scan=self_occ_scan,
            us_data=_fresh_healthy_us(250.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(act, "DRIVING_FORWARD")
        self.assertTrue(diag["coverage_is_covered"])
        self.assertEqual(diag["coverage_mode"], "FORWARD_ONLY_60DEG")

        # Same scan for turning toward occluded side (heading +60 deg -> TURN_RIGHT) remains BLOCKED!
        nav_turn = _make_nav_controller()
        nav_turn.reset_target(2.0, 0.0, now=10.0)
        nav_turn.tracker.theta = 60.0
        cmd_t, act_t, diag_t = nav_turn.compute_step(
            scan=self_occ_scan,
            us_data=_fresh_healthy_us(250.0),
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_t, "STOP")
        self.assertEqual(act_t, "UNKNOWN_SPACE_COVERAGE")
        self.assertEqual(diag_t["coverage_mode"], "FULL_SWEPT_PATH")

        # ActiveShadowPathPlanner straight-forward PASSES despite rear Pi & side bar returns
        ap = ActiveShadowPathPlanner(enabled=True)
        ap.set_destination(1.8, 0.0, shelf_id="SHELF_A", order_id="ORD_SELFOCC")
        dec = ap.evaluate_step(
            snapshot=snap,
            us_data=_fresh_healthy_us(250.0),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec.command, "MOVE_FORWARD")
        self.assertTrue(dec.authorizes_movement)
        self.assertEqual(dec.selected_candidate, CandidatePathType.STRAIGHT_FORWARD)

        # 6b. Real captured CartMate hardware data replay (092905 Mode 2 Boost vs Mode 0 Standard)
        boost_csv = os.path.join(DIAG_092905_DIR, "mode_2_boost_raw.csv")
        std_csv = os.path.join(DIAG_092905_DIR, "mode_0_standard_raw.csv")
        if os.path.exists(boost_csv) and os.path.exists(std_csv):
            boost_revs = _load_092905_revs("mode_2_boost_raw.csv")
            std_revs = _load_092905_revs("mode_0_standard_raw.csv")
            self.assertEqual(len(boost_revs), 20)
            self.assertEqual(len(std_revs), 20)

            gen = CandidateTrajectoryGenerator(
                default_margin=0.05,
                straight_forward_sector_deg=DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
            )
            traj = gen.generate_straight_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.60)

            boost_fwd_pass = 0
            boost_full_pass = 0
            for ri, pts in sorted(boost_revs.items()):
                s = LidarScanSnapshot.from_raw_scan(pts, sequence_number=ri, timestamp_monotonic=100.0)
                if gen.coverage_validator.validate_trajectory_coverage(traj, s, margin=0.05).is_covered:
                    boost_full_pass += 1
                ev = gen.evaluate_candidate(
                    CandidatePathType.STRAIGHT_FORWARD, traj, s, margin=0.05, now_monotonic=100.1
                )
                if ev.evaluation == CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS:
                    boost_fwd_pass += 1

            # All 20/20 real Boost revolutions pass straight-forward once metal bars & rear Pi are excluded!
            self.assertLess(boost_full_pass, 10)
            self.assertEqual(boost_fwd_pass, 20)

            # Real legacy Standard (0x20) scans STILL fail 0/20 due to genuine >10 deg forward gaps!
            std_fwd_pass = 0
            for ri, pts in sorted(std_revs.items()):
                s = LidarScanSnapshot.from_raw_scan(pts, sequence_number=ri, timestamp_monotonic=100.0)
                ev = gen.evaluate_candidate(
                    CandidatePathType.STRAIGHT_FORWARD, traj, s, margin=0.05, now_monotonic=100.1
                )
                if ev.evaluation == CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS:
                    std_fwd_pass += 1
            self.assertEqual(std_fwd_pass, 0)

    # ------------------------------------------------------------------ #
    # Test 7: Geometry cache key isolates forward-only vs full coverage  #
    # ------------------------------------------------------------------ #
    def test_07_geometry_cache_isolates_forward_only_and_full_coverage_modes(self) -> None:
        cov = CandidateCoverageValidator()
        gen = CandidateTrajectoryGenerator(coverage_validator=cov)
        traj = gen.generate_straight_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.60)
        scan = _make_forward_only_scan(half_angle_deg=60.0, step_deg=2.0, range_mm=3000.0)
        snap = LidarScanSnapshot.from_raw_scan(scan, sequence_number=1, timestamp_monotonic=100.0)

        res_fwd = cov.validate_trajectory_coverage(
            traj, snap, margin=0.05, forward_only_sector_deg=60.0
        )
        res_full = cov.validate_trajectory_coverage(
            traj, snap, margin=0.05, forward_only_sector_deg=None
        )
        self.assertTrue(res_fwd.is_covered)
        self.assertFalse(res_full.is_covered)
        self.assertGreater(res_full.evaluated_sample_count, res_fwd.evaluated_sample_count)
        self.assertEqual(len(cov._geometry_cache), 2)

        # Invalid forward_only_sector_deg values fail closed with INVALID_INPUT
        for bad_sector in (0.0, -15.0, 181.0, float("nan"), float("inf"), True):
            with self.subTest(bad_sector=bad_sector):
                bad_res = cov.validate_trajectory_coverage(
                    traj, snap, margin=0.05, forward_only_sector_deg=bad_sector  # type: ignore[arg-type]
                )
                self.assertEqual(bad_res.status, CoverageStatus.INVALID_INPUT)
                self.assertFalse(bad_res.is_covered)


if __name__ == "__main__":
    unittest.main()
