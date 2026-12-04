#!/usr/bin/env python3
"""
Focused validation tests for the CartMate LiDAR acquisition, forward-cone,
coverage, and unknown-space safety pipeline.

Covers all 8 required validation areas:
1. Raw measurement parsing (rplidar._process_scan)
2. Complete-revolution assembly (ObstacleDetector._iter_synchronized_scans)
3. Angle normalization & wrap-around (0/360 deg + lidar_angle_offset alignment)
4. Scan point count & angular distribution (real Phase 2.7 hardware captures)
5. Forward-cone filtering (assess_front_obstacle fix + fail-closed preservation)
6. Coverage calculation (CandidateCoverageValidator with unchanged 10.0 deg limit)
7. Existing unknown-space & collision safety behavior (NavigationController)
8. Regression compatibility across LiDAR and obstacle-detection APIs
"""

import csv
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import rplidar
from navigation.candidate_path_generator import CandidateTrajectoryGenerator
from navigation.coverage_validator import (
    CandidateCoverageValidator,
    CoverageStatus,
    DEFAULT_FREE_SPACE_EPSILON_M,
    DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG,
)
from navigation.geometry import Pose2D
from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import (
    ObstacleDetector,
    _compute_angular_span_and_max_gap,
)
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner


PHASE27_DIR = os.path.join(
    os.path.dirname(__file__), "..", "logs", "phase_2_7_evidence_20261124"
)


def _encode_normal_packet(new_scan: bool, quality: int, angle_deg: float, distance_mm: float) -> bytes:
    """Encodes a Slamtec RPLiDAR standard 5-byte measurement packet (0x20/0x81)."""
    s_bit = 1 if new_scan else 0
    inv_s_bit = 0 if new_scan else 1
    b0 = ((quality & 0x3F) << 2) | (inv_s_bit << 1) | s_bit
    angle_q6 = int(round(angle_deg * 64.0)) & 0x7FFF
    b1 = ((angle_q6 & 0x7F) << 1) | 0x01  # Check bit C = 1
    b2 = (angle_q6 >> 7) & 0xFF
    dist_q2 = int(round(distance_mm * 4.0)) & 0xFFFF
    b3 = dist_q2 & 0xFF
    b4 = (dist_q2 >> 8) & 0xFF
    return bytes([b0, b1, b2, b3, b4])


def _make_dense_room_scan(step_deg: float = 2.0, dist_mm: float = 3000.0, quality: int = 15):
    pts = []
    a = 0.0
    while a < 360.0:
        pts.append((quality, a, dist_mm))
        a += step_deg
    return pts


def _healthy_no_echo_us():
    return {
        "F": 250.0,
        "B": 250.0,
        "L": 250.0,
        "R": 250.0,
        "min_front_cm": 250.0,
        "is_fresh": True,
        "age_s": 0.05,
        "connected": True,
        "frame_seq": 10,
    }


def _load_phase27_revs(filename: str, max_revs: int = 100):
    path = os.path.join(PHASE27_DIR, filename)
    revs = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            if row["phase"] == "pre_sync":
                continue
            rid = int(row["revolution_index"])
            if rid > max_revs:
                continue
            revs.setdefault(rid, []).append(
                (int(float(row["quality"])), float(row["angle_deg"]), float(row["distance_mm"]))
            )
    return revs


class _MockMeasureLidar:
    """Deterministic fake RPLidar yielding scripted raw (new_scan, quality, angle, dist) tuples."""

    def __init__(self, measures, reset_at_indices=None):
        self._measures = list(measures)
        self._reset_at = set(reset_at_indices or ())
        self.stream_reset_count = 0
        self.motor_running = True

    def iter_measures(self, scan_type="normal", max_buf_meas=6000):
        for idx, item in enumerate(self._measures):
            if idx in self._reset_at:
                self.stream_reset_count += 1
            yield item


class TestLidarCoveragePipeline(unittest.TestCase):
    # ------------------------------------------------------------------
    # 1. Raw measurement parsing
    # ------------------------------------------------------------------
    def test_01_raw_normal_packet_parsing_and_validation(self):
        raw_start = _encode_normal_packet(True, 15, 359.75, 6250.25)
        ns, q, ang, dist = rplidar._process_scan(raw_start)
        self.assertTrue(ns)
        self.assertEqual(q, 15)
        self.assertAlmostEqual(ang, 359.75, places=4)
        self.assertAlmostEqual(dist, 6250.25, places=4)

        raw_zero = _encode_normal_packet(False, 15, 28.75, 0.0)
        ns0, q0, ang0, dist0 = rplidar._process_scan(raw_zero)
        self.assertFalse(ns0)
        self.assertEqual(q0, 15)
        self.assertAlmostEqual(ang0, 28.75, places=4)
        self.assertEqual(dist0, 0.0)

        # Corrupted S / !S flags must raise RPLidarException
        bad_sync = bytes([0x3C | 0b11, raw_start[1], raw_start[2], raw_start[3], raw_start[4]])
        with self.assertRaises(rplidar.RPLidarException):
            rplidar._process_scan(bad_sync)

        # Corrupted check bit C == 0 must raise RPLidarException
        bad_check = bytes([raw_start[0], raw_start[1] & 0xFE, raw_start[2], raw_start[3], raw_start[4]])
        with self.assertRaises(rplidar.RPLidarException):
            rplidar._process_scan(bad_check)

    # ------------------------------------------------------------------
    # 2. Complete-revolution assembly & stream-reset resynchronization
    # ------------------------------------------------------------------
    def test_02_complete_revolution_assembly_and_resync(self):
        # 15 pre-sync samples (must be discarded), then rev1 (72 pts),
        # then interrupted rev2 with stream_reset_count increment (must be dropped),
        # then rev3 (72 pts), then closing new_scan=True marker for rev3.
        measures = []
        for i in range(15):
            measures.append((False, 15, float(200 + i * 5), 2000.0))

        # Rev 1: 72 positive points + 18 zero-distance points
        for i in range(72):
            measures.append((i == 0, 15, float(i * 5), 2500.0))
            if i % 4 == 0:
                measures.append((False, 15, float(i * 5 + 2.5), 0.0))

        # Rev 2: starts cleanly, gets reset mid-revolution at index len(measures) + 10
        reset_idx = len(measures) + 10
        for i in range(25):
            measures.append((i == 0, 15, float(i * 5), 2500.0))

        # Post-reset pre-sync fragments before Rev 3 new_scan=True
        for i in range(5):
            measures.append((False, 15, float(180 + i * 5), 2500.0))

        # Rev 3: 72 positive points
        for i in range(72):
            measures.append((i == 0, 15, float(i * 5), 2600.0))
        # Closing sync marker for Rev 3
        measures.append((True, 15, 0.0, 2600.0))

        det = ObstacleDetector(port=None, safe_distance_m=0.20)
        det.is_running = True
        det.lidar = _MockMeasureLidar(measures, reset_at_indices=[reset_idx])

        scans = list(det._iter_synchronized_scans())
        self.assertEqual(len(scans), 2)
        self.assertEqual(len(scans[0]), 72)
        self.assertEqual(len(scans[1]), 72)
        self.assertEqual(det.pre_sync_discarded_count, 15 + (25 - 10) + 5)
        self.assertEqual(det.resync_count, 1)
        self.assertTrue(det.is_synchronized)
        # Verify the boundary point (angle=0.0) of rev 1 was preserved
        self.assertEqual(scans[0][0][1], 0.0)

    # ------------------------------------------------------------------
    # 3. Angle normalization & 0/360 wrap-around + offset consistency
    # ------------------------------------------------------------------
    def test_03_angle_normalization_wraparound_and_offset_consistency(self):
        # Gap straddling 356 deg -> 4 deg is 8.0 deg (<= 10.0 deg)
        angles_ok = [float(a) for a in range(4, 357, 4)]
        span, max_gap = _compute_angular_span_and_max_gap(angles_ok)
        self.assertAlmostEqual(max_gap, 8.0, places=4)
        self.assertAlmostEqual(span, 352.0, places=4)

        # Gap straddling 352 deg -> 8 deg is 16.0 deg (> 10.0 deg)
        angles_gap = [float(a) for a in range(8, 353, 4)]
        span2, max_gap2 = _compute_angular_span_and_max_gap(angles_gap)
        self.assertAlmostEqual(max_gap2, 16.0, places=4)
        self.assertAlmostEqual(span2, 344.0, places=4)

        # Verify NavigationController._evaluate_candidate_coverage applies detector.lidar_angle_offset
        # Place a 25-deg gap at raw [170..195 deg] (rear when offset=0, FRONT when offset=180)
        base_scan = [pt for pt in _make_dense_room_scan(2.0, 3000.0) if not (170.0 < pt[1] < 195.0)]

        det_zero = ObstacleDetector(port=None, safe_distance_m=0.20, lidar_angle_offset=0.0)
        nav_zero = NavigationController(
            path_planner=PathPlanner(0.0, 0.0, 0.0),
            obstacle_detector=det_zero,
            odometry_tracker=LidarOdometryTracker(0.0, 0.0, 0.0),
        )
        cov_rear_gap = nav_zero._evaluate_candidate_coverage(
            "MOVE_FORWARD", base_scan, scan_sequence=1, now_monotonic=10.0
        )
        self.assertTrue(cov_rear_gap["is_covered"])

        det_rot = ObstacleDetector(port=None, safe_distance_m=0.20, lidar_angle_offset=180.0)
        nav_rot = NavigationController(
            path_planner=PathPlanner(0.0, 0.0, 0.0),
            obstacle_detector=det_rot,
            odometry_tracker=LidarOdometryTracker(0.0, 0.0, 0.0),
        )
        cov_front_gap = nav_rot._evaluate_candidate_coverage(
            "MOVE_FORWARD", base_scan, scan_sequence=1, now_monotonic=10.0
        )
        self.assertFalse(cov_front_gap["is_covered"])
        self.assertEqual(cov_front_gap["status"], CoverageStatus.INSUFFICIENT_COVERAGE.value)
        self.assertGreater(cov_front_gap["max_encountered_gap_deg"], 20.0)

    # ------------------------------------------------------------------
    # 4. Scan point count & angular distribution on real Phase 2.7 captures
    # ------------------------------------------------------------------
    def test_04_phase27_real_scan_distribution_and_honest_coverage_block(self):
        revs_base = _load_phase27_revs("p27_baseline_raw.csv", max_revs=20)
        self.assertEqual(len(revs_base), 20)

        val = CandidateCoverageValidator()
        gen = CandidateTrajectoryGenerator(coverage_validator=val)
        traj = gen.generate_straight_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.60)
        det = ObstacleDetector(port=None, safe_distance_m=0.20)

        for rid, raw_all in revs_base.items():
            pos = [p for p in raw_all if p[2] > 0]
            # Real normal-mode A1M8 delivers ~256 raw slots and ~115-133 positive points
            self.assertGreaterEqual(len(raw_all), 250)
            self.assertGreaterEqual(len(pos), 110)

            snap = LidarScanSnapshot.from_raw_scan(pos, sequence_number=rid, timestamp_monotonic=float(rid))
            self.assertEqual(snap.filtering_stats.rejected_near_field, 0)
            self.assertEqual(snap.filtering_stats.rejected_far_field, 0)
            self.assertEqual(snap.filtering_stats.rejected_invalid_numeric, 0)

            # Fixed forward-cone check agrees with assess_scan_completeness on real corridor scans
            fo = det.assess_front_obstacle(pos)
            comp = det.assess_scan_completeness(pos)
            self.assertEqual(fo["status"], "CLEAR")
            self.assertEqual(fo["front_points_count"], comp["front_points_count"])
            self.assertGreaterEqual(fo["front_points_count"], 12)

            # Honest safety invariant: real normal-mode single revs have >10 deg physical gaps
            # and MUST still fail CandidateCoverageValidator (never bypassed).
            cov = val.validate_trajectory_coverage(traj, snap, margin=0.05, auto_densify=True)
            self.assertFalse(cov.is_covered)
            self.assertEqual(cov.status, CoverageStatus.INSUFFICIENT_COVERAGE)
            self.assertGreater(cov.max_encountered_gap_deg, DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG)

    # ------------------------------------------------------------------
    # 5. Forward-cone filtering fix & fail-closed regression checks
    # ------------------------------------------------------------------
    def test_05_forward_cone_filtering_fix_preserves_distant_cone_and_blocks_obstacles(self):
        det = ObstacleDetector(port=None, safe_distance_m=0.20)

        # (a) Real Phase 2.7 rep_c revolution(s) where narrow |ry|<=0.384m previously caused
        #     false UNKNOWN_NO_FRONT_POINTS despite having >=7 genuine +-25 deg points
        revs_c = _load_phase27_revs("p27_rep_c_raw.csv", max_revs=100)
        for rid, raw_all in revs_c.items():
            pos = [p for p in raw_all if p[2] > 0]
            fo = det.assess_front_obstacle(pos)
            comp = det.assess_scan_completeness(pos)
            self.assertNotEqual(fo["status"], "UNKNOWN_NO_FRONT_POINTS", f"False unknown front on rep_c rev {rid}")
            self.assertEqual(fo["front_points_count"], comp["front_points_count"])
            self.assertGreaterEqual(fo["front_points_count"], 7)

        # (b) Open corridor where straight-ahead +-5 deg has NO returns (e.g. >6m open doorway)
        #     but +-10..24 deg walls at 3.5m DO have valid returns (|ry| = 0.61..1.42m > 0.384m)
        corridor_scan = [
            (15, 12.0, 3500.0),
            (15, 18.0, 3400.0),
            (15, 342.0, 3400.0),
            (15, 348.0, 3500.0),
        ] + [(15, float(a), 1500.0) for a in range(40, 321, 5)]
        fo_corr = det.assess_front_obstacle(corridor_scan)
        self.assertFalse(fo_corr["is_blocked"])
        self.assertEqual(fo_corr["status"], "CLEAR")
        self.assertEqual(fo_corr["front_points_count"], 4)
        self.assertAlmostEqual(fo_corr["min_dist_m"], 3.4, places=2)

        # (c) Genuine zero points in [-25, +25 deg] MUST STILL fail closed as UNKNOWN_NO_FRONT_POINTS
        blind_front_scan = [(15, float(a), 2000.0) for a in range(26, 335, 3)]
        fo_blind = det.assess_front_obstacle(blind_front_scan)
        self.assertTrue(fo_blind["is_blocked"])
        self.assertEqual(fo_blind["status"], "UNKNOWN_NO_FRONT_POINTS")
        self.assertIsNone(fo_blind["min_dist_m"])
        self.assertEqual(fo_blind["front_points_count"], 0)

        # (d) Close corridor obstacle (<= 0.20m) MUST block and report exact blocking distance
        #     even if a non-blocking side-cone point exists outside the lateral corridor
        mixed_obs_scan = [
            (15, 24.0, 1000.0),   # ry = 407 mm (> 320 mm corridor), non-blocking
            (15, 0.0, 180.0),     # ry = 0 mm (<= 320 mm corridor), <= 200 mm -> BLOCKING
        ]
        fo_obs = det.assess_front_obstacle(mixed_obs_scan)
        self.assertTrue(fo_obs["is_blocked"])
        self.assertEqual(fo_obs["status"], "OBSTACLE_BLOCKED")
        self.assertAlmostEqual(fo_obs["min_dist_m"], 0.18, places=3)

        # (e) With custom narrow corridor, non-blocking closer cone point must NOT mask blocking distance
        narrow_scan = [
            (15, 24.0, 300.0),    # ry = 122 mm (> 100 mm narrow corridor), NOT blocking
            (15, 0.0, 450.0),     # ry = 0 mm (<= 100 mm), <= 500 mm threshold -> BLOCKING
        ]
        fo_narrow = det.assess_front_obstacle(narrow_scan, threshold_m=0.50, corridor_half_width_m=0.10)
        self.assertTrue(fo_narrow["is_blocked"])
        self.assertEqual(fo_narrow["status"], "OBSTACLE_BLOCKED")
        self.assertAlmostEqual(fo_narrow["min_dist_m"], 0.45, places=3)

        # (f) Non-blocking point outside corridor within threshold distance must NOT false-trigger obstacle
        side_only_scan = [
            (15, 25.0, 400.0),    # ry = 169 mm (> 100 mm narrow corridor), outside corridor
            (15, 0.0, 2500.0),    # clear ahead
        ]
        fo_side = det.assess_front_obstacle(side_only_scan, threshold_m=0.50, corridor_half_width_m=0.10)
        self.assertFalse(fo_side["is_blocked"])
        self.assertEqual(fo_side["status"], "CLEAR")
        self.assertAlmostEqual(fo_side["min_dist_m"], 2.50, places=3)

    # ------------------------------------------------------------------
    # 6. Coverage calculation & unchanged 10.0 deg threshold
    # ------------------------------------------------------------------
    def test_06_coverage_validator_preserves_10deg_threshold_and_wraparound(self):
        self.assertEqual(DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG, 10.0)
        self.assertEqual(DEFAULT_FREE_SPACE_EPSILON_M, 0.05)

        val = CandidateCoverageValidator()
        gen = CandidateTrajectoryGenerator(coverage_validator=val)
        traj = gen.generate_straight_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.60)

        # Dense 360 scan with 9.0 deg gap straddling 0/360 (355.5 .. 4.5) -> PASS
        scan_9deg = [p for p in _make_dense_room_scan(1.5, 3000.0) if not (p[1] > 355.5 or p[1] < 4.5)]
        snap_ok = LidarScanSnapshot.from_raw_scan(scan_9deg, sequence_number=1, timestamp_monotonic=10.0)
        res_ok = val.validate_trajectory_coverage(traj, snap_ok, margin=0.05, auto_densify=True)
        self.assertTrue(res_ok.is_covered)
        self.assertLessEqual(res_ok.max_encountered_gap_deg, 10.0)

        # Dense 360 scan with 10.5 deg gap straddling 0/360 (354.75 .. 5.25) -> FAIL
        scan_105deg = [p for p in _make_dense_room_scan(1.5, 3000.0) if not (p[1] > 354.75 or p[1] < 5.25)]
        snap_fail = LidarScanSnapshot.from_raw_scan(scan_105deg, sequence_number=2, timestamp_monotonic=10.1)
        res_fail = val.validate_trajectory_coverage(traj, snap_fail, margin=0.05, auto_densify=True)
        self.assertFalse(res_fail.is_covered)
        self.assertEqual(res_fail.status, CoverageStatus.INSUFFICIENT_COVERAGE)
        self.assertGreater(res_fail.max_encountered_gap_deg, 10.0)

    # ------------------------------------------------------------------
    # 7. End-to-end NavigationController unknown-space & collision safety
    # ------------------------------------------------------------------
    def test_07_navigation_controller_safety_behavior_unchanged(self):
        det = ObstacleDetector(port=None, safe_distance_m=0.20)
        nav = NavigationController(
            path_planner=PathPlanner(0.0, 0.0, 0.0),
            obstacle_detector=det,
            odometry_tracker=LidarOdometryTracker(0.0, 0.0, 0.0),
        )
        nav.reset_target(1.8, 0.0, now=10.0)
        us = _healthy_no_echo_us()

        # (a) Dense clear scan -> MOVE_FORWARD
        dense_clear = _make_dense_room_scan(2.0, 3000.0)
        cmd, act, diag = nav.compute_step(
            scan=dense_clear, us_data=us, target_x=1.8, target_y=0.0, now=10.1,
            scan_sequence=1, scan_timestamp_monotonic=10.1,
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertTrue(diag["coverage_is_covered"])

        # (b) Missing 15-deg wedge in forward path -> UNKNOWN_SPACE_COVERAGE (STOP)
        gapped = [p for p in dense_clear if not (10.0 < p[1] < 25.0)]
        cmd_g, act_g, diag_g = nav.compute_step(
            scan=gapped, us_data=us, target_x=1.8, target_y=0.0, now=10.2,
            scan_sequence=2, scan_timestamp_monotonic=10.2,
        )
        self.assertEqual(cmd_g, "STOP")
        self.assertEqual(act_g, "UNKNOWN_SPACE_COVERAGE")
        self.assertFalse(diag_g["coverage_is_covered"])

        # (c) Zero valid points in [-25, +25 deg] -> UNKNOWN_FRONT_SPACE (STOP)
        no_front = [p for p in dense_clear if 26.0 <= p[1] <= 334.0]
        cmd_nf, act_nf, diag_nf = nav.compute_step(
            scan=no_front, us_data=us, target_x=1.8, target_y=0.0, now=10.3,
            scan_sequence=3, scan_timestamp_monotonic=10.3,
        )
        self.assertEqual(cmd_nf, "STOP")
        self.assertEqual(act_nf, "UNKNOWN_FRONT_SPACE")
        self.assertTrue(diag_nf["is_blocked"])

        # (d) Real obstacle at 15 cm straight ahead -> STOP / OBSTACLE_HALT
        obs_scan = [(15, 0.0, 150.0)] + [p for p in dense_clear if p[1] != 0.0]
        cmd_o, act_o, diag_o = nav.compute_step(
            scan=obs_scan, us_data=us, target_x=1.8, target_y=0.0, now=10.4,
            scan_sequence=4, scan_timestamp_monotonic=10.4,
        )
        self.assertEqual(cmd_o, "STOP")
        self.assertIn(act_o, ("OBSTACLE_HALT", "OBSTACLE_BLOCKED"))
        self.assertTrue(diag_o["is_blocked"])
        self.assertAlmostEqual(diag_o["min_dist_m"], 0.15, places=2)


if __name__ == "__main__":
    unittest.main()
