#!/usr/bin/env python3
"""
Stage 4 (P3) Offline Verification Tests — Fault Classification & Watchdog Deadline Preservation
===============================================================================================
Strictly offline tests (zero hardware access):
1. Verify configured watchdog deadline & thresholds are preserved unchanged:
   `stall_timeout_s = 3.5 s`, `stall_min_progress_m = 0.03 m`, `stall_min_turn_deg = 3.0 deg`,
   plus coverage `10.0 deg` and ultrasonic `20.0 cm`.
2. Confirmed Mechanical Stall (`STALL_FAULT` / `CONFIRMED_MECHANICAL_STALL`):
   ACKs succeed AND real Boost `ScanMatcher2D` runs and converges showing zero physical
   displacement over `3.5 s` -> halts fail-closed with `STOP` + `STALL_FAULT` citing `valid_matches > 0`.
3. Localization Unavailability (`LOCALIZATION_UNAVAILABLE_FAULT`):
   ACKs succeed cleanly (`ack_timeouts=0`), yet localization produces `0` valid scan matches
   over `3.5 s` (e.g., frozen duplicate LiDAR `scan_sequence` or rejected scan matches) ->
   halts fail-closed at the exact `3.5 s` deadline with `STOP` + `LOCALIZATION_UNAVAILABLE_FAULT`
   instead of falsely claiming confirmed mechanical stall.
4. Arduino Communication Failure (`ARDUINO_COMM_FAULT`):
   - Case 4A: 3 consecutive ACK timeouts -> immediate `ARDUINO_COMM_FAULT` + `STOP` (P0).
   - Case 4B: Intermittent ACK timeouts preventing any valid scan match across the `3.5 s`
     deadline -> `ARDUINO_COMM_FAULT` + `STOP` at the exact `3.5 s` deadline.
5. `EMERGENCY_STOP` retains absolute precedence over all three fault classes, and `reset_target()`
   cleanly clears all fault latches and window counters.
"""

import csv
import os
import sys
import unittest
from collections import defaultdict
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import main
from navigation.coverage_validator import DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from navigation.scan_matcher import ScanMatchResult
from safety.ultrasonic_health import ULTRASONIC_PROXIMITY_STOP_CM
from tests.test_basic_autonomous_navigation import make_room_scan

BOOST_CAPTURE_CSV = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "logs",
        "lidar_boost_verification_20261125_102218",
        "boost_verification_raw.csv",
    )
)


def _load_captured_boost_revolutions():
    revs = defaultdict(list)
    with open(BOOST_CAPTURE_CSV, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            dist_mm = float(row["distance_mm"])
            if dist_mm > 0.0:
                revs[int(row["revolution_index"])].append(
                    (int(row["quality"]), float(row["angle_deg"]), dist_mm)
                )
    return [revs[k] for k in sorted(revs.keys())]


def _healthy_us() -> dict:
    return {
        "F": 250.0,
        "B": 250.0,
        "L": 250.0,
        "R": 250.0,
        "is_fresh": True,
        "age_s": 0.05,
    }


def _make_controller(**kwargs) -> NavigationController:
    return NavigationController(
        path_planner=PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0),
        obstacle_detector=ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0),
        odometry_tracker=LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0),
        **kwargs,
    )


class TestStage4P3FaultClassification(unittest.TestCase):
    """Offline P3 tests verifying exact separation of Comm Fault, Localization Unavailable, and Stall."""

    @classmethod
    def setUpClass(cls):
        assert os.path.exists(BOOST_CAPTURE_CSV), f"Missing Boost capture CSV: {BOOST_CAPTURE_CSV}"
        cls.boost_revs = _load_captured_boost_revolutions()
        assert len(cls.boost_revs) >= 20

    def test_01_configured_watchdog_deadline_and_safety_thresholds_unchanged(self):
        nav = _make_controller()
        self.assertEqual(nav.stall_timeout_s, 3.5)
        self.assertEqual(nav.stall_min_progress_m, 0.03)
        self.assertEqual(nav.stall_min_turn_deg, 3.0)
        self.assertEqual(DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG, 10.0)
        self.assertEqual(ULTRASONIC_PROXIMITY_STOP_CM, 20.0)
        self.assertEqual(nav._coverage_validator.max_angular_gap_deg, 10.0)

    def test_02_confirmed_mechanical_stall_on_real_stationary_boost_scans(self):
        """
        ACKs succeed AND ScanMatcher2D converges on real stationary Boost scans
        showing zero physical displacement for >= 3.5 s -> STALL_FAULT (CONFIRMED_MECHANICAL_STALL).
        """
        nav = _make_controller()  # Default 3.5 s deadline unchanged
        nav.reset_target(1.8, 0.0, now=100.0)
        us = _healthy_us()

        triggered_at = None
        last_cmd = None
        last_act = None
        last_diag = None

        for step in range(40):
            t_now = 100.0 + step * 0.15
            scan = self.boost_revs[step % len(self.boost_revs)]
            cmd, act, diag = nav.compute_step(
                scan=scan, us_data=us, target_x=1.8, target_y=0.0, now=t_now, scan_sequence=step + 1
            )
            last_cmd, last_act, last_diag = cmd, act, diag
            if act != "DRIVING_FORWARD":
                triggered_at = t_now - 100.0
                break
            nav.update_odometry(
                scan=scan, cmd=cmd, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.15, scan_sequence=step + 1
            )
            nav.refresh_post_odometry_diagnostics(diag)

        self.assertIsNotNone(triggered_at)
        self.assertGreaterEqual(triggered_at, 3.5)
        self.assertLessEqual(triggered_at, 3.7)
        self.assertEqual(last_cmd, "STOP")
        self.assertEqual(last_act, "STALL_FAULT")
        self.assertTrue(nav.stall_fault_triggered)
        self.assertFalse(nav.comm_fault_triggered)
        self.assertFalse(nav.localization_unavailable_triggered)
        self.assertEqual(nav.fault_category, "CONFIRMED_MECHANICAL_STALL")
        self.assertEqual(last_diag["fault_category"], "CONFIRMED_MECHANICAL_STALL")
        self.assertGreater(last_diag["stall_valid_matches"], 15)
        self.assertIn("valid_matches=", nav.abort_reason)

    def test_03_localization_unavailability_from_frozen_duplicate_scan_sequence(self):
        """
        ACKs succeed on every cycle (`ack_timeouts=0`), yet LiDAR scan_sequence stays stuck
        so 0 valid scan matches occur over 3.5 s -> fails closed at 3.5 s with
        LOCALIZATION_UNAVAILABLE_FAULT (NOT STALL_FAULT and NOT ARDUINO_COMM_FAULT).
        """
        nav = _make_controller()  # Default 3.5 s deadline unchanged
        nav.reset_target(1.8, 0.0, now=200.0)
        us = _healthy_us()
        scan = self.boost_revs[0]

        triggered_at = None
        last_cmd = None
        last_act = None
        last_diag = None

        for step in range(40):
            t_now = 200.0 + step * 0.15
            # Constant scan_sequence=1 simulates frozen/duplicate scans preventing ICP from running
            cmd, act, diag = nav.compute_step(
                scan=scan, us_data=us, target_x=1.8, target_y=0.0, now=t_now, scan_sequence=1
            )
            last_cmd, last_act, last_diag = cmd, act, diag
            if act != "DRIVING_FORWARD":
                triggered_at = t_now - 200.0
                break
            nav.update_odometry(
                scan=scan, cmd=cmd, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.15, scan_sequence=1
            )
            nav.refresh_post_odometry_diagnostics(diag)

        self.assertIsNotNone(triggered_at)
        self.assertGreaterEqual(triggered_at, 3.5)
        self.assertLessEqual(triggered_at, 3.7)
        self.assertEqual(last_cmd, "STOP")
        self.assertEqual(last_act, "LOCALIZATION_UNAVAILABLE_FAULT")
        self.assertTrue(nav.localization_unavailable_triggered)
        self.assertFalse(nav.stall_fault_triggered)
        self.assertFalse(nav.comm_fault_triggered)
        self.assertEqual(nav.fault_category, "LOCALIZATION_UNAVAILABLE_FAULT")
        self.assertEqual(last_diag["fault_category"], "LOCALIZATION_UNAVAILABLE_FAULT")
        self.assertEqual(last_diag["stall_valid_matches"], 0)
        self.assertEqual(last_diag["stall_ack_timeouts"], 0)
        self.assertIn("0 valid LiDAR scan matches", nav.abort_reason)

        # Next compute_step holds STOP / LOCALIZATION_UNAVAILABLE_FAULT
        c_hold, a_hold, d_hold = nav.compute_step(
            scan=scan, us_data=us, target_x=1.8, target_y=0.0, now=205.0, scan_sequence=2
        )
        self.assertEqual(c_hold, "STOP")
        self.assertEqual(a_hold, "LOCALIZATION_UNAVAILABLE_FAULT")
        self.assertEqual(d_hold["stall_state"], "LOCALIZATION_UNAVAILABLE")

    def test_04_arduino_comm_fault_both_consecutive_and_intermittent_watchdog(self):
        """
        Distinguishes ARDUINO_COMM_FAULT from STALL_FAULT / LOCALIZATION_UNAVAILABLE_FAULT
        both on consecutive ACK timeouts (P0) and when intermittent timeouts starve matching
        across the 3.5 s deadline.
        """
        # Case A: Consecutive ACK timeouts -> immediate ARDUINO_COMM_FAULT
        nav_a = _make_controller(max_consecutive_ack_timeouts=3)
        nav_a.reset_target(1.8, 0.0, now=300.0)
        room = make_room_scan()
        us = _healthy_us()
        for step in range(1, 4):
            cmd, _, _ = nav_a.compute_step(
                scan=room, us_data=us, target_x=1.8, target_y=0.0, now=300.0 + step * 0.2, scan_sequence=step
            )
            nav_a.update_odometry(scan=room, cmd=cmd, ack=None, dt=0.2, scan_sequence=step)
        self.assertTrue(nav_a.comm_fault_triggered)
        self.assertEqual(nav_a.mission_abort_action, "ARDUINO_COMM_FAULT")
        self.assertEqual(nav_a.fault_category, "ARDUINO_COMM_FAULT")
        self.assertFalse(nav_a.stall_fault_triggered)
        self.assertFalse(nav_a.localization_unavailable_triggered)

        # Case B: Intermittent ACK timeouts with scan-match failure across 3.5 s deadline -> ARDUINO_COMM_FAULT
        nav_b = _make_controller(max_consecutive_ack_timeouts=5)
        nav_b.reset_target(1.8, 0.0, now=400.0)
        triggered_act = None
        with mock.patch.object(
            nav_b.tracker.scan_matcher,
            "match",
            return_value=ScanMatchResult(valid=False, message="Simulated match unavailable"),
        ):
            for step in range(30):
                t_now = 400.0 + step * 0.2
                # Keep has_longitudinal_uncertainty=False to isolate watchdog classification
                nav_b.tracker.has_longitudinal_uncertainty = False
                cmd, act, diag = nav_b.compute_step(
                    scan=room, us_data=us, target_x=1.8, target_y=0.0, now=t_now, scan_sequence=step + 1
                )
                if act != "DRIVING_FORWARD":
                    triggered_act = act
                    break
                ack = None if (step % 2 == 0) else "ACK: EXECUTING_MOVE_FORWARD"
                nav_b.update_odometry(scan=room, cmd=cmd, ack=ack, dt=0.2, scan_sequence=step + 1)

        self.assertEqual(triggered_act, "ARDUINO_COMM_FAULT")
        self.assertTrue(nav_b.comm_fault_triggered)
        self.assertEqual(nav_b.fault_category, "ARDUINO_COMM_FAULT")
        self.assertFalse(nav_b.stall_fault_triggered)

    def test_05_emergency_stop_overrides_all_three_fault_classes_and_reset_clears_all(self):
        room = make_room_scan()
        us = _healthy_us()

        for fault_name, setup_fn in [
            ("ARDUINO_COMM_FAULT", lambda n: (setattr(n, "mission_aborted", True), setattr(n, "comm_fault_triggered", True), setattr(n, "mission_abort_action", "ARDUINO_COMM_FAULT"), setattr(n, "fault_category", "ARDUINO_COMM_FAULT"))),
            ("LOCALIZATION_UNAVAILABLE_FAULT", lambda n: (setattr(n, "mission_aborted", True), setattr(n, "localization_unavailable_triggered", True), setattr(n, "mission_abort_action", "LOCALIZATION_UNAVAILABLE_FAULT"), setattr(n, "fault_category", "LOCALIZATION_UNAVAILABLE_FAULT"))),
            ("STALL_FAULT", lambda n: (setattr(n, "mission_aborted", True), setattr(n, "stall_fault_triggered", True), setattr(n, "mission_abort_action", "STALL_FAULT"), setattr(n, "fault_category", "CONFIRMED_MECHANICAL_STALL"))),
        ]:
            with self.subTest(fault=fault_name):
                nav = _make_controller()
                nav.reset_target(1.8, 0.0, now=10.0)
                setup_fn(nav)

                # E-stop MUST override immediately
                cmd_e, act_e, _ = nav.compute_step(
                    scan=room, us_data=us, target_x=1.8, target_y=0.0, is_emergency_stop=True, now=10.5
                )
                self.assertEqual(cmd_e, "EMERGENCY_STOP")
                self.assertEqual(act_e, "EMERGENCY_STOP")

                # reset_target MUST clear all fault latches and counters cleanly
                nav.reset_target(1.8, 0.0, now=20.0)
                self.assertFalse(nav.mission_aborted)
                self.assertFalse(nav.comm_fault_triggered)
                self.assertFalse(nav.localization_unavailable_triggered)
                self.assertFalse(nav.stall_fault_triggered)
                self.assertIsNone(nav.fault_category)
                self.assertEqual(nav.stall_odometry_updates, 0)
                self.assertEqual(nav.stall_valid_matches, 0)


if __name__ == "__main__":
    unittest.main()
