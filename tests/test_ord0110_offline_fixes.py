#!/usr/bin/env python3
"""
CartMate ORD_0110 Offline Corrective Fixes Verification & Phase 2.7 Replay Suite
================================================================================
Strictly offline unit, regression, and real Phase 2.7 scan replay tests covering
all 20 required verification scenarios across Phases 1–8.

- Zero serial port access (never opens /dev/ttyACM0 or /dev/ttyUSB0).
- Zero hardware, motor, firmware, or live MQTT interaction.
- Never modifies or relaxes CandidateCoverageValidator thresholds.
- Preserves logs/shadow_trial_255.jsonl and all logs/phase_2_7_evidence_20261124/ files.
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
import threading
import time
import unittest
from collections import defaultdict
from unittest.mock import MagicMock

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import main
from hardware.arduino_bridge import (
    ArduinoBridge,
    ULTRASONIC_NO_ECHO_THRESHOLD_CM,
    classify_ultrasonic_telemetry,
)
from navigation.coverage_validator import (
    CandidateCoverageValidator,
    DEFAULT_FOOTPRINT_SAMPLE_STEP_M,
    DEFAULT_FREE_SPACE_EPSILON_M,
    DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG,
)
from navigation.navigation_controller import (
    NavigationController,
    validate_command_ack,
)
from navigation.obstacle_detector import ObstacleDetector, _safe_get_health
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from navigation.scan_matcher import ScanMatcher2D
from rplidar import RPLidarException
from tests.test_basic_autonomous_navigation import (
    make_parallel_aisle_scan,
    make_room_scan,
)
from tests.test_scan_matcher import (
    cartesian_to_rplidar_format,
    generate_synthetic_room,
    transform_robot_observation,
)

PHASE27_BASELINE_CSV = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "logs",
        "phase_2_7_evidence_20261124",
        "p27_baseline_raw.csv",
    )
)


def _load_phase27_positive_revolutions(max_revs: int = 100):
    revs = defaultdict(list)
    with open(PHASE27_BASELINE_CSV, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            ri = int(row["revolution_index"])
            if 1 <= ri <= max_revs and row["category"] == "POSITIVE":
                revs[ri].append(
                    (int(row["quality"]), float(row["angle_deg"]), float(row["distance_mm"]))
                )
    return revs


def _healthy_us(dist_cm: float = 100.0) -> dict:
    return {
        "F": dist_cm,
        "B": dist_cm,
        "L": dist_cm,
        "R": dist_cm,
        "is_fresh": True,
        "age_s": 0.05,
    }


def _make_controller(**kwargs) -> NavigationController:
    planner = PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0)
    detector = ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0)
    tracker = LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0)
    return NavigationController(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        **kwargs,
    )


class TestOrd0110OfflineFixes(unittest.TestCase):
    """Comprehensive offline verification of all 20 ORD_0110 corrective fix requirements."""

    # 1. Partial startup scan followed by complete scan
    def test_01_partial_startup_scan_followed_by_complete_scan(self):
        nav = _make_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        us = _healthy_us(100.0)

        # Partial startup scan: 12 points clustered in [0, 33 deg] (narrow span, huge gap)
        partial_scan = [(15, float(i * 3), 2500.0) for i in range(12)]
        cmd1, act1, diag1 = nav.compute_step(
            scan=partial_scan, us_data=us, target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertEqual(cmd1, "STOP")
        self.assertEqual(act1, "WAITING_FOR_SENSORS")
        self.assertFalse(diag1["scan_valid"])

        # Complete covered 360-degree room scan follows -> authorizes MOVE_FORWARD
        full_scan = make_room_scan(cart_x=0.0, cart_y=0.0)
        cmd2, act2, diag2 = nav.compute_step(
            scan=full_scan, us_data=us, target_x=1.8, target_y=0.0, now=10.2, scan_sequence=2
        )
        self.assertEqual(cmd2, "MOVE_FORWARD")
        self.assertEqual(act2, "DRIVING_FORWARD")
        self.assertTrue(diag2["scan_valid"])
        self.assertTrue(diag2["coverage_is_covered"])

    # 2. Localization uncertainty followed by successful recovery
    def test_02_localization_uncertainty_followed_by_successful_recovery(self):
        nav = _make_controller(max_localization_recovery_attempts=5, localization_recovery_timeout_s=5.0)
        nav.reset_target(1.8, 0.0, now=10.0)
        us = _healthy_us(100.0)

        # Trigger localization uncertainty via failed match on sparse scan
        nav.tracker.has_longitudinal_uncertainty = True
        nav.tracker.last_scan = [(15, float(i * 3), 2500.0) for i in range(12)]

        # First cycle: halts safely with LOCALIZATION_UNCERTAINTY (no blind motion)
        scan_a = make_room_scan(cart_x=0.0, cart_y=0.0)
        cmd1, act1, diag1 = nav.compute_step(
            scan=scan_a, us_data=us, target_x=1.8, target_y=0.0, now=10.1, scan_sequence=10
        )
        self.assertEqual(cmd1, "STOP")
        self.assertEqual(act1, "LOCALIZATION_UNCERTAINTY")
        self.assertTrue(diag1["has_long_uncertainty"])

        # Second cycle (fresh complete scan seeds baseline because previous last_scan was partial)
        scan_b = make_room_scan(cart_x=0.0, cart_y=0.0)
        cmd2, act2, _ = nav.compute_step(
            scan=scan_b, us_data=us, target_x=1.8, target_y=0.0, now=10.2, scan_sequence=11
        )
        self.assertEqual(cmd2, "STOP")
        self.assertEqual(act2, "LOCALIZATION_UNCERTAINTY")

        # Third cycle (distinct fresh complete scan matches cleanly while stationary -> RECOVERED!)
        scan_c = make_room_scan(cart_x=0.0, cart_y=0.0)
        cmd3, act3, diag3 = nav.compute_step(
            scan=scan_c, us_data=us, target_x=1.8, target_y=0.0, now=10.3, scan_sequence=12
        )
        self.assertFalse(nav.tracker.has_longitudinal_uncertainty)
        self.assertEqual(cmd3, "MOVE_FORWARD")
        self.assertEqual(act3, "DRIVING_FORWARD")
        self.assertFalse(diag3["mission_aborted"])
        # Pose must NOT have drifted during stationary recovery
        self.assertEqual(nav.tracker.get_pose(), {"x": 0.0, "y": 0.0, "theta": 0.0})

    # 3. Localization uncertainty followed by bounded mission abort
    def test_03_localization_uncertainty_followed_by_bounded_mission_abort(self):
        nav = _make_controller(max_localization_recovery_attempts=3, localization_recovery_timeout_s=2.0)
        nav.reset_target(1.8, 0.0, now=10.0)
        us = _healthy_us(100.0)

        # Enter parallel-aisle degeneracy
        aisle0 = make_parallel_aisle_scan(cart_x=0.0)
        aisle1 = make_parallel_aisle_scan(cart_x=0.10)
        nav.update_odometry(aisle0, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1, scan_sequence=1)
        nav.update_odometry(aisle1, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1, scan_sequence=2)
        self.assertTrue(nav.tracker.has_longitudinal_uncertainty)

        actions = []
        for step in range(1, 7):
            s = make_parallel_aisle_scan(cart_x=0.10)
            cmd, act, diag = nav.compute_step(
                scan=s, us_data=us, target_x=1.8, target_y=0.0, now=10.0 + step * 0.2, scan_sequence=2 + step
            )
            self.assertEqual(cmd, "STOP")
            actions.append(act)
            nav.update_odometry(s, cmd=cmd, ack="ACK:STOP", dt=0.2, scan_sequence=2 + step)

        self.assertIn("LOCALIZATION_UNCERTAINTY", actions)
        self.assertEqual(actions[-1], "LOCALIZATION_ABORT")
        self.assertTrue(nav.mission_aborted)
        self.assertIn("Localization recovery failed", nav.abort_reason)

    # 4. No permanent STOP deadlock — reproduced using real Phase 2.7 baseline scans
    def test_04_no_permanent_stop_deadlock_on_real_phase27_scans(self):
        self.assertTrue(os.path.exists(PHASE27_BASELINE_CSV), "Phase 2.7 baseline CSV missing")
        revs = _load_phase27_positive_revolutions(max_revs=15)
        self.assertGreaterEqual(len(revs), 10)

        # Test localization recovery path (coverage disabled here solely to isolate
        # ScanMatcher2D + recovery behavior on real Phase 2.7 scans; coverage tested separately)
        nav = _make_controller(enforce_candidate_coverage=False, max_localization_recovery_attempts=5)
        nav.reset_target(1.8, 0.0, now=100.0)
        us = _healthy_us(100.0)

        # Reproduce exact ORD_0110 failure: partial 12-pt reference -> has_longitudinal_uncertainty=True
        nav.tracker.last_scan = revs[1][:12]
        nav.tracker.last_action = "MOVE_FORWARD"
        nav.update_odometry(revs[2], cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.13, scan_sequence=2)
        self.assertTrue(nav.tracker.has_longitudinal_uncertainty)

        # Now feed real Phase 2.7 complete revolutions while stopped -> MUST recover (no permanent deadlock!)
        recovered = False
        for idx, rid in enumerate(range(3, 10), start=1):
            cmd, act, diag = nav.compute_step(
                scan=revs[rid], us_data=us, target_x=1.8, target_y=0.0, now=100.0 + idx * 0.13, scan_sequence=rid
            )
            nav.update_odometry(revs[rid], cmd=cmd, ack="ACK:STOP" if cmd == "STOP" else "ACK: EXECUTING_MOVE_FORWARD", dt=0.13, scan_sequence=rid)
            if not nav.tracker.has_longitudinal_uncertainty:
                recovered = True
                self.assertEqual(cmd, "MOVE_FORWARD")
                break
        self.assertTrue(recovered, "Localization remained permanently deadlocked on real Phase 2.7 scans!")

    # 5. Zero front LiDAR points treated as UNKNOWN / BLOCKED
    def test_05_zero_front_lidar_points_treated_as_unknown_blocked(self):
        det = ObstacleDetector(port=None, safe_distance_m=0.20)
        # Side & rear points only; ZERO points in [-25, +25 deg] forward cone
        no_front_scan = [(15, float(a), 2500.0) for a in range(30, 331, 3)]

        blocked, min_d = det.check_front_obstacle(no_front_scan)
        self.assertTrue(blocked)
        self.assertEqual(min_d, 0.0)

        front_info = det.assess_front_obstacle(no_front_scan)
        self.assertTrue(front_info["is_blocked"])
        self.assertEqual(front_info["status"], "UNKNOWN_NO_FRONT_POINTS")
        self.assertIsNone(front_info["min_dist_m"])

        nav = _make_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd, act, diag = nav.compute_step(
            scan=no_front_scan, us_data=_healthy_us(100.0), target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(act, "UNKNOWN_FRONT_SPACE")
        self.assertTrue(diag["is_blocked"])

    # 6. Insufficient angular coverage rejected
    def test_06_insufficient_angular_coverage_rejected(self):
        nav = _make_controller(enforce_candidate_coverage=True)
        nav.reset_target(1.8, 0.0, now=10.0)

        # 160-point dense room scan EXCEPT a 25-deg missing wedge [5..30 deg] (>10 deg coverage threshold!)
        full_room = make_room_scan(cart_x=0.0, cart_y=0.0)
        gapped_room = [pt for pt in full_room if not (5.0 <= pt[1] <= 30.0)]
        self.assertGreater(len(gapped_room), 100)

        cmd, act, diag = nav.compute_step(
            scan=gapped_room, us_data=_healthy_us(100.0), target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(act, "UNKNOWN_SPACE_COVERAGE")
        self.assertFalse(diag["coverage_is_covered"])
        self.assertGreater(diag["coverage_max_gap_deg"], DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG)

    # 7. Existing coverage thresholds preserved unchanged
    def test_07_existing_coverage_thresholds_preserved(self):
        self.assertEqual(DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG, 10.0)
        self.assertEqual(DEFAULT_FREE_SPACE_EPSILON_M, 0.05)
        self.assertEqual(DEFAULT_FOOTPRINT_SAMPLE_STEP_M, 0.04)

        val = CandidateCoverageValidator()
        nav = _make_controller()
        self.assertEqual(nav._coverage_validator.max_angular_gap_deg, val.max_angular_gap_deg)
        self.assertEqual(nav._coverage_validator.free_space_epsilon_m, val.free_space_epsilon_m)
        self.assertEqual(nav._coverage_validator.sample_step_m, val.sample_step_m)

    # 8. Duplicate scan sequence ignored by odometry
    def test_08_duplicate_scan_sequence_ignored_by_odometry(self):
        room_pts = generate_synthetic_room(width=4.0, length=4.0, points_per_wall=50)
        scan0 = cartesian_to_rplidar_format(room_pts)
        scan1 = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.10, 0.0, 0.0))

        tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
        tracker.update_from_scan(scan0, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True, scan_sequence=1)
        d1, m1, p1 = tracker.update_from_scan(scan1, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True, scan_sequence=2)
        self.assertTrue(m1)
        self.assertAlmostEqual(p1["x"], 0.10, delta=0.015)

        # Replay exact same scan_sequence=2 (even if scan payload were shifted!) -> MUST be ignored!
        scan2 = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.20, 0.0, 0.0))
        d_dup, m_dup, p_dup = tracker.update_from_scan(
            scan2, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True, scan_sequence=2
        )
        self.assertEqual(d_dup, 0.0)
        self.assertFalse(m_dup)
        self.assertTrue(tracker.last_update_was_duplicate)
        self.assertEqual(p_dup, p1)

    # 9. Stale scan rejected
    def test_09_stale_scan_rejected(self):
        nav = _make_controller()
        nav.detector.is_running = True
        nav.detector.scan_count = 3
        nav.detector.last_scan_monotonic = time.monotonic() - 2.5  # > 1.5 s stale
        nav.reset_target(1.8, 0.0, now=10.0)

        cmd, act, _ = nav.compute_step(
            scan=make_room_scan(), us_data=_healthy_us(100.0), target_x=1.8, target_y=0.0, now=10.1, scan_sequence=3
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(act, "WAITING_FOR_SENSORS")

    # 10. Ultrasonic NO_ECHO not treated as healthy clear space
    def test_10_ultrasonic_no_echo_not_treated_as_healthy_clear_space(self):
        bridge = ArduinoBridge(port="/dev/null")
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_all_no_echo = bridge.get_ultrasonic_distances(max_age_s=1.0)

        # Telemetry IS fresh, yet sensors are NOT healthy and NO distance is invented!
        self.assertTrue(us_all_no_echo["is_fresh"])
        self.assertFalse(us_all_no_echo["sensors_healthy"])
        self.assertTrue(us_all_no_echo["all_channels_no_echo"])
        self.assertEqual(us_all_no_echo["health_status"], "ALL_NO_ECHO_UNVERIFIED")
        self.assertIsNone(us_all_no_echo["min_front_cm"])
        self.assertIsNone(us_all_no_echo["min_valid_front_cm"])

        nav = _make_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd, act, diag = nav.compute_step(
            scan=make_room_scan(), us_data=us_all_no_echo, target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(act, "ULTRASONIC_NO_ECHO_BLOCKED")

        # Single-channel NO_ECHO also blocks autonomous motion
        bridge._parse_telemetry_line("TELE,F:80.0,B:250.0,L:85.0,R:90.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_partial = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertFalse(us_partial["sensors_healthy"])
        self.assertEqual(us_partial["health_status"], "DEGRADED_NO_ECHO")
        self.assertEqual(us_partial["min_front_cm"], 80.0)
        cmd2, act2, _ = nav.compute_step(
            scan=make_room_scan(), us_data=us_partial, target_x=1.8, target_y=0.0, now=10.2, scan_sequence=2
        )
        self.assertEqual(cmd2, "STOP")
        self.assertEqual(act2, "ULTRASONIC_NO_ECHO_BLOCKED")

        # Valid 15 cm obstacle alongside NO_ECHO still triggers 20 cm proximity stop!
        bridge._parse_telemetry_line("TELE,F:15.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_obs = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us_obs["front_obstacle_detected"])
        self.assertEqual(us_obs["min_front_cm"], 15.0)
        cmd3, act3, diag3 = nav.compute_step(
            scan=make_room_scan(), us_data=us_obs, target_x=1.8, target_y=0.0, now=10.3, scan_sequence=3
        )
        self.assertEqual(cmd3, "STOP")
        self.assertEqual(act3, "OBSTACLE_BLOCKED")
        self.assertTrue(diag3["is_blocked"])
        self.assertTrue(diag3["ultrasonic_blocked"])

    # 11. Missing or stale ultrasonic telemetry blocks movement
    def test_11_missing_or_stale_ultrasonic_blocks_movement(self):
        nav = _make_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        room = make_room_scan()

        for bad_us, expected_act in [
            (None, "WAITING_FOR_SENSORS"),
            ({"F": 80.0, "B": 80.0, "L": 80.0, "R": 80.0, "is_fresh": False, "age_s": 2.0}, "WAITING_FOR_SENSORS"),
            ({"F": 80.0, "B": 80.0, "is_fresh": True}, "ULTRASONIC_SENSOR_FAULT"),
            ({"F": float("nan"), "B": 80.0, "L": 80.0, "R": 80.0, "is_fresh": True}, "ULTRASONIC_SENSOR_FAULT"),
        ]:
            cmd, act, _ = nav.compute_step(
                scan=room, us_data=bad_us, target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1
            )
            self.assertEqual(cmd, "STOP")
            self.assertEqual(act, expected_act)

    # 12. Misaligned initial heading does NOT cause unconditional forward launch
    def test_12_misaligned_initial_heading_does_not_cause_forward_launch(self):
        room = make_room_scan(cart_x=0.0, cart_y=0.0)
        us = _healthy_us(100.0)

        # Target directly behind (-2.0, 0.0) -> heading error 180 deg -> MUST turn, NOT MOVE_FORWARD
        nav_behind = _make_controller()
        nav_behind.reset_target(-2.0, 0.0, now=10.0)
        cmd_b, act_b, _ = nav_behind.compute_step(
            scan=room, us_data=us, target_x=-2.0, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertIn(cmd_b, ("TURN_LEFT", "TURN_RIGHT"))
        self.assertNotEqual(cmd_b, "MOVE_FORWARD")
        self.assertEqual(act_b, "CORRECTING_DRIFT")

        # Cart rotated +60 deg while target is straight ahead (2.0, 0.0) -> err = -60 deg -> TURN_RIGHT
        nav_side = _make_controller()
        nav_side.reset_target(2.0, 0.0, now=10.0)
        nav_side.tracker.theta = 60.0
        cmd_r, act_r, _ = nav_side.compute_step(
            scan=room, us_data=us, target_x=2.0, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertEqual(cmd_r, "TURN_RIGHT")
        self.assertEqual(act_r, "CORRECTING_DRIFT")

        # Cart rotated -60 deg while target is straight ahead (2.0, 0.0) -> err = +60 deg -> TURN_LEFT
        nav_left = _make_controller()
        nav_left.reset_target(2.0, 0.0, now=10.0)
        nav_left.tracker.theta = -60.0
        cmd_l, act_l, _ = nav_left.compute_step(
            scan=room, us_data=us, target_x=2.0, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertEqual(cmd_l, "TURN_LEFT")
        self.assertEqual(act_l, "CORRECTING_DRIFT")

    # 13. New-order reset occurs exactly once (and waypoint transition resets once)
    def test_13_new_order_reset_occurs_exactly_once(self):
        nav = _make_controller()
        nav.reset_target = MagicMock(wraps=nav.reset_target)
        verifier = MagicMock()
        mapper = MagicMock()
        mapper.history = [1, 2]
        mapper.aligned_shelves = {"SHELF_A": {}}
        waypoints = [
            {"target_x": 1.8, "target_y": 0.0, "shelf_id": "SHELF_A"},
            {"target_x": 3.0, "target_y": 0.5, "shelf_id": "SHELF_B"},
        ]

        # Tick 1: New order ORD_0110 arrives -> reset_target called EXACTLY ONCE
        wp_idx, last_ord, last_wp, cx, cy, cth, ev = main.handle_order_and_waypoint_transition(
            current_order_id="ORD_0110",
            last_processed_order=None,
            current_waypoint_index=0,
            last_wp_idx=-1,
            waypoints=waypoints,
            now=10.0,
            lidar_tracker=nav.tracker,
            shelf_verifier=verifier,
            path_planner=nav.planner,
            lidar_mapper=mapper,
            nav_controller=nav,
            reset_cancel_fn=lambda: None,
        )
        self.assertEqual(ev, "NEW_ORDER")
        self.assertEqual(wp_idx, 0)
        self.assertEqual(last_ord, "ORD_0110")
        self.assertEqual(last_wp, 0)
        self.assertEqual(nav.reset_target.call_count, 1)

        # Tick 2: Same order, same waypoint -> ZERO resets
        wp_idx, last_ord, last_wp, _, _, _, ev2 = main.handle_order_and_waypoint_transition(
            current_order_id="ORD_0110",
            last_processed_order=last_ord,
            current_waypoint_index=0,
            last_wp_idx=last_wp,
            waypoints=waypoints,
            now=10.1,
            lidar_tracker=nav.tracker,
            shelf_verifier=verifier,
            path_planner=nav.planner,
            lidar_mapper=mapper,
            nav_controller=nav,
            reset_cancel_fn=lambda: None,
        )
        self.assertIsNone(ev2)
        self.assertEqual(nav.reset_target.call_count, 1)

        # Tick 3: Advance to waypoint 1 -> reset_target called ONCE more (total=2)
        wp_idx, last_ord, last_wp, _, _, _, ev3 = main.handle_order_and_waypoint_transition(
            current_order_id="ORD_0110",
            last_processed_order=last_ord,
            current_waypoint_index=1,
            last_wp_idx=last_wp,
            waypoints=waypoints,
            now=20.0,
            lidar_tracker=nav.tracker,
            shelf_verifier=verifier,
            path_planner=nav.planner,
            lidar_mapper=mapper,
            nav_controller=nav,
            reset_cancel_fn=lambda: None,
        )
        self.assertEqual(ev3, "NEXT_WAYPOINT")
        self.assertEqual(last_wp, 1)
        self.assertEqual(nav.reset_target.call_count, 2)

    # 14. Wrong or unrelated ACK cannot authorize movement
    def test_14_wrong_or_unrelated_ack_cannot_authorize_movement(self):
        self.assertTrue(validate_command_ack("MOVE_FORWARD", "ACK: EXECUTING_MOVE_FORWARD"))
        self.assertTrue(validate_command_ack("TURN_LEFT", "ACK: EXECUTING_TURN_LEFT"))
        for bad_ack in (
            None,
            "",
            "ACK:STOP",
            "ACK: EXECUTING_TURN_LEFT",
            "ACK: LEFT_MOTOR_TEST_COMPLETED",
            "ACK:EMERGENCY_STOP_ACTIVE",
            "ACK:SENSOR_STATUS,F:1,B:1,L:1,R:1",
            "ACK:TELEMETRY_RATE:10.0_HZ",
            "ERROR:FRONT_OBSTACLE_TOO_CLOSE",
        ):
            self.assertFalse(
                validate_command_ack("MOVE_FORWARD", bad_ack),
                f"Unrelated ACK {bad_ack!r} must not validate MOVE_FORWARD",
            )

        # Verify update_odometry refuses pose update when wrong ACK arrives for MOVE_FORWARD
        nav = _make_controller()
        room_pts = generate_synthetic_room(4.0, 4.0, 50)
        s0 = cartesian_to_rplidar_format(room_pts)
        s1 = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.12, 0.0, 0.0))
        nav.update_odometry(s0, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1, scan_sequence=1)
        d, moving, pose = nav.update_odometry(
            s1, cmd="MOVE_FORWARD", ack="ACK: LEFT_MOTOR_TEST_COMPLETED", dt=0.1, scan_sequence=2
        )
        self.assertEqual(d, 0.0)
        self.assertFalse(moving)
        self.assertEqual(pose["x"], 0.0)
        self.assertEqual(nav.command_in_progress, "STOP")

    # 15. Failed scan matching cannot fabricate turn rotation
    def test_15_failed_scan_matching_cannot_fabricate_turn_rotation(self):
        tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
        # Case A: Symmetric circular scan (theta-degenerate)
        ring = [(15, float(a), 2500.0) for a in range(0, 360, 5)]
        tracker.update_from_scan(ring, commanded_action="TURN_LEFT", dt=0.1, is_executing=True, scan_sequence=1)
        d_a, m_a, p_a = tracker.update_from_scan(ring, commanded_action="TURN_LEFT", dt=0.2, is_executing=True, scan_sequence=2)
        self.assertEqual(p_a["theta"], 0.0)
        self.assertFalse(m_a)

        # Case B: Sparse failed scan match (< 15 pts)
        sparse = [(15, float(a), 2500.0) for a in range(0, 360, 45)]
        tracker.reset(0.0, 0.0, 0.0)
        tracker.update_from_scan(sparse, commanded_action="TURN_RIGHT", dt=0.1, is_executing=True, scan_sequence=3)
        d_b, m_b, p_b = tracker.update_from_scan(sparse, commanded_action="TURN_RIGHT", dt=0.2, is_executing=True, scan_sequence=4)
        self.assertEqual(p_b["theta"], 0.0)
        self.assertFalse(m_b)

    # 16. Zero-progress stall watchdog stops mission & ignores duplicate scans / noise
    def test_16_zero_progress_stall_watchdog_stops_mission_and_ignores_jitter(self):
        nav = _make_controller(stall_timeout_s=1.0, stall_min_progress_m=0.03)
        nav.reset_target(2.0, 0.0, now=10.0)
        us = _healthy_us(100.0)
        room = make_room_scan(cart_x=0.0, cart_y=0.0)

        # Feed duplicate scans & tiny +/-0.002 m jitter over 1.2 s -> MUST trigger STALL_FAULT!
        last_act = None
        for step in range(13):
            t = 10.0 + step * 0.1
            # Alternate tiny sub-threshold jitter around (0.0, 0.0)
            nav.tracker.x = 0.002 if (step % 2 == 0) else -0.002
            cmd, act, diag = nav.compute_step(
                scan=room, us_data=us, target_x=2.0, target_y=0.0, now=t, scan_sequence=1  # duplicate seq!
            )
            last_act = act
            if act == "STALL_FAULT":
                self.assertEqual(cmd, "STOP")
                self.assertTrue(diag["mission_aborted"])
                break
        self.assertEqual(last_act, "STALL_FAULT")

        # Verify genuine progress (>= 0.03m on new scan) resets watchdog and does NOT fault
        nav2 = _make_controller(stall_timeout_s=1.0, stall_min_progress_m=0.03)
        nav2.reset_target(2.0, 0.0, now=20.0)
        for step in range(15):
            t = 20.0 + step * 0.1
            x_true = step * 0.02  # 0.20 m/s genuine progress
            nav2.tracker.x = x_true
            nav2.tracker.last_update_was_duplicate = False
            s = make_room_scan(cart_x=x_true, cart_y=0.0)
            cmd, act, _ = nav2.compute_step(
                scan=s, us_data=us, target_x=2.0, target_y=0.0, now=t, scan_sequence=step + 1
            )
            self.assertNotEqual(act, "STALL_FAULT")
            self.assertEqual(cmd, "MOVE_FORWARD")

    # 17. Emergency stop overrides every state
    def test_17_emergency_stop_overrides_every_state(self):
        room = make_room_scan()
        us_ok = _healthy_us(100.0)
        us_no_echo = _healthy_us(250.0)

        for setup_name, mutator, us in [
            ("driving", lambda n: None, us_ok),
            ("localization_uncertainty", lambda n: setattr(n.tracker, "has_longitudinal_uncertainty", True), us_ok),
            ("mission_aborted_stall", lambda n: (setattr(n, "mission_aborted", True), setattr(n, "mission_abort_action", "STALL_FAULT")), us_ok),
            ("no_echo_blocked", lambda n: None, us_no_echo),
            ("arrival_reached", lambda n: setattr(n, "arrival_reached", True), us_ok),
        ]:
            with self.subTest(state=setup_name):
                nav = _make_controller()
                nav.reset_target(1.8, 0.0, now=10.0)
                mutator(nav)
                cmd, act, _ = nav.compute_step(
                    scan=room, us_data=us, target_x=1.8, target_y=0.0, is_emergency_stop=True, now=10.1
                )
                self.assertEqual(cmd, "EMERGENCY_STOP")
                self.assertEqual(act, "EMERGENCY_STOP")

    # 18. Front ultrasonic obstacle does NOT create an endless rejected-turn loop
    def test_18_front_ultrasonic_obstacle_no_rejected_turn_loop_and_bounded_fault(self):
        nav = _make_controller(max_obstacle_block_duration_s=2.0)
        nav.reset_target(1.8, 0.0, now=10.0)
        room = make_room_scan(cart_x=0.0, cart_y=0.0)
        us_blocked = {"F": 15.0, "B": 100.0, "L": 100.0, "R": 100.0, "is_fresh": True, "age_s": 0.05}

        cmds = []
        acts = []
        for step in range(12):
            cmd, act, diag = nav.compute_step(
                scan=room, us_data=us_blocked, target_x=1.8, target_y=0.0, now=10.0 + step * 0.25, scan_sequence=step + 1
            )
            cmds.append(cmd)
            acts.append(act)

        # Must NEVER emit TURN_LEFT or TURN_RIGHT while front ultrasonic <= 20 cm
        self.assertTrue(all(c == "STOP" for c in cmds), f"Unexpected non-STOP command during US block: {cmds}")
        self.assertIn("OBSTACLE_BLOCKED", acts)
        self.assertEqual(acts[-1], "OBSTACLE_BLOCKED_FAULT")
        self.assertTrue(nav.mission_aborted)

        # Separate test: clearing ultrasonic before timeout resumes cleanly
        nav2 = _make_controller(max_obstacle_block_duration_s=5.0)
        nav2.reset_target(1.8, 0.0, now=10.0)
        c1, a1, _ = nav2.compute_step(scan=room, us_data=us_blocked, target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1)
        self.assertEqual(c1, "STOP")
        self.assertEqual(a1, "OBSTACLE_BLOCKED")
        c2, a2, _ = nav2.compute_step(scan=room, us_data=_healthy_us(100.0), target_x=1.8, target_y=0.0, now=10.5, scan_sequence=2)
        self.assertEqual(c2, "MOVE_FORWARD")
        self.assertEqual(a2, "DRIVING_FORWARD")

    # 19. LiDAR startup resynchronization rejects partial scans & never masks get_health() errors
    def test_19_lidar_startup_resync_rejects_partial_scans_and_preserves_health_errors(self):
        # Part A: _iter_synchronized_scans discards pre-sync AND rejects incomplete partial revolution
        pre_sync = [(False, 15, float(a), 2000.0) for a in range(100, 180, 5)]  # 16 pre-sync pts
        partial_rev = [(i == 0, 15, float(i * 3), 2000.0) for i in range(15)]   # 15 pts (<36, span=42 deg)
        complete_rev = [(i == 0, 15, float(i * 5), 2500.0) for i in range(72)]  # 72 pts (360 deg complete)
        closing_marker = [(True, 15, 0.0, 2500.0)]

        class _FakeMeasuresLidar:
            def __init__(self):
                self.motor_running = False
                self.stop_calls = 0
                self.start_motor_calls = 0

            def stop(self):
                self.stop_calls += 1

            def start_motor(self):
                self.start_motor_calls += 1
                self.motor_running = True

            def iter_measures(self, scan_type="normal", max_buf_meas=6000):
                for m in pre_sync + partial_rev + complete_rev + closing_marker:
                    yield m

        det = ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0)
        det.lidar = _FakeMeasuresLidar()
        det.is_running = True
        yielded = list(det._iter_synchronized_scans())

        self.assertEqual(det.pre_sync_discarded_count, len(pre_sync))
        self.assertEqual(det.incomplete_revolutions_rejected, 1)
        self.assertEqual(len(yielded), 1)
        self.assertEqual(len(yielded[0]), 72)

        # Part B: _safe_get_health must NOT silently fabricate ('Good', 0) on Descriptor length mismatch
        class _FailingLidar:
            _serial = None

            def get_health(self):
                raise RPLidarException("Descriptor length mismatch")

        with unittest.mock.patch(
            "navigation.obstacle_detector._orig_rplidar_get_health",
            side_effect=RPLidarException("Descriptor length mismatch"),
        ):
            with self.assertRaises(RPLidarException):
                _safe_get_health(_FailingLidar())

    # 20. Driver cleanup handles exceptions & reports unconfirmed motor stop honestly
    def test_20_driver_cleanup_handles_exceptions_and_reports_unconfirmed_motor_stop(self):
        # Case A: stop() and stop_motor() fail, A1 setDTR(True) fallback succeeds, disconnect succeeds
        class _FallbackSerial:
            def __init__(self):
                self.dtr_vals = []

            def setDTR(self, val):
                self.dtr_vals.append(val)

        class _FaultyLidarA:
            def __init__(self):
                self._serial = _FallbackSerial()
                self.disconnected = False

            def stop(self):
                raise RuntimeError("stop failed")

            def stop_motor(self):
                raise RuntimeError("a2 pwm failed")

            def disconnect(self):
                self.disconnected = True

        det_a = ObstacleDetector(port=None)
        det_a.lidar = _FaultyLidarA()
        status_a = det_a.stop()
        self.assertFalse(status_a["scan_stop_ok"])
        self.assertFalse(status_a["motor_stop_ok"])
        self.assertTrue(status_a["a1_dtr_fallback_attempted"])
        self.assertTrue(status_a["a1_dtr_fallback_ok"])
        self.assertTrue(status_a["motor_stop_command_completed"])
        self.assertFalse(status_a["motor_stop_unconfirmed"])
        self.assertTrue(status_a["disconnect_ok"])
        self.assertEqual(det_a.lidar._serial.dtr_vals, [True])

        # Case B: Both stop_motor() and A1 setDTR(True) fail -> motor_stop_unconfirmed=True
        class _BrokenSerial:
            def setDTR(self, val):
                raise OSError("usb disconnected")

        class _FaultyLidarB:
            def __init__(self):
                self._serial = _BrokenSerial()
                self.disconnected = False

            def stop(self):
                pass

            def stop_motor(self):
                raise OSError("usb disconnected")

            def disconnect(self):
                self.disconnected = True

        det_b = ObstacleDetector(port=None)
        det_b.lidar = _FaultyLidarB()
        status_b = det_b.stop()
        self.assertTrue(status_b["motor_stop_unconfirmed"])
        self.assertFalse(status_b["motor_stop_command_completed"])
        self.assertEqual(status_b["motor_stop_state"], "unconfirmed")
        self.assertTrue(status_b["disconnect_ok"])

    # 21. ScanMatcher2D final degeneracy does NOT latch from early unconverged iteration
    def test_21_scan_matcher_does_not_latch_early_iteration_degeneracy(self):
        matcher = ScanMatcher2D()
        room_pts = generate_synthetic_room(width=4.0, length=4.0, points_per_wall=50)
        ref = cartesian_to_rplidar_format(room_pts)
        cur = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.10, 0.0, 0.0))
        # Large inaccurate initial guess exercises early-iteration alignment before convergence
        res = matcher.match(cur, ref, initial_guess=(-0.20, 0.15, 10.0))
        self.assertTrue(res.valid)
        self.assertFalse(res.is_degenerate)
        self.assertIsNone(res.degeneracy_axis)

    # 22. Phase 8 Diagnostic formatting reports full root-cause state (never only Action: [STOP])
    def test_22_diagnostic_formatter_reports_complete_cycle_state(self):
        nav = _make_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        nav.tracker.has_longitudinal_uncertainty = True
        cmd, act, diag = nav.compute_step(
            scan=make_room_scan(),
            us_data=_healthy_us(100.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=7,
            scan_age_s=0.08,
        )
        msg = main.format_navigation_diagnostics(
            wp_index=0,
            total_waypoints=1,
            shelf_id="SHELF_A",
            confirmed=False,
            eff_target_x=1.8,
            eff_target_y=0.0,
            cmd=cmd,
            current_action=act,
            ack="ACK:STOP",
            diag=diag,
            scan_pts=160,
        )
        for token in (
            "State=LOCALIZATION_UNCERTAINTY",
            "Cmd=STOP",
            "Ack=ACK:STOP",
            "seq=7",
            "age=0.08s",
            "health=HEALTHY",
            "F:VALID",
            "Loc=UNCERTAIN",
            "Stall=",
        ):
            self.assertIn(token, msg)


if __name__ == "__main__":
    unittest.main()
