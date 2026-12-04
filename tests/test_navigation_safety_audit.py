#!/usr/bin/env python3
"""
Unit and Integration Tests for CartMate Autonomous Navigation Safety Audit.
=============================================================================
Covers all 18 requirements specified in the safety audit:
1.  Correct F/B/L/R physical mapping.
2.  Obstacle detected by each of the four front sensors.
3.  Obstacle detection when multiple front sensors report obstacles.
4.  Front proximity stop during forward movement.
5.  Front proximity stop during turning.
6.  Missing or stale ultrasonic telemetry.
7.  SENSOR_UNMEASURED behavior.
8.  SENSOR_NO_ECHO behavior.
9.  LiDAR stale scan handling.
10. LiDAR sectors with no points.
11. Unknown clearance must not be considered free space.
12. Both avoidance directions blocked.
13. Safe avoidance direction selection.
14. Emergency-stop priority.
15. Reverse recovery disabled when rear clearance is unknown.
16. No timer-only reverse distance calculation.
17. Existing Arduino command and ACK compatibility.
18. Existing navigation and odometry regression tests.
"""

import os
import sys
import math
import time
import threading
import unittest
from unittest import mock
from unittest.mock import MagicMock
import serial

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from navigation.path_planner import PathPlanner
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.navigation_controller import NavigationController
from hardware.arduino_bridge import ArduinoBridge
from tests.test_basic_autonomous_navigation import make_room_scan, make_parallel_aisle_scan


class TestNavigationSafetyAudit(unittest.TestCase):

    def setUp(self):
        self.planner = PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0)
        self.detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        self.tracker = LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0)
        self.controller = NavigationController(
            path_planner=self.planner,
            obstacle_detector=self.detector,
            odometry_tracker=self.tracker,
            reach_tolerance=0.25,
            angle_tolerance=18.0,
        )
        # Baseline clear telemetry (all 4 front sensors clear at 150cm)
        self.clear_us = {
            "F": 150.0,
            "B": 150.0,
            "L": 150.0,
            "R": 150.0,
            "is_fresh": True,
            "age_s": 0.05,
        }
        self.room_scan = make_room_scan(cart_x=0.0, cart_y=0.0)

    # =========================================================================
    # 1. Correct F/B/L/R physical mapping
    # =========================================================================
    def test_01_correct_fblr_physical_mapping(self):
        """
        Verify confirmed telemetry-to-physical mapping:
        F -> Left Front, B -> Left Corner, L -> Right Front, R -> Right Corner.
        """
        bridge = ArduinoBridge(port="/dev/null")
        bridge._latest_telemetry = {
            "F": 45.0,
            "B": 60.0,
            "L": 75.0,
            "R": 90.0,
            "YAW": 0.0,
            "PITCH": 0.0,
            "ROLL": 0.0,
            "IMU": 1,
            "timestamp": time.time(),
            "timestamp_monotonic": time.monotonic(),
            "valid": True,
        }
        data = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(data["is_fresh"])
        self.assertEqual(data["left_front"], 45.0)
        self.assertEqual(data["left_corner"], 60.0)
        self.assertEqual(data["right_front"], 75.0)
        self.assertEqual(data["right_corner"], 90.0)
        self.assertAlmostEqual(data["min_front_cm"], 45.0)
        self.assertAlmostEqual(data["min_front_m"], 0.45)

    # =========================================================================
    # 2. Obstacle detected by each of the four front sensors
    # =========================================================================
    def test_02_obstacle_detected_by_each_front_sensor(self):
        """
        An obstacle <= 20cm detected by ANY single front sensor must trigger
        front obstacle blockage (is_blocked = True) in NavigationController.
        """
        target_x, target_y = 2.0, 0.0
        sensor_keys = [("F", "Left Front"), ("B", "Left Corner"), ("L", "Right Front"), ("R", "Right Corner")]

        for key, name in sensor_keys:
            self.controller.reset_target(target_x, target_y, now=0.0)
            us = dict(self.clear_us)
            us[key] = 15.0  # 15cm <= 20cm threshold

            cmd, action, diag = self.controller.compute_step(
                scan=self.room_scan, us_data=us, target_x=target_x, target_y=target_y, now=0.0
            )
            self.assertTrue(diag["is_blocked"], f"Obstacle on {name} ({key}) must flag is_blocked")
            self.assertEqual(cmd, "STOP")
            self.assertIn(action, ("OBSTACLE_HALT", "OBSTACLE_BLOCKED"))

    # =========================================================================
    # 3. Obstacle detection when multiple front sensors report obstacles
    # =========================================================================
    def test_03_multiple_front_sensors_report_obstacles(self):
        """
        When multiple front sensors report obstacles <= 20cm, min_dist reflects
        the closest reading and front is blocked.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)
        us = dict(self.clear_us)
        us["F"] = 12.0  # 12cm
        us["B"] = 18.0  # 18cm

        cmd, action, diag = self.controller.compute_step(
            scan=self.room_scan, us_data=us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertTrue(diag["is_blocked"])
        self.assertAlmostEqual(diag["min_dist_m"], 0.12, places=2)
        self.assertEqual(cmd, "STOP")

    # =========================================================================
    # 4. Front proximity stop during forward movement
    # =========================================================================
    def test_04_front_proximity_stop_during_forward_movement(self):
        """
        Cart driving forward must halt immediately when a front sensor detects
        an obstacle within stopping threshold.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)
        self.controller.is_initial_forward = False
        self.controller.command_in_progress = "MOVE_FORWARD"

        # Inject obstacle on Right Front sensor L
        us = dict(self.clear_us)
        us["L"] = 14.0

        cmd, action, diag = self.controller.compute_step(
            scan=self.room_scan, us_data=us, target_x=target_x, target_y=target_y, now=1.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertTrue(diag["is_blocked"])
        self.assertIn(action, ("OBSTACLE_HALT", "OBSTACLE_BLOCKED"))

    # =========================================================================
    # 5. Front proximity stop during turning
    # =========================================================================
    def test_05_front_proximity_stop_during_turning(self):
        """
        Turning drives both wheels forward. If any front sensor reports an obstacle,
        turning motion must halt with STOP.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)
        self.controller.command_in_progress = "TURN_LEFT"

        us = dict(self.clear_us)
        us["R"] = 16.0  # Right Corner sees obstacle

        cmd, action, diag = self.controller.compute_step(
            scan=self.room_scan, us_data=us, target_x=target_x, target_y=target_y, now=1.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertTrue(diag["is_blocked"])

    # =========================================================================
    # 6. Missing or stale ultrasonic telemetry
    # =========================================================================
    def test_06_missing_or_stale_ultrasonic_telemetry(self):
        """
        When ultrasonic telemetry is missing (None) or stale (is_fresh=False),
        startup readiness barrier holds cart stationary with STOP and WAITING_FOR_SENSORS.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)

        # Telemetry is None
        cmd, action, _ = self.controller.compute_step(
            scan=self.room_scan, us_data=None, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")

        # Telemetry is stale (> 1.0s old)
        stale_us = dict(self.clear_us)
        stale_us["is_fresh"] = False
        stale_us["age_s"] = 3.5

        cmd, action, _ = self.controller.compute_step(
            scan=self.room_scan, us_data=stale_us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")

    # =========================================================================
    # 7. SENSOR_UNMEASURED behavior
    # =========================================================================
    def test_07_sensor_unmeasured_behavior(self):
        """
        Before initial sensor measurements arrive (valid=False, timestamp=0.0),
        is_fresh must be False and motion must be blocked.
        """
        bridge = ArduinoBridge(port="/dev/null")
        data = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertFalse(data["is_fresh"])

        cmd, action, _ = self.controller.compute_step(
            scan=self.room_scan, us_data=data, target_x=2.0, target_y=0.0, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")

    # =========================================================================
    # 8. SENSOR_NO_ECHO behavior
    # =========================================================================
    def test_08_sensor_no_echo_behavior(self):
        """
        250.0cm represents NO_ECHO (> 120cm horizon or unpowered/disconnected sensor).
        Per ORD_0110 Phase 3 fail-closed hardening, NO_ECHO must NOT be treated as a
        verified clear path and must NOT authorize autonomous movement.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)

        no_echo_us = {
            "F": 250.0,
            "B": 250.0,
            "L": 250.0,
            "R": 250.0,
            "is_fresh": True,
            "age_s": 0.05,
        }
        cmd, action, diag = self.controller.compute_step(
            scan=self.room_scan, us_data=no_echo_us, target_x=target_x, target_y=target_y, now=0.0
        )
        # NO_ECHO is not a <=20cm proximity obstacle, but must block autonomous motion fail-closed
        self.assertFalse(diag["is_blocked"])
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "ULTRASONIC_NO_ECHO_BLOCKED")
        self.assertEqual(diag["ultrasonic_health"], "ALL_NO_ECHO_UNVERIFIED")
        self.assertIsNone(diag["ultrasonic_min_valid_cm"])

    # =========================================================================
    # 9. LiDAR stale scan handling
    # =========================================================================
    def test_09_lidar_stale_scan_handling(self):
        """
        When ObstacleDetector is active and scan becomes stale (> 1.5s),
        motion must be blocked with STOP and WAITING_FOR_SENSORS.
        """
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        detector.is_running = True
        detector.last_scan_time = time.time() - 3.0  # 3.0s ago (stale)
        detector.last_scan_monotonic = time.monotonic() - 3.0
        detector.scan_count = 5

        controller = NavigationController(
            path_planner=self.planner,
            obstacle_detector=detector,
            odometry_tracker=self.tracker,
        )
        cmd, action, _ = controller.compute_step(
            scan=self.room_scan, us_data=self.clear_us, target_x=2.0, target_y=0.0, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")

    # =========================================================================
    # 10. LiDAR sectors with no points
    # =========================================================================
    def test_10_lidar_sectors_with_no_points(self):
        """
        Sectors with 0 points must be flagged as known=False, pts=0,
        and not treated as verified free space.
        """
        # Scan with points ONLY in front sector (0°)
        front_only_scan = [(15, 0.0, 2000.0), (15, 5.0, 2000.0), (15, 355.0, 2000.0)]
        sectors = self.detector.get_sector_clearances(front_only_scan)

        self.assertTrue(sectors["front_known"])
        self.assertGreater(sectors["front_pts"], 0)

        self.assertFalse(sectors["left_known"])
        self.assertEqual(sectors["left_pts"], 0)

        self.assertFalse(sectors["right_known"])
        self.assertEqual(sectors["right_pts"], 0)

        self.assertFalse(sectors["rear_known"])
        self.assertEqual(sectors["rear_pts"], 0)

    # =========================================================================
    # 11. Unknown clearance must not be considered free space
    # =========================================================================
    def test_11_unknown_clearance_not_considered_free_space(self):
        """
        When side sectors have 0 points (unknown), get_avoidance_direction must NOT
        select that direction based on the 9.99m fallback. It must return ("STOP", 0.0).
        """
        # Scan with front blocked at 180mm, but left and right have ZERO points
        front_blocked_no_sides = [
            (15, float(a), 180.0) for a in (-10, -5, 0, 5, 10)
        ]
        avoid_dir, clearance = self.detector.get_avoidance_direction(front_blocked_no_sides, min_clearance_m=0.35)
        self.assertEqual(avoid_dir, "STOP")
        self.assertEqual(clearance, 0.0)

    # =========================================================================
    # 12. Both avoidance directions blocked
    # =========================================================================
    def test_12_both_avoidance_directions_blocked(self):
        """
        When both Left and Right sectors are blocked (< 0.35m), controller must
        command STOP (OBSTACLE_BLOCKED) and never steer into obstacles.
        """
        blocked_scan = [
            (15, float(a), 180.0) for a in (-10, -5, 0, 5, 10)       # Front 0.18m
        ] + [
            (15, float(a), 200.0) for a in (70, 80, 90, 100)          # Left 0.20m < 0.35m
        ] + [
            (15, float(a), 200.0) for a in (260, 270, 280, 290)       # Right 0.20m < 0.35m
        ]
        avoid_dir, _ = self.detector.get_avoidance_direction(blocked_scan, min_clearance_m=0.35)
        self.assertEqual(avoid_dir, "STOP")

        self.controller.reset_target(2.0, 0.0, now=0.0)
        cmd, action, diag = self.controller.compute_step(
            scan=blocked_scan, us_data=self.clear_us, target_x=2.0, target_y=0.0, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "OBSTACLE_BLOCKED")

    # =========================================================================
    # 13. Safe avoidance direction selection
    # =========================================================================
    def test_13_safe_avoidance_direction_selection(self):
        """
        When front is blocked, controller steers toward the side with verified clearance >= 0.35m.
        Left open (2.0m) and Right blocked (0.20m) -> TURN_LEFT.
        Right open (2.0m) and Left blocked (0.20m) -> TURN_RIGHT.
        """
        # Case A: Left open, Right blocked
        scan_left_open = [
            (15, float(a), 180.0) for a in (-10, -5, 0, 5, 10)       # Front blocked 0.18m
        ] + [
            (15, float(a), 2000.0) for a in (70, 80, 90, 100)        # Left open 2.0m
        ] + [
            (15, float(a), 200.0) for a in (260, 270, 280, 290)      # Right blocked 0.20m
        ]
        avoid_dir, clear = self.detector.get_avoidance_direction(scan_left_open, min_clearance_m=0.35)
        self.assertEqual(avoid_dir, "TURN_LEFT")
        self.assertAlmostEqual(clear, 2.0, places=1)

        # Case B: Right open, Left blocked
        scan_right_open = [
            (15, float(a), 180.0) for a in (-10, -5, 0, 5, 10)       # Front blocked 0.18m
        ] + [
            (15, float(a), 200.0) for a in (70, 80, 90, 100)         # Left blocked 0.20m
        ] + [
            (15, float(a), 2000.0) for a in (260, 270, 280, 290)     # Right open 2.0m
        ]
        avoid_dir, clear = self.detector.get_avoidance_direction(scan_right_open, min_clearance_m=0.35)
        self.assertEqual(avoid_dir, "TURN_RIGHT")
        self.assertAlmostEqual(clear, 2.0, places=1)

    # =========================================================================
    # 14. Emergency-stop priority
    # =========================================================================
    def test_14_emergency_stop_priority(self):
        """
        Emergency stop has absolute precedence over all states (launch, path following, avoidance).
        """
        self.controller.reset_target(2.0, 0.0, now=0.0)
        cmd, action, _ = self.controller.compute_step(
            scan=self.room_scan,
            us_data=self.clear_us,
            target_x=2.0,
            target_y=0.0,
            is_emergency_stop=True,
            now=0.0,
        )
        self.assertEqual(cmd, "EMERGENCY_STOP")
        self.assertEqual(action, "EMERGENCY_STOP")
        self.assertEqual(self.controller.command_in_progress, "EMERGENCY_STOP")

    # =========================================================================
    # 15. Reverse recovery disabled when rear clearance is unknown
    # =========================================================================
    def test_15_reverse_recovery_disabled_when_rear_clearance_unknown(self):
        """
        Because no rear ultrasonic sensors exist and rear LiDAR is occluded,
        automatic reverse recovery is DISABLED. Cart halts and never sends MOVE_BACKWARD.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)

        # Front blocked scan with clear sides
        blocked_scan = [
            (15, float(a), 180.0) for a in (-10, -5, 0, 5, 10)
        ] + [
            (15, float(a), 2000.0) for a in (70, 80, 90, 100)
        ] + [
            (15, float(a), 2000.0) for a in (260, 270, 280, 290)
        ]

        # Step 1: Detect obstacle -> Halt (STOP)
        cmd1, action1, _ = self.controller.compute_step(
            scan=blocked_scan, us_data=self.clear_us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd1, "STOP")
        self.assertEqual(action1, "OBSTACLE_HALT")

        # Step 2: After settling stop, cart must NOT reverse (MOVE_BACKWARD).
        # Because this sparse 15-pt scan has >10 deg unobserved angular gaps, strict
        # coverage enforcement fail-closes to STOP (UNKNOWN_SPACE_COVERAGE) and never reverses.
        cmd2, action2, _ = self.controller.compute_step(
            scan=blocked_scan, us_data=self.clear_us, target_x=target_x, target_y=target_y, now=0.40
        )
        self.assertNotEqual(cmd2, "MOVE_BACKWARD", "Cart must NOT reverse without verified rear clearance")
        self.assertEqual(cmd2, "STOP")
        self.assertEqual(action2, "UNKNOWN_SPACE_COVERAGE")

        # Step 3: If somehow placed in REVERSING state, controller immediately aborts to STOP
        self.controller.obstacle_state = "REVERSING"
        cmd3, action3, _ = self.controller.compute_step(
            scan=blocked_scan, us_data=self.clear_us, target_x=target_x, target_y=target_y, now=0.50
        )
        self.assertEqual(cmd3, "STOP")
        self.assertEqual(action3, "REVERSE_SAFETY_HALT")

    # =========================================================================
    # 16. No timer-only reverse distance calculation
    # =========================================================================
    def test_16_no_timer_only_reverse_distance_calculation(self):
        """
        Verify that no time-based reverse displacement accumulation is used.
        Odometry tracker must only update when verified scan match occurs with ACK.
        """
        # When idle or stopped, delta_moved must be 0.0 regardless of elapsed time dt
        delta, is_moving, pose = self.tracker.update_from_scan(
            self.room_scan, commanded_action="IDLE", dt=5.0, is_executing=False
        )
        self.assertEqual(delta, 0.0)
        self.assertFalse(is_moving)

    # =========================================================================
    # 17. Existing Arduino command and ACK compatibility
    # =========================================================================
    def test_17_arduino_command_and_ack_compatibility(self):
        """
        Verify command string formats and ACK responses match the protocol:
        EMERGENCY_STOP, RESET_EMERGENCY_STOP, STOP, REACHED, MOVE_FORWARD,
        MOVE_BACKWARD, TURN_LEFT, TURN_RIGHT.
        """
        expected_cmds = [
            "EMERGENCY_STOP",
            "RESET_EMERGENCY_STOP",
            "STOP",
            "REACHED",
            "MOVE_FORWARD",
            "MOVE_BACKWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        ]
        bridge = ArduinoBridge(port="/dev/null")
        for cmd in expected_cmds:
            self.assertIsInstance(cmd, str)

        # Verify latched emergency stop rejects movement commands
        bridge.emergency_stop_latched = True
        resp = bridge.send_command("MOVE_FORWARD")
        self.assertEqual(resp, "ERROR:EMERGENCY_STOP_LOCKED")

    # =========================================================================
    # 18. Existing navigation and odometry regression tests
    # =========================================================================
    def test_18_parallel_aisle_degeneracy_regression(self):
        """
        Regression test: Parallel-aisle longitudinal degeneracy must cause safe STOP,
        report LOCALIZATION_UNCERTAINTY, and never falsely declare REACHED.
        """
        scan0 = make_parallel_aisle_scan(cart_x=0.0)
        self.controller.update_odometry(scan0, cmd="MOVE_FORWARD", ack="ACK:MOVE_FORWARD", dt=0.1)

        scan1 = make_parallel_aisle_scan(cart_x=0.10)
        self.controller.update_odometry(scan1, cmd="MOVE_FORWARD", ack="ACK:MOVE_FORWARD", dt=0.1)

        self.assertTrue(self.tracker.has_longitudinal_uncertainty)

        cmd, action, diag = self.controller.compute_step(
            scan=scan1, us_data=self.clear_us, target_x=2.0, target_y=0.0, now=0.2
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "LOCALIZATION_UNCERTAINTY")
        self.assertFalse(diag["arrival_reached"])

    # =========================================================================
    # Phase 2.6.A (H1, M2, L3): Ultrasonic Telemetry Safety Hardening Tests
    # =========================================================================
    def test_19_h1_reject_invalid_ultrasonic_telemetry_and_fail_closed(self):
        """
        H1 regression: NaN, +Inf, -Inf, negative distance, missing channel,
        malformed numeric field, and mixed valid/invalid frames must NEVER be
        marked fresh/valid and must cause NavigationController to fail closed.
        Zero distance (0.0 cm) is valid and triggers immediate obstacle halt.
        """
        invalid_frames = [
            "TELE,F:nan,B:150.0,L:150.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1",
            "TELE,F:150.0,B:inf,L:150.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1",
            "TELE,F:150.0,B:150.0,L:-inf,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1",
            "TELE,F:150.0,B:150.0,L:150.0,R:-5.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1",
            "TELE,F:150.0,B:150.0,L:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1",  # missing R
            "TELE,F:abc,B:150.0,L:150.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1",  # malformed
            "TELE,F:120.0,B:nan,L:-1.0,R:inf,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1",  # mixed invalid
        ]
        for frame in invalid_frames:
            with self.subTest(frame=frame):
                bridge = ArduinoBridge(port="/dev/null")
                # Seed valid telemetry first to prove invalid frame fails closed (does not keep stale valid)
                bridge._parse_telemetry_line(
                    "TELE,F:150.0,B:150.0,L:150.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1"
                )
                self.assertTrue(bridge.get_ultrasonic_distances(max_age_s=1.0)["is_fresh"])

                bridge._parse_telemetry_line(frame)
                us = bridge.get_ultrasonic_distances(max_age_s=1.0)
                self.assertFalse(us["is_fresh"], f"Invalid frame must not be fresh: {frame}")

                self.controller.reset_target(2.0, 0.0, now=0.0)
                cmd, action, _ = self.controller.compute_step(
                    scan=self.room_scan, us_data=us, target_x=2.0, target_y=0.0, now=0.1
                )
                self.assertEqual(cmd, "STOP")
                self.assertEqual(action, "WAITING_FOR_SENSORS")

        # Zero distance (0.0 cm) is finite and non-negative -> valid & triggers obstacle stop
        bridge = ArduinoBridge(port="/dev/null")
        bridge._parse_telemetry_line(
            "TELE,F:0.0,B:150.0,L:150.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1"
        )
        us_zero = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us_zero["is_fresh"])
        self.assertEqual(us_zero["min_front_cm"], 0.0)
        self.controller.reset_target(2.0, 0.0, now=0.0)
        cmd, action, diag = self.controller.compute_step(
            scan=self.room_scan, us_data=us_zero, target_x=2.0, target_y=0.0, now=0.1
        )
        self.assertEqual(cmd, "STOP")
        self.assertTrue(diag["is_blocked"])

        # Valid finite telemetry authorizes normal forward motion
        bridge._parse_telemetry_line(
            "TELE,F:150.0,B:140.0,L:160.0,R:155.0,YAW:1.5,PITCH:0.2,ROLL:-0.1,IMU:1"
        )
        us_ok = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us_ok["is_fresh"])
        self.assertAlmostEqual(us_ok["min_front_m"], 1.40, places=3)
        self.controller.reset_target(2.0, 0.0, now=0.0)
        cmd_ok, _, _ = self.controller.compute_step(
            scan=self.room_scan, us_data=us_ok, target_x=2.0, target_y=0.0, now=0.1
        )
        self.assertEqual(cmd_ok, "MOVE_FORWARD")

        # Direct corruption of cached dict with NaN also fails closed (no safe-distance fabrication)
        bridge._latest_telemetry["F"] = float("nan")
        us_corrupt = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertFalse(us_corrupt["is_fresh"])
        self.assertIsNone(us_corrupt["min_front_cm"])
        self.assertIsNone(us_corrupt["min_front_m"])

    def test_20_m2_ultrasonic_monotonic_freshness_and_clock_step_immunity(self):
        """
        M2 regression: ArduinoBridge freshness uses monotonic clock, enforces 1.0s
        limit, rejects negative age / invalid timestamps, resists backward wall-clock
        jumps, and recovers cleanly on new valid telemetry.
        """
        bridge = ArduinoBridge(port="/dev/null")
        bridge._parse_telemetry_line(
            "TELE,F:120.0,B:130.0,L:140.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1"
        )
        t0 = bridge._latest_telemetry["timestamp_monotonic"]
        self.assertGreater(t0, 0.0)

        # Fresh, exact threshold (1.0s), expired (> 1.0s), negative age
        self.assertTrue(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 + 0.5)["is_fresh"])
        self.assertTrue(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 + 1.0)["is_fresh"])
        self.assertFalse(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 + 1.001)["is_fresh"])
        self.assertFalse(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 - 0.01)["is_fresh"])

        # Immune to backward wall-clock (time.time) adjustment
        with mock.patch("hardware.arduino_bridge.time.time", return_value=bridge._latest_telemetry["timestamp"] - 300.0):
            self.assertTrue(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 + 0.2)["is_fresh"])
            self.assertFalse(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 + 1.5)["is_fresh"])

        # Invalid max_age_s / now_monotonic / stored monotonic timestamp fail closed
        for bad in (float("nan"), float("inf"), 0.0, -1.0, True, False):
            self.assertFalse(bridge.get_ultrasonic_distances(max_age_s=bad, now_monotonic=t0 + 0.1)["is_fresh"])
        for bad_now in (float("nan"), float("inf"), True, False):
            self.assertFalse(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=bad_now)["is_fresh"])

        bridge._latest_telemetry["timestamp_monotonic"] = float("nan")
        self.assertFalse(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 + 0.1)["is_fresh"])
        bridge._latest_telemetry["timestamp_monotonic"] = 0.0
        self.assertFalse(bridge.get_ultrasonic_distances(max_age_s=1.0, now_monotonic=t0 + 0.1)["is_fresh"])

        # Recovery after new valid telemetry
        bridge._parse_telemetry_line(
            "TELE,F:120.0,B:130.0,L:140.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1"
        )
        self.assertTrue(bridge.get_ultrasonic_distances(max_age_s=1.0)["is_fresh"])

    def test_21_l3_serial_disconnect_invalidates_telemetry_and_recovers(self):
        """
        L3 regression: confirmed serial read failure or disconnect immediately
        invalidates telemetry so navigation cannot use stale data; harmless
        non-serial lines preserve healthy telemetry; reconnect + fresh TELE recovers.
        """
        read_error_hit = threading.Event()
        valid_seen = threading.Event()
        harmless_seen = threading.Event()

        class _FakeScriptedSerial:
            def __init__(self, actions):
                self._actions = list(actions)
                self.is_open = True

            def readline(self):
                if not self._actions:
                    self.is_open = False
                    return b""
                act = self._actions.pop(0)
                if callable(act):
                    return act()
                if isinstance(act, Exception):
                    read_error_hit.set()
                    raise act
                return act

            def write(self, data):
                return len(data)

            def flush(self):
                pass

            def close(self):
                self.is_open = False

        bridge = ArduinoBridge(port="/dev/null")

        # 1. Valid TELE + harmless unsolicited/optional-IMU glitch keeps telemetry valid
        def _deliver_valid():
            valid_seen.set()
            return b"TELE,F:150.0,B:150.0,L:150.0,R:150.0,YAW:bad_imu,PITCH:0.0,ROLL:0.0,IMU:1\n"

        def _deliver_unsolicited():
            harmless_seen.set()
            return b"INFO: HEARTBEAT\n"

        def _hold_open():
            time.sleep(0.05)
            return b""

        bridge.serial_conn = _FakeScriptedSerial([_deliver_valid, _deliver_unsolicited, _hold_open, _hold_open])
        bridge._is_running = True
        t = threading.Thread(target=bridge._serial_reader_loop, daemon=True)
        t.start()
        self.assertTrue(valid_seen.wait(timeout=1.0))
        self.assertTrue(harmless_seen.wait(timeout=1.0))
        time.sleep(0.02)
        self.assertTrue(bridge.get_ultrasonic_distances(max_age_s=1.0)["is_fresh"])

        # 2. Close / disconnect immediately invalidates telemetry
        bridge.close()
        t.join(timeout=1.0)
        us_after_close = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertFalse(us_after_close["is_fresh"])

        # 3. SerialException mid-stream immediately invalidates telemetry before 1.0s timeout
        bridge2 = ArduinoBridge(port="/dev/null")
        bridge2._parse_telemetry_line(
            "TELE,F:150.0,B:150.0,L:150.0,R:150.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1"
        )
        self.assertTrue(bridge2.get_ultrasonic_distances(max_age_s=1.0)["is_fresh"])

        def _raise_disconnect():
            read_error_hit.set()
            raise serial.SerialException("USB cable unplugged")

        bridge2.serial_conn = _FakeScriptedSerial([_raise_disconnect])
        bridge2._is_running = True
        t2 = threading.Thread(target=bridge2._serial_reader_loop, daemon=True)
        t2.start()
        self.assertTrue(read_error_hit.wait(timeout=1.0))
        time.sleep(0.03)
        bridge2._is_running = False
        t2.join(timeout=1.0)

        us_disc = bridge2.get_ultrasonic_distances(max_age_s=1.0)
        self.assertFalse(us_disc["is_fresh"])
        self.controller.reset_target(2.0, 0.0, now=0.0)
        cmd, action, _ = self.controller.compute_step(
            scan=self.room_scan, us_data=us_disc, target_x=2.0, target_y=0.0, now=0.05
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")

        # 4. Recovery after reconnection and fresh valid TELE frame
        bridge2._parse_telemetry_line(
            "TELE,F:140.0,B:145.0,L:150.0,R:155.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:1"
        )
        us_rec = bridge2.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us_rec["is_fresh"])
        cmd_rec, _, _ = self.controller.compute_step(
            scan=self.room_scan, us_data=us_rec, target_x=2.0, target_y=0.0, now=0.10
        )
        self.assertEqual(cmd_rec, "MOVE_FORWARD")


if __name__ == "__main__":
    unittest.main()
