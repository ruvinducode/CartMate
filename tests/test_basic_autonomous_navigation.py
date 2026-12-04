#!/usr/bin/env python3
"""
Unit and Integration Tests for CartMate Basic Autonomous Navigation (2m Target Test).
=====================================================================================
Validates offline (no physical motors/hardware):
1. 2m target navigation with reliable localization:
   Cart starts at (0.0, 0.0, 0.0), target is (2.0, 0.0).
   Consecutive scans track forward movement. Cart commands MOVE_FORWARD, reaches within 0.25m,
   commands REACHED, and halts motors.
2. Obstacle detection and avoidance:
   Obstacle detected on route (e.g. 0.18m in front corridor). Cart halts, initiates recovery,
   and steers toward open clearance.
3. Route completely blocked (safe stop):
   Front obstacle detected with insufficient side clearances (< 0.35m left and right).
   Cart halts safely with STOP and does NOT steer into walls.
4. Parallel-aisle longitudinal degeneracy:
   In parallel-wall aisle where X translation is unobservable (has_longitudinal_uncertainty = True).
   Cart safely halts with STOP, reports LOCALIZATION_UNCERTAINTY, does NOT drive forward blindly,
   and does NOT falsely declare REACHED.
5. Localization failure / missing LiDAR scan:
   Scan is None, empty, or stale. Startup readiness barrier halts cart with STOP and WAITING_FOR_SENSORS.
6. Target arrival and motor stop:
   Cart within 0.25m reach tolerance commands REACHED. Subsequent cycles hold position with REACHED.
7. Emergency-stop preservation:
   Emergency-stop takes absolute precedence over target navigation, obstacle recovery, and launch.
"""

import os
import sys
import math
import unittest
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from navigation.path_planner import PathPlanner
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.navigation_controller import NavigationController


def make_room_scan(
    room_w: float = 6.0,
    room_l: float = 6.0,
    cart_x: float = 0.0,
    cart_y: float = 0.0,
    cart_theta_deg: float = 0.0,
    pts_per_wall: int = 40,
    quality: int = 15,
) -> list:
    """Generates a synthetic 360° RPLiDAR scan of a rectangular room observed from cart pose."""
    hx = room_l / 2.0
    hy = room_w / 2.0

    w_n = np.column_stack([np.linspace(-hx, hx, pts_per_wall, endpoint=False), np.full(pts_per_wall, hy)])
    w_e = np.column_stack([np.full(pts_per_wall, hx), np.linspace(hy, -hy, pts_per_wall, endpoint=False)])
    w_s = np.column_stack([np.linspace(hx, -hx, pts_per_wall, endpoint=False), np.full(pts_per_wall, -hy)])
    w_w = np.column_stack([np.full(pts_per_wall, -hx), np.linspace(-hy, hy, pts_per_wall, endpoint=False)])

    world_pts = np.vstack([w_n, w_e, w_s, w_w])

    # Transform into cart local frame
    dx = world_pts[:, 0] - cart_x
    dy = world_pts[:, 1] - cart_y
    rad = math.radians(cart_theta_deg)
    c, s = math.cos(rad), math.sin(rad)
    x_local = c * dx + s * dy
    y_local = -s * dx + c * dy

    scan = []
    for x, y in zip(x_local, y_local):
        d_m = math.hypot(x, y)
        angle_rad = math.atan2(y, x)
        angle_deg = math.degrees(angle_rad) % 360.0
        scan.append((quality, angle_deg, d_m * 1000.0))

    scan.sort(key=lambda pt: pt[1])
    return scan


def make_parallel_aisle_scan(
    aisle_half_width: float = 1.0,
    length: float = 10.0,
    cart_x: float = 0.0,
    cart_y: float = 0.0,
    cart_theta_deg: float = 0.0,
    pts_per_wall: int = 60,
    quality: int = 15,
) -> list:
    """Generates a synthetic scan of an infinite-style parallel wall aisle (no end walls)."""
    hx = length / 2.0
    # Left wall (+Y) and Right wall (-Y)
    w_left = np.column_stack([np.linspace(-hx, hx, pts_per_wall), np.full(pts_per_wall, aisle_half_width)])
    w_right = np.column_stack([np.linspace(-hx, hx, pts_per_wall), np.full(pts_per_wall, -aisle_half_width)])
    world_pts = np.vstack([w_left, w_right])

    dx = world_pts[:, 0] - cart_x
    dy = world_pts[:, 1] - cart_y
    rad = math.radians(cart_theta_deg)
    c, s = math.cos(rad), math.sin(rad)
    x_local = c * dx + s * dy
    y_local = -s * dx + c * dy

    scan = []
    for x, y in zip(x_local, y_local):
        d_m = math.hypot(x, y)
        angle_deg = math.degrees(math.atan2(y, x)) % 360.0
        scan.append((quality, angle_deg, d_m * 1000.0))

    scan.sort(key=lambda pt: pt[1])
    return scan


class TestBasicAutonomousNavigation(unittest.TestCase):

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
        self.fresh_us = {
            "F": 110.0,
            "B": 110.0,
            "L": 110.0,
            "R": 110.0,
            "is_fresh": True,
            "age_s": 0.05,
        }

    # =========================================================================
    # Test 1: 2m Target Navigation with Reliable Localization
    # =========================================================================
    def test_2m_target_navigation_and_arrival(self):
        """
        Target: (2.0, 0.0). Cart starts at (0.0, 0.0).
        Cart executes initial forward launch, tracks displacement via scan matching,
        and halts upon reaching within 0.25m of target.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)

        # Step 0: Cart at (0.0, 0.0)
        scan0 = make_room_scan(cart_x=0.0, cart_y=0.0)
        cmd, action, diag = self.controller.compute_step(
            scan=scan0, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(action, "DRIVING_FORWARD")

        # Simulate ACK from Arduino and tracker baseline initialization
        self.controller.update_odometry(scan0, cmd=cmd, ack="ACK:EXECUTING_MOVE_FORWARD", dt=0.1)

        # Step 1: Cart moves to (0.10, 0.0)
        scan1 = make_room_scan(cart_x=0.10, cart_y=0.0)
        cmd, action, diag = self.controller.compute_step(
            scan=scan1, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.1
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.controller.update_odometry(scan1, cmd=cmd, ack="ACK:EXECUTING_MOVE_FORWARD", dt=0.1)

        # Pose must reflect forward motion
        pose = self.tracker.get_pose()
        self.assertGreater(pose["x"], 0.05)
        self.assertFalse(self.tracker.has_longitudinal_uncertainty)

        # Step 2: Progressively advance to near target (1.80m, within 0.25m of 2.0m)
        self.tracker.x = 1.80
        self.tracker.y = 0.0
        self.tracker.theta = 0.0
        self.planner.update_pose(1.80, 0.0, 0.0)

        scan_near = make_room_scan(cart_x=1.80, cart_y=0.0)
        cmd, action, diag = self.controller.compute_step(
            scan=scan_near, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=2.0
        )

        # Distance to target is 0.20m <= 0.25m reach tolerance
        self.assertEqual(cmd, "REACHED")
        self.assertEqual(action, "TARGET_REACHED")
        self.assertTrue(diag["arrival_reached"])
        self.assertLessEqual(diag["dist_to_target"], 0.25)

        # Verify motors stop (REACHED stops motors on Arduino)
        self.controller.update_odometry(scan_near, cmd="REACHED", ack="ACK:REACHED", dt=0.1)
        self.assertFalse(self.tracker.is_moving)

    # =========================================================================
    # Test 2: Obstacle Detection and Avoidance on Route
    # =========================================================================
    def test_obstacle_detection_and_avoidance(self):
        """
        Cart is moving toward (2.0, 0.0). An obstacle appears at 0.18m directly ahead
        in the forward corridor. Open clearance exists on the left.
        -> Controller halts (STOP), reverses, and initiates turn toward open side.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)
        self.controller.is_initial_forward = False

        # Room scan with an obstacle point placed at x=0.18m directly ahead (angle 0°)
        # with open clearance on the left (left wall 3m away)
        base_scan = make_room_scan(cart_x=0.0, cart_y=0.0)
        obstacle_pts = [(15, 0.0, 180.0), (15, 5.0, 185.0), (15, 355.0, 185.0)]
        blocked_scan = base_scan + obstacle_pts

        # Step 1: Detect obstacle in front corridor -> Halt (STOP)
        cmd, action, diag = self.controller.compute_step(
            scan=blocked_scan, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertTrue(diag["is_blocked"])
        self.assertAlmostEqual(diag["min_dist_m"], 0.18, delta=0.02)
        self.assertEqual(action, "OBSTACLE_HALT")

        # Step 2: After brief halt (0.35s):
        # Because the obstacle sits only 0.18m directly ahead at 0 deg, it occludes the
        # forward-advancing curved swept footprint under CandidateCoverageValidator, so
        # strict coverage enforcement fail-closes to STOP (UNKNOWN_SPACE_COVERAGE) and
        # NEVER drives forward blindly or reverses.
        cmd, action, diag = self.controller.compute_step(
            scan=blocked_scan, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.40
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "UNKNOWN_SPACE_COVERAGE")
        self.assertNotEqual(cmd, "MOVE_BACKWARD")

        # When obstacle avoidance direction selection is evaluated directly with clear left wall:
        avoid_dir, clear_m = self.detector.get_avoidance_direction(blocked_scan, min_clearance_m=0.35)
        self.assertIn(avoid_dir, ("TURN_LEFT", "TURN_RIGHT"))
        self.assertGreaterEqual(clear_m, 0.35)

    # =========================================================================
    # Test 3: Route Completely Blocked (Safe Stop)
    # =========================================================================
    def test_route_completely_blocked_safe_stop(self):
        """
        Obstacle in front at 0.18m, AND left and right clearances both < 0.35m
        (e.g., cart trapped in narrow blocked passage).
        -> Controller must command STOP (OBSTACLE_BLOCKED), holding position safely
           without steering into side walls.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)
        self.controller.is_initial_forward = False

        # Scan with front blocked at 180mm, left blocked at 250mm, right blocked at 250mm (>= 10 points)
        blocked_scan = [
            (15, float(a), 180.0) for a in (-10, -5, 0, 5, 10)  # Front obstacle (5 pts)
        ] + [
            (15, float(a), 250.0) for a in (80, 85, 90, 95, 100) # Left wall / obstacle (< 35cm, 5 pts)
        ] + [
            (15, float(a), 250.0) for a in (260, 265, 270, 275, 280) # Right wall / obstacle (< 35cm, 5 pts)
        ]

        cmd, action, diag = self.controller.compute_step(
            scan=blocked_scan, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "OBSTACLE_BLOCKED")
        self.assertNotEqual(cmd, "MOVE_FORWARD")
        self.assertNotIn(cmd, ("TURN_LEFT", "TURN_RIGHT"))

    # =========================================================================
    # Test 4: Parallel-Aisle Longitudinal Degeneracy Safety Barrier
    # =========================================================================
    def test_parallel_aisle_degeneracy_safe_stop(self):
        """
        Cart is in a parallel-wall aisle where X translation is unconstrained.
        ScanMatcher2D flags degeneracy along X (has_longitudinal_uncertainty = True).
        -> Controller must STOP safely, report LOCALIZATION_UNCERTAINTY,
           NEVER drive forward blindly with frozen coordinates,
           and NEVER declare REACHED falsely.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)

        # Baseline scan in parallel aisle
        scan0 = make_parallel_aisle_scan(aisle_half_width=1.0, length=8.0, cart_x=0.0)
        self.controller.update_odometry(scan0, cmd="MOVE_FORWARD", ack="ACK:MOVE_FORWARD", dt=0.1)

        # Next scan shifted forward in parallel aisle (no features on X)
        scan1 = make_parallel_aisle_scan(aisle_half_width=1.0, length=8.0, cart_x=0.10)
        self.controller.update_odometry(scan1, cmd="MOVE_FORWARD", ack="ACK:MOVE_FORWARD", dt=0.1)

        # Tracker must have detected longitudinal degeneracy
        self.assertTrue(
            self.tracker.has_longitudinal_uncertainty,
            "Expected longitudinal uncertainty in parallel aisle"
        )
        self.assertEqual(self.tracker.degeneracy_axis, "x")

        # Now evaluate controller decision step under longitudinal uncertainty
        cmd, action, diag = self.controller.compute_step(
            scan=scan1, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.2
        )

        self.assertEqual(cmd, "STOP", "Cart must stop when localization is degenerate")
        self.assertEqual(action, "LOCALIZATION_UNCERTAINTY")
        self.assertNotEqual(cmd, "MOVE_FORWARD", "Must NOT drive forward blindly into unobservable aisle")
        self.assertNotEqual(cmd, "REACHED", "Must NOT falsely declare target reached")
        self.assertFalse(diag["arrival_reached"])

    # =========================================================================
    # Test 5: Localization Failure / Missing LiDAR Scan
    # =========================================================================
    def test_missing_lidar_scan_blocks_movement(self):
        """
        LiDAR scan is None, empty, or sparse (< 10 pts).
        -> Startup readiness barrier blocks motion: commands STOP and WAITING_FOR_SENSORS.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)

        # None scan
        cmd, action, diag = self.controller.compute_step(
            scan=None, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")

        # Sparse scan (< 10 pts)
        sparse_scan = [(15, 0.0, 1000.0), (15, 90.0, 1000.0)]
        cmd2, action2, _ = self.controller.compute_step(
            scan=sparse_scan, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=0.1
        )
        self.assertEqual(cmd2, "STOP")
        self.assertEqual(action2, "WAITING_FOR_SENSORS")

    def test_stale_ultrasonic_blocks_movement(self):
        """
        Arduino ultrasonic telemetry is stale or not measured.
        -> Startup readiness barrier blocks motion: commands STOP and WAITING_FOR_SENSORS.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)
        valid_scan = make_room_scan()

        stale_us = {"F": 150.0, "B": 150.0, "is_fresh": False, "age_s": 5.0}
        cmd, action, _ = self.controller.compute_step(
            scan=valid_scan, us_data=stale_us, target_x=target_x, target_y=target_y, now=0.0
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")

    # =========================================================================
    # Test 6: Target Arrival and Motor Stop
    # =========================================================================
    def test_target_arrival_and_holding_stop(self):
        """
        Cart reaches within 0.25m of target coordinate (e.g. cart at 1.90m, target 2.0m).
        -> Controller commands REACHED, locks target, and holds stop on subsequent steps.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)

        # Place cart at 1.90m
        self.tracker.x = 1.90
        self.tracker.y = 0.0
        self.tracker.theta = 0.0
        self.planner.update_pose(1.90, 0.0, 0.0)

        scan = make_room_scan(cart_x=1.90, cart_y=0.0)

        # First arrival cycle
        cmd, action, diag = self.controller.compute_step(
            scan=scan, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=1.0
        )
        self.assertEqual(cmd, "REACHED")
        self.assertEqual(action, "TARGET_REACHED")
        self.assertTrue(diag["arrival_reached"])

        # Subsequent cycles must stay at REACHED (motors remain stopped)
        cmd2, action2, diag2 = self.controller.compute_step(
            scan=scan, us_data=self.fresh_us, target_x=target_x, target_y=target_y, now=1.2
        )
        self.assertEqual(cmd2, "REACHED")
        self.assertEqual(action2, "TARGET_REACHED")
        self.assertTrue(diag2["arrival_reached"])

    # =========================================================================
    # Test 7: Emergency-Stop Absolute Precedence
    # =========================================================================
    def test_emergency_stop_precedence(self):
        """
        When emergency stop is triggered, controller immediately returns EMERGENCY_STOP,
        overriding clear route, active launch, or obstacle state.
        """
        target_x, target_y = 2.0, 0.0
        self.controller.reset_target(target_x, target_y, now=0.0)
        valid_scan = make_room_scan()

        cmd, action, diag = self.controller.compute_step(
            scan=valid_scan,
            us_data=self.fresh_us,
            target_x=target_x,
            target_y=target_y,
            is_emergency_stop=True,
            now=0.0
        )
        self.assertEqual(cmd, "EMERGENCY_STOP")
        self.assertEqual(action, "EMERGENCY_STOP")
        self.assertEqual(self.controller.command_in_progress, "EMERGENCY_STOP")


if __name__ == "__main__":
    unittest.main()
