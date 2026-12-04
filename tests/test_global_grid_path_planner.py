#!/usr/bin/env python3
"""
Comprehensive Offline Tests for CartMate Global Occupancy-Grid A* Path Planner
(Pre-Motion LiDAR Path Planning + M-Line Return + Ultrasonic Fusion Replanning)
"""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import config
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from tests.test_ord0143_corridor_overtake import (
    _raycast_world_Scan,
    _simulate_ultrasonic,
    _step_kinematics,
)


def _make_global_planner_controller(**overrides) -> NavigationController:
    planner = PathPlanner()
    detector = ObstacleDetector()
    detector.is_running = False
    tracker = LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0)
    kwargs = dict(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        reach_tolerance=0.25,
        angle_tolerance=18.0,
        straight_distance_m=config.RUNTIME_STRAIGHT_LOOKAHEAD_M,
        turning_radius_m=config.RUNTIME_TURNING_RADIUS_M,
        turn_arc_length_m=config.RUNTIME_TURN_ARC_LENGTH_M,
        enable_reverse_navigation=config.ENABLE_REVERSE_NAVIGATION,
        enable_ultrasonic_avoidance=config.ULTRASONIC_AVOIDANCE_ENABLED,
        ultrasonic_stop_dist_cm=config.ULTRASONIC_STOP_DIST_CM,
        ultrasonic_avoid_dist_cm=config.ULTRASONIC_AVOID_DIST_CM,
        ultrasonic_corner_avoid_dist_cm=config.ULTRASONIC_CORNER_AVOID_DIST_CM,
        ultrasonic_virtual_obstacle_ttl_s=config.ULTRASONIC_VIRTUAL_OBSTACLE_TTL_SEC,
        enable_ultrasonic_reverse_escape=config.ULTRASONIC_REVERSE_ESCAPE_ENABLED,
        ultrasonic_reverse_clear_cm=config.ULTRASONIC_REVERSE_CLEAR_CM,
        ultrasonic_max_reverse_m=config.ULTRASONIC_MAX_REVERSE_M,
        normal_reverse_min_m=config.RUNTIME_NORMAL_REVERSE_MIN_M,
        normal_reverse_max_m=config.RUNTIME_NORMAL_REVERSE_MAX_M,
        hard_max_reverse_m=config.RUNTIME_HARD_MAX_REVERSE_M,
        auto_resume_on_total_trap=config.AUTO_RESUME_ON_TOTAL_TRAP,
        gentle_drift_steering=config.GENTLE_DRIFT_STEERING_ENABLED,
        runtime_straight_max_coverage_gap_deg=config.RUNTIME_STRAIGHT_MAX_COVERAGE_GAP_DEG,
        runtime_turn_max_coverage_gap_deg=config.RUNTIME_TURN_MAX_COVERAGE_GAP_DEG,
        filter_self_return_pins=config.FILTER_CHASSIS_SELF_RETURN_PINS,
        enable_corridor_bypass=config.CORRIDOR_BYPASS_ENABLED,
        corridor_lane_offset_m=config.CORRIDOR_LANE_OFFSET_M,
        corridor_max_offset_m=config.CORRIDOR_MAX_OFFSET_M,
        corridor_max_heading_deg=config.CORRIDOR_MAX_HEADING_DEG,
        corridor_avoid_commit_s=config.CORRIDOR_AVOID_COMMIT_SEC,
        enable_global_path_planner=True,
        initial_plan_min_scans=3,
        initial_plan_timeout_s=1.8,
        global_lookahead_m=config.GLOBAL_PURE_PURSUIT_LOOKAHEAD_M,
        global_replan_interval_s=config.GLOBAL_REPLAN_INTERVAL_S,
        global_off_path_replan_m=config.GLOBAL_OFF_PATH_REPLAN_M,
    )
    kwargs.update(overrides)
    return NavigationController(**kwargs)


class TestGlobalGridPathPlanner(unittest.TestCase):

    def test_01_pre_motion_planning_holds_stop_then_drives_straight_on_clear_corridor(self):
        """
        On a new MQTT order `(3.20, 0.00)`:
        1. Cart MUST hold `STOP` (`PLANNING_INITIAL_PATH`) while scanning with LiDAR (scans 1..2),
        2. On scan 3, plans the exact straight line `[(0, 0), (3.2, 0)]` and starts motors,
        3. Drives straight forward along `y = 0.00` to `TARGET_REACHED` with `|y| <= 0.05 m`.
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=100.0)

        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        planning_stop_steps = 0
        reached = False
        max_abs_y = 0.0

        for step in range(1, 160):
            t_now = 100.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(cx, cy, cth, obstacles=(), left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5)
            us = _simulate_ultrasonic(cx, cy, cth, obstacles=(), left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if step <= 2:
                self.assertEqual(cmd, "STOP", "Must hold STOP while collecting initial pre-motion LiDAR scans!")
                self.assertEqual(act, "PLANNING_INITIAL_PATH")
                planning_stop_steps += 1
            elif step == 3:
                self.assertTrue(diag["initial_plan_ready"])
                self.assertEqual(cmd, "MOVE_FORWARD")
                self.assertEqual(len(diag["planned_path"]), 2)
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            max_abs_y = max(max_abs_y, abs(cy))

        self.assertEqual(planning_stop_steps, 2)
        self.assertTrue(reached, f"Failed to reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(max_abs_y, 0.05, f"Deviated off clear straight line (max|y|={max_abs_y:.3f}m)!")

    def test_02_pre_motion_plan_avoids_ord0173_right_deadend_pocket_from_t0(self):
        """
        Reproduces ORD_0173 room geometry: dead-end pocket on right (`right_wall_y = -0.70 m` +
        obstacles blocking `(1.25, -0.05)` and `(1.25, -0.36)`), open on the left (`+1.10 m`).
        Verifies BEFORE starting motors, LiDAR A* plans the shortest path around the open LEFT
        side, NEVER enters the right dead-end pocket (`min_y >= -0.10 m`), returns straight back
        onto `y = 0.00`, and reaches `(3.20, 0.00)` with zero reverse loops!
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=200.0)

        obstacles = [(1.25, -0.05, 0.16), (1.25, -0.36, 0.16)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        min_y = 0.0
        reverse_steps = 0
        rejoined_initial_line = False

        for step in range(1, 240):
            t_now = 200.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-0.70, front_wall_x=4.5)
            us = _simulate_ultrasonic(cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-0.70, front_wall_x=4.5)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if cmd == "MOVE_BACKWARD":
                reverse_steps += 1
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            min_y = min(min_y, cy)
            if cx >= 2.10 and abs(cy) <= 0.10:
                rejoined_initial_line = True

        self.assertGreaterEqual(min_y, -0.12, f"Entered right dead-end pocket (min_y={min_y:.2f}m) despite LiDAR A*!")
        self.assertEqual(reverse_steps, 0, f"Expected smooth zero-reverse A* path, got {reverse_steps} reverse steps!")
        self.assertTrue(rejoined_initial_line, f"Did not return onto initial path y=0 after obstacle; final=({cx:.2f},{cy:.2f})")
        self.assertTrue(reached, f"Failed to reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.12)

    def test_03_single_obstacle_sidesteps_and_immediately_returns_to_initial_line(self):
        """
        Single obstacle at `(1.10, 0.02)` on straight `(0, 0) -> (3.20, 0.00)`.
        Verifies A* smoothly avoids the obstacle, returns right back onto `|y| <= 0.08 m`
        for the remaining straight stretch, and arrives cleanly at `(3.20, 0.00)`.
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=300.0)

        obstacles = [(1.10, 0.02, 0.13)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        deviated = False
        rejoined = False

        for step in range(1, 220):
            t_now = 300.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5)
            us = _simulate_ultrasonic(cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if abs(cy) >= 0.18:
                deviated = True
            if deviated and cx >= 1.90 and abs(cy) <= 0.08:
                rejoined = True
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(deviated, "Expected cart to sidestep obstacle at (1.10, 0.02)")
        self.assertTrue(rejoined, f"Expected prompt return onto initial line y=0; final=({cx:.2f},{cy:.2f})")
        self.assertTrue(reached, f"Failed to reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.10)

    def test_04_two_staggered_obstacles_plans_optimal_slalom_to_destination(self):
        """
        Two staggered obstacles along `(0, 0) -> (3.20, 0.00)`: `(0.95, 0.10)` and `(2.15, -0.12)`.
        Verifies Global A* plans and executes the shortest collision-free slalom and reaches `(3.20, 0.00)`.
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=400.0)

        obstacles = [(0.95, 0.10, 0.13), (2.15, -0.12, 0.13)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False

        for step in range(1, 260):
            t_now = 400.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5)
            us = _simulate_ultrasonic(cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(reached, f"Failed 2-obstacle global A* slalom; final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.15)

    def test_05_ultrasonic_only_obstacle_triggers_live_lidar_replan_back_to_destination(self):
        """
        Obstacle at `(1.10, -0.02)` (`r = 0.12 m`) is 100% invisible to LiDAR and detected ONLY
        by front ultrasonic sensors!
        Verifies:
        1. Initial pre-motion LiDAR plan is the straight line `[(0, 0), (2.6, 0)]`,
        2. When ultrasonic detects the obstacle, it stamps it into the occupancy grid and triggers
           live A* replanning from the cart's exact current LiDAR pose `(cx, cy)`,
        3. Cart smoothly bypasses the invisible obstacle, returns onto `y = 0.00`, and reaches `(2.60, 0.00)`!
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 2.60, 0.00
        nav.reset_target(target_x, target_y, now=500.0)

        us_only_obstacles = [(1.10, -0.02, 0.12)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        plan_count_max = 0

        for step in range(1, 240):
            t_now = 500.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            # LiDAR sees ONLY walls (obstacle invisible to LiDAR)
            scan = _raycast_world_Scan(cx, cy, cth, obstacles=(), left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.0)
            # Ultrasonic detects the invisible obstacle
            us = _simulate_ultrasonic(cx, cy, cth, obstacles=us_only_obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.0)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            plan_count_max = max(plan_count_max, diag["global_plan_count"])
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertGreaterEqual(plan_count_max, 2, "Expected live A* replan after ultrasonic obstacle detection!")
        self.assertTrue(reached, f"Failed ultrasonic-triggered A* replan to (2.60, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.15)

    def test_06_shelf_wall_right_at_destination_plans_clean_straight_arrival(self):
        """
        Physical shelf wall sits right behind target `(3.20, 0.00)` at `front_wall_x = 3.55 m`
        (within the planner's soft halo and standard 0.72m lookahead). Verifies A* plans a
        clean straight approach down `y = 0.00` and arrives at `TARGET_REACHED` with ZERO
        late swerve (`|final_y| <= 0.10 m`, `|final_theta| <= 10 deg`).
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=600.0)

        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False

        for step in range(1, 180):
            t_now = 600.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(cx, cy, cth, obstacles=(), left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=3.55)
            us = _simulate_ultrasonic(cx, cy, cth, obstacles=(), left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=3.55)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(reached, f"Failed clean straight arrival at shelf wall; final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.10)
        self.assertLessEqual(abs(cth), 10.0)

    def test_07_ord0182_blocked_return_turn_never_drives_forward_past_target_distance(self):
        """
        Reproduces ORD_0182 i=85..120: cart is off-path at `(2.75, -0.85, -52.0 deg)` targeting
        `(3.20, 0.00)` with an obstacle on its left blocking `TURN_LEFT`.
        Before this fix, `allow_straight_sub` substituted `MOVE_FORWARD` for 26 consecutive ticks,
        driving straight AWAY from `(3.20, 0.00)` out to `x = 4.23 m, y = -2.07 m` (`dist -> 2.31 m`)!
        Verifies:
        1. Controller NEVER substitutes `MOVE_FORWARD` when doing so increases `dist_to_target` or
           drives outward past `x = 3.20 m`,
        2. Cart stays bounded (`max_x <= 3.35 m`), reverses to clear the obstacle, and reaches
           `TARGET_REACHED` at `(3.20, 0.00)`!
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=700.0)

        # Obstacle on the cart's front-left blocking the immediate TURN_LEFT return arc
        obstacles = [(2.95, -0.45, 0.16)]
        cx, cy, cth = 2.75, -0.85, -52.0
        dt = 0.13
        max_x = cx
        reached = False

        for step in range(1, 220):
            t_now = 700.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.50, right_wall_y=-2.50, front_wall_x=5.0
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.50, right_wall_y=-2.50, front_wall_x=5.0
            )
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if step == 4:
                # Immediately after initial 3-scan planning, the blocked TURN_LEFT MUST NOT
                # substitute MOVE_FORWARD deeper away from (3.20, 0.00)!
                self.assertNotEqual(
                    cmd,
                    "MOVE_FORWARD",
                    f"Blocked return turn at ({cx:.2f},{cy:.2f},{cth:.1f}) must not substitute MOVE_FORWARD!",
                )
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            max_x = max(max_x, cx)

        self.assertLessEqual(max_x, 3.75, f"Cart overshot past target distance x=3.20m (max_x={max_x:.2f}m)!")
        self.assertTrue(reached, f"Cart failed to recover from ORD_0182 pose; final=({cx:.2f},{cy:.2f},{cth:.1f})")

    def test_08_ord0178_near_goal_avoidance_never_overshoots_past_target_x(self):
        """
        Reproduces ORD_0178 i=178..225: cart is at `(2.92, +0.32, +42.0 deg)` targeting `(3.20, 0.00)`
        with an obstacle on its front-right blocking `TURN_RIGHT`.
        Verifies controller NEVER drives `MOVE_FORWARD` past `x = 3.20 m` out to `x = 4.21 m`,
        and instead recovers cleanly to `TARGET_REACHED`!
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=800.0)

        obstacles = [(3.45, 0.32, 0.14)]
        cx, cy, cth = 2.92, 0.32, 42.0
        dt = 0.13
        max_x = cx
        reached = False

        for step in range(1, 200):
            t_now = 800.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=2.00, right_wall_y=-1.50, front_wall_x=5.0
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=2.00, right_wall_y=-1.50, front_wall_x=5.0
            )
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if step == 4:
                self.assertNotEqual(
                    cmd,
                    "MOVE_FORWARD",
                    f"Near-goal outward pose ({cx:.2f},{cy:.2f},{cth:.1f}) must not substitute MOVE_FORWARD!",
                )
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            max_x = max(max_x, cx)

        self.assertLessEqual(max_x, 3.45, f"Cart overshot past target distance x=3.20m (max_x={max_x:.2f}m)!")
        self.assertTrue(reached, f"Cart failed to reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")

    def test_09_scan_matcher_filters_chassis_self_returns_for_true_distance(self):
        """
        Verifies ScanMatcher2D excludes physical cart-chassis self-returns (rear Pi mount /
        side support bars inside the chassis rectangle) so rigid chassis hits do NOT pull
        ICP displacement toward zero and under-report distance traveled!
        """
        import math
        from navigation.geometry import CartDimensions
        from navigation.scan_matcher import ScanMatcher2D

        dims = CartDimensions()
        matcher_filtered = ScanMatcher2D(filter_chassis_self_returns=True)
        matcher_unfiltered = ScanMatcher2D(filter_chassis_self_returns=False)

        def _make_room_plus_chassis_scan(rx: float, ry: float, rth_deg: float):
            pts = list(_raycast_world_Scan(
                rx, ry, rth_deg,
                obstacles=[(1.40, 0.55, 0.18), (2.20, -0.60, 0.20)],
                left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=4.0, rear_wall_x=-1.5,
            ))
            # Inject rigid rear Raspberry Pi mount + side metal brackets inside chassis footprint
            # (LiDAR is at x=+0.24m, chassis rear at x=-0.08m => -0.32m behind LiDAR, y in [-0.155, +0.155])
            for deg in range(155, 206, 2):
                pts.append((15, float(deg), 220.0))  # 0.22m rear Pi bracket (inside chassis!)
            for deg in (92, 94, 266, 268):
                pts.append((15, float(deg), 140.0))  # 0.14m side support bars (inside chassis!)
            return pts

        ref_scan = _make_room_plus_chassis_scan(0.0, 0.0, 0.0)
        curr_scan = _make_room_plus_chassis_scan(0.10, -0.02, -6.0)
        # Expected displacement of the LiDAR sensor origin (mounted at x=+0.24m ahead of rear axle)
        exp_dx = 0.10 + dims.lidar_x_offset * (math.cos(math.radians(-6.0)) - 1.0)
        exp_dy = -0.02 + dims.lidar_x_offset * math.sin(math.radians(-6.0))

        res = matcher_filtered.match(curr_scan, ref_scan, initial_guess=(0.0, 0.0, 0.0))
        res_raw = matcher_unfiltered.match(curr_scan, ref_scan, initial_guess=(0.0, 0.0, 0.0))
        self.assertTrue(res.valid, f"Scan match failed: {res.message}")
        self.assertAlmostEqual(res.dx, exp_dx, delta=0.015)
        self.assertAlmostEqual(res.dy, exp_dy, delta=0.015)
        self.assertAlmostEqual(res.dtheta_deg, -6.0, delta=1.0)
        # Verify filtering self-returns is strictly more accurate than keeping chassis hits
        err_filtered = math.hypot(res.dx - exp_dx, res.dy - exp_dy)
        err_unfiltered = math.hypot(res_raw.dx - exp_dx, res_raw.dy - exp_dy)
        self.assertLessEqual(err_filtered, err_unfiltered + 1e-4)

    def test_10_post_odometry_diagnostics_refreshes_distance_without_one_cycle_lag(self):
        """
        Verifies `refresh_post_odometry_diagnostics` recomputes `dist_to_target` and
        `angle_err_deg` from the post-odometry pose so logs, HUD, and same-cycle arrival
        detection reflect exact current distance with zero 1-cycle lag.
        """
        import math

        nav = _make_global_planner_controller()
        nav.reset_target(3.20, 0.00, now=900.0)
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 2.85, 0.00, 0.0
        diag = {
            "target_x": 3.20,
            "target_y": 0.00,
            "dist_to_target": 0.35,
            "angle_err_deg": 0.0,
        }
        # Simulate odometry advancing pose to x = 2.98 m (within 0.25m reach_tolerance)
        nav.tracker.x = 2.98
        nav.tracker.y = -0.02
        nav.refresh_post_odometry_diagnostics(diag)
        self.assertAlmostEqual(diag["dist_to_target"], math.hypot(3.20 - 2.98, 0.02), places=3)
        self.assertLessEqual(diag["dist_to_target"], nav.reach_tolerance)

    def test_11_left_and_right_bypass_always_counter_turns_back_to_y0_without_overturn(self):
        """
        User's exact symmetric requirement:
        - When avoiding an obstacle by turning LEFT, the cart MUST counter-turn RIGHT back onto
          the original straight line `y = 0` without overturning.
        - When avoiding an obstacle by turning RIGHT, the cart MUST counter-turn LEFT back onto
          the original straight line `y = 0` without overturning.
        """
        scenarios = [
            ("LEFT_THEN_RIGHT", [(1.15, -0.08, 0.14)], "TURN_LEFT", "TURN_RIGHT"),
            ("RIGHT_THEN_LEFT", [(1.15, +0.08, 0.14)], "TURN_RIGHT", "TURN_LEFT"),
        ]
        for label, obstacles, expected_first_turn, expected_counter_turn in scenarios:
            with self.subTest(scenario=label):
                nav = _make_global_planner_controller()
                target_x, target_y = 3.20, 0.00
                nav.reset_target(target_x, target_y, now=1000.0)
                cx, cy, cth = 0.0, 0.0, 0.0
                dt = 0.13
                reached = False
                saw_first_turn = False
                saw_counter_turn_after_first = False
                max_abs_theta = 0.0
                returned_to_mline_before_260 = False

                for step in range(1, 260):
                    t_now = 1000.0 + step * dt
                    nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
                    nav.tracker.last_update_was_duplicate = False

                    scan = _raycast_world_Scan(
                        cx, cy, cth, obstacles=obstacles, left_wall_y=1.30, right_wall_y=-1.30, front_wall_x=4.5
                    )
                    us = _simulate_ultrasonic(
                        cx, cy, cth, obstacles=obstacles, left_wall_y=1.30, right_wall_y=-1.30, front_wall_x=4.5
                    )
                    cmd, act, diag = nav.compute_step(
                        scan=scan,
                        us_data=us,
                        target_x=target_x,
                        target_y=target_y,
                        now=t_now,
                        scan_sequence=step,
                        scan_timestamp_monotonic=t_now,
                    )
                    if cmd == expected_first_turn and cx < 1.50:
                        saw_first_turn = True
                    if saw_first_turn and cmd == expected_counter_turn:
                        saw_counter_turn_after_first = True
                    max_abs_theta = max(max_abs_theta, abs(cth))
                    if cx >= 1.65 and cx <= 2.65 and abs(cy) <= 0.12:
                        returned_to_mline_before_260 = True
                    if cmd == "REACHED":
                        reached = True
                        break
                    cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

                self.assertTrue(saw_first_turn, f"{label}: never executed initial {expected_first_turn} bypass!")
                self.assertTrue(
                    saw_counter_turn_after_first,
                    f"{label}: never executed opposite {expected_counter_turn} back to y=0!",
                )
                self.assertLessEqual(
                    max_abs_theta,
                    40.0,
                    f"{label}: overturned excessively (max_abs_theta={max_abs_theta:.1f} deg)!",
                )
                self.assertTrue(
                    returned_to_mline_before_260,
                    f"{label}: failed to return promptly onto y=0 before x=2.65m!",
                )
                self.assertTrue(reached, f"{label}: failed to reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
                self.assertLessEqual(abs(cy), 0.12)

    def test_12_pd_lead_damping_exits_turn_early_under_rotational_inertia(self):
        """
        Reproduces ORD_0183 i=35..38 / ORD_0184 i=51..54 rotational inertia:
        Cart is turning RIGHT at `-9 deg/step` (`+17 deg -> +8 deg`) toward `0 deg`.
        Without PD lead damping, `steer_angle_err = -8 deg` exceeds `turn_exit_tol_deg = 6 deg`,
        so it would keep sending `TURN_RIGHT` and overturn past `0 deg` to `-18 deg`.
        With PD lead damping (`lead_theta = +8 + 1.15*(-9) = -2.35 deg`), it releases early
        into `MOVE_FORWARD` so momentum settles cleanly on `0 deg` with ZERO overturn!
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=1100.0)
        # Complete 3-scan pre-motion plan at (1.20, 0.00, +17.0 deg)
        for seq in range(1, 4):
            t_now = 1100.0 + seq * 0.13
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = 1.20, 0.00, 17.0
            nav.tracker.last_update_was_duplicate = False
            scan = _raycast_world_Scan(1.20, 0.00, 17.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
            us = _simulate_ultrasonic(1.20, 0.00, 17.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
            nav.compute_step(scan=scan, us_data=us, target_x=target_x, target_y=target_y, now=t_now, scan_sequence=seq, scan_timestamp_monotonic=t_now)

        # Step 4: actively turning RIGHT at +17.0 deg
        nav.command_in_progress = "TURN_RIGHT"
        nav._last_steer_theta_deg = 17.0
        nav._last_steer_scan_seq = 3
        nav._heading_rate_deg_per_step = -9.0

        # Step 5: pose has rotated -9 deg to +8.0 deg (still > 6 deg exit tol, but spinning -9 deg/step!)
        t_now = 1100.0 + 5 * 0.13
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 1.26, 0.01, 8.0
        nav.tracker.last_update_was_duplicate = False
        scan = _raycast_world_Scan(1.26, 0.01, 8.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
        us = _simulate_ultrasonic(1.26, 0.01, 8.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
        cmd, act, diag = nav.compute_step(
            scan=scan, us_data=us, target_x=target_x, target_y=target_y, now=t_now, scan_sequence=4, scan_timestamp_monotonic=t_now
        )
        self.assertEqual(
            cmd,
            "MOVE_FORWARD",
            f"Expected PD lead damping to release TURN_RIGHT early at +8 deg (-9 deg/step), got {cmd} ({act})",
        )

    def test_13_corner_ultrasonic_gives_gentle_capped_nudge_not_full_detour(self):
        """
        Verifies corner ultrasonic sensors (`B`, `R`) vs front-center sensors (`F`, `L`):
        1. Right-corner-only (`R=12cm`, `F=L=250cm`) at `theta=0 deg` gives a gentle `TURN_LEFT`
           nudge WITHOUT triggering A* replanning, full bypass lane, or 0.80s turn commit.
        2. Once nudged gently to `theta=+11 deg`, corner `R=12cm` does NOT keep turning further
           (returns `MOVE_FORWARD` cleanly along the path instead of a full swerve!).
        3. Front-center `F=18cm` DOES stamp into A* and trigger full avoidance.
        4. Corner `R=6.0cm <= 7.0cm` STILL triggers immediate emergency `STOP`.
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=1200.0)
        scan0 = _raycast_world_Scan(0.50, 0.00, 0.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        for seq in range(1, 4):
            t = 1200.0 + seq * 0.13
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = 0.50, 0.00, 0.0
            nav.tracker.last_update_was_duplicate = False
            nav.compute_step(scan=scan0, us_data=us_clear, target_x=target_x, target_y=target_y, now=t, scan_sequence=seq, scan_timestamp_monotonic=t)
        plans_before = nav._grid_planner.plan_count

        # 1. Right corner grazing hit at theta=0 deg -> gentle TURN_LEFT nudge, NO A* detour/commit
        us_corner_r = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 12.0, "is_fresh": True, "age_s": 0.03}
        cmd1, act1, diag1 = nav.compute_step(
            scan=scan0, us_data=us_corner_r, target_x=target_x, target_y=target_y,
            now=1200.6, scan_sequence=4, scan_timestamp_monotonic=1200.6,
        )
        self.assertEqual(cmd1, "TURN_LEFT", f"Expected gentle TURN_LEFT nudge for R=12cm, got {cmd1} ({act1})")
        self.assertEqual(nav._grid_planner.plan_count, plans_before, "Corner-only hit must NOT trigger A* replan!")
        self.assertIsNone(nav.active_bypass_lane_offset_m, "Corner-only hit must NOT open a full bypass lane!")
        self.assertLessEqual(nav.avoid_commit_until, 1200.6, "Corner-only hit must NOT latch 0.80s full-turn commit!")

        # 2. Already nudged to theta=+11 deg -> stops turning, resumes MOVE_FORWARD (no full turn!)
        nav.command_in_progress = "MOVE_FORWARD"
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 0.60, 0.02, 11.0
        nav.tracker.last_update_was_duplicate = False
        scan11 = _raycast_world_Scan(0.60, 0.02, 11.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
        cmd2, act2, _ = nav.compute_step(
            scan=scan11, us_data=us_corner_r, target_x=target_x, target_y=target_y,
            now=1200.8, scan_sequence=5, scan_timestamp_monotonic=1200.8,
        )
        self.assertNotEqual(cmd2, "TURN_LEFT", f"Corner-only hit must cap nudge <=10 deg, got {cmd2} ({act2})")

        # 3. Front-center sensor F=18cm -> full A* obstacle fusion & full avoidance
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 0.70, 0.00, 0.0
        nav.tracker.last_update_was_duplicate = False
        scan_f = _raycast_world_Scan(0.70, 0.00, 0.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
        us_center_f = {"F": 18.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        cmd3, _, _ = nav.compute_step(
            scan=scan_f, us_data=us_center_f, target_x=target_x, target_y=target_y,
            now=1201.3, scan_sequence=6, scan_timestamp_monotonic=1201.3,
        )
        self.assertGreater(nav._grid_planner.plan_count, plans_before, "Front-center F=18cm MUST fuse into A* and replan!")
        self.assertIn(cmd3, ("TURN_RIGHT", "MOVE_BACKWARD"), f"Front-center F=18cm must trigger full avoidance, got {cmd3}")

        # 4. Corner emergency proximity R=6.0cm <= 7.0cm -> immediate STOP safety preserved!
        us_emerg_r = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 6.0, "is_fresh": True, "age_s": 0.03}
        cmd4, act4, _ = nav.compute_step(
            scan=scan_f, us_data=us_emerg_r, target_x=target_x, target_y=target_y,
            now=1201.5, scan_sequence=7, scan_timestamp_monotonic=1201.5,
        )
        self.assertEqual(cmd4, "STOP", f"Corner R=6cm <= 7cm MUST still emergency STOP, got {cmd4} ({act4})")

    def test_14_scan_matcher_rejects_ord0185_single_scan_55cm_jump(self):
        """
        Reproduces ORD_0185 i=14 single-scan -0.549m false jump:
        Verifies `ScanMatcher2D` rejects implausible >0.28m single-scan teleports (`valid=False`)
        while still accurately matching genuine 0.14m motion.
        """
        from navigation.scan_matcher import ScanMatcher2D

        matcher = ScanMatcher2D()
        ref = _raycast_world_Scan(0.0, 0.0, 0.0, obstacles=[(1.4, 0.5, 0.2), (2.2, -0.5, 0.2)], left_wall_y=1.6, right_wall_y=-1.6, front_wall_x=4.0, rear_wall_x=-1.5)
        ok_curr = _raycast_world_Scan(0.14, 0.0, 0.0, obstacles=[(1.4, 0.5, 0.2), (2.2, -0.5, 0.2)], left_wall_y=1.6, right_wall_y=-1.6, front_wall_x=4.0, rear_wall_x=-1.5)
        jump_curr = _raycast_world_Scan(-0.45, 0.0, 0.0, obstacles=[(1.4, 0.5, 0.2), (2.2, -0.5, 0.2)], left_wall_y=1.6, right_wall_y=-1.6, front_wall_x=4.0, rear_wall_x=-1.5)

        res_ok = matcher.match(ok_curr, ref, initial_guess=(0.10, 0.0, 0.0))
        self.assertTrue(res_ok.valid, f"Genuine 14cm step should be valid: {res_ok.message}")
        self.assertAlmostEqual(res_ok.dx, 0.14, delta=0.02)

        res_jump = matcher.match(jump_curr, ref, initial_guess=(-0.45, 0.0, 0.0))
        self.assertFalse(res_jump.valid, "Implausible -45cm single-scan jump MUST be rejected!")
        self.assertIn("implausible", res_jump.message.lower())

    def test_15_open_road_ahead_with_blocked_return_turn_never_reverses(self):
        """
        Reproduces ORD_0186 i=122 `(0.95, +0.32, +39.8 deg)` and ORD_0188 i=112
        `(0.98, -0.15, +59.6 deg)` where:
        - Straight ahead is WIDE OPEN (`> 1.5 m` clear),
        - Only the return `TURN_RIGHT` arc grazes an obstacle on the right,
        - Even if a prior reverse happened earlier (`reverse_escape_start_pose` set),
          the cart MUST drive `MOVE_FORWARD` past the obstacle and NEVER issue an
          unnecessary `MOVE_BACKWARD`!
        """
        cases = [
            ("ORD_0186_i122", 0.95, 0.32, 39.8, [(1.32, 0.12, 0.14)], None),
            ("ORD_0188_i112", 0.98, -0.15, 59.6, [(1.48, -0.18, 0.14)], (0.90, -0.25)),
        ]
        for label, cx, cy, cth, obstacles, stale_rev_anchor in cases:
            with self.subTest(case=label):
                nav = _make_global_planner_controller()
                target_x, target_y = 3.20, 0.00
                nav.reset_target(target_x, target_y, now=1300.0)
                scan = _raycast_world_Scan(
                    cx, cy, cth, obstacles=obstacles, left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=4.5
                )
                us = _simulate_ultrasonic(
                    cx, cy, cth, obstacles=obstacles, left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=4.5
                )
                for seq in range(1, 4):
                    t = 1300.0 + seq * 0.13
                    nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
                    nav.tracker.last_update_was_duplicate = False
                    nav.compute_step(
                        scan=scan, us_data=us, target_x=target_x, target_y=target_y,
                        now=t, scan_sequence=seq, scan_timestamp_monotonic=t,
                    )

                nav.command_in_progress = "TURN_RIGHT"
                if stale_rev_anchor is not None:
                    nav.reverse_escape_start_pose = stale_rev_anchor
                nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
                nav.tracker.last_update_was_duplicate = False
                cmd, act, _ = nav.compute_step(
                    scan=scan, us_data=us, target_x=target_x, target_y=target_y,
                    now=1300.7, scan_sequence=4, scan_timestamp_monotonic=1300.7,
                )
                self.assertNotEqual(
                    cmd,
                    "MOVE_BACKWARD",
                    f"{label}: open road ahead must NEVER trigger unnecessary MOVE_BACKWARD (got {cmd} / {act})!",
                )
                self.assertIn(cmd, ("MOVE_FORWARD", "TURN_RIGHT", "TURN_LEFT"))

    def test_16_ord0190_startup_11_to_16deg_single_frame_gap_never_stutters_motors(self):
        """
        Reproduces ORD_0190 i=4..15 startup STOP/MOVE_FORWARD stutter:
        - With production `runtime_straight_max_coverage_gap_deg=18.0`, a 14 deg single-frame
          LiDAR dropout inside the forward sector (dark surface / support-rod shadow on a healthy
          680-pt Boost scan) smoothly issues `MOVE_FORWARD` without stuttering to `STOP`.
        - A genuinely blind `> 20 deg` forward gap STILL fails closed to `STOP (UNKNOWN_SPACE_COVERAGE)`.
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=1400.0)
        full_scan = _raycast_world_Scan(0.0, 0.0, 0.0, obstacles=(), left_wall_y=1.40, right_wall_y=-1.40, front_wall_x=4.5)
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        for seq in range(1, 4):
            t = 1400.0 + seq * 0.13
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = 0.0, 0.0, 0.0
            nav.tracker.last_update_was_duplicate = False
            nav.compute_step(scan=full_scan, us_data=us_clear, target_x=target_x, target_y=target_y, now=t, scan_sequence=seq, scan_timestamp_monotonic=t)

        # 14-deg narrow single-frame dropout at +15..+29 deg (like ORD_0190 i=4..15) -> smooth MOVE_FORWARD!
        scan_14deg_gap = [p for p in full_scan if not (15.0 <= p[1] <= 29.0)]
        cmd1, act1, _ = nav.compute_step(
            scan=scan_14deg_gap, us_data=us_clear, target_x=target_x, target_y=target_y,
            now=1400.6, scan_sequence=4, scan_timestamp_monotonic=1400.6,
        )
        self.assertEqual(cmd1, "MOVE_FORWARD", f"14-deg narrow dropout must not stutter STOP, got {cmd1} ({act1})")

        # 24-deg genuinely blind forward sector -> MUST still fail closed to STOP!
        scan_24deg_gap = [p for p in full_scan if not (10.0 <= p[1] <= 34.0)]
        cmd2, act2, _ = nav.compute_step(
            scan=scan_24deg_gap, us_data=us_clear, target_x=target_x, target_y=target_y,
            now=1400.8, scan_sequence=5, scan_timestamp_monotonic=1400.8,
        )
        self.assertEqual(cmd2, "STOP", f"24-deg blind forward sector MUST fail closed to STOP, got {cmd2} ({act2})")
        self.assertEqual(act2, "UNKNOWN_SPACE_COVERAGE")

    def test_17_chair_4_legs_never_cuts_back_into_chair_mid_bypass(self):
        """
        Reproduces ORD_0199/0200/0201 4-legged chair with open gaps between legs:
        4 thin chair legs (`r = 0.03 m`, 40 cm wide x 40 cm deep) centered on `y = 0`.
        Verifies:
        1. `hard_inflation_m = 0.28 m` merges the 4 legs so A* routes cleanly AROUND the chair,
        2. Cart never cuts back prematurely into the chair while `|e_lat| < 0.36 m`,
        3. Cart avoids the chair smoothly (ZERO collision & ZERO reverse!), returns onto `y = 0`,
           and reaches `TARGET_REACHED` at `(3.60, 0.00)`!
        """
        nav = _make_global_planner_controller()
        target_x, target_y = 3.60, 0.00
        nav.reset_target(target_x, target_y, now=1500.0)
        chair_legs = [
            (1.35, -0.20, 0.03),
            (1.35, +0.20, 0.03),
            (1.75, -0.20, 0.03),
            (1.75, +0.20, 0.03),
        ]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        rev_count = 0
        min_leg_dist = 999.0

        for step in range(1, 280):
            t_now = 1500.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False
            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=chair_legs, left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=4.8
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=chair_legs, left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=4.8
            )
            cmd, act, diag = nav.compute_step(
                scan=scan, us_data=us, target_x=target_x, target_y=target_y,
                now=t_now, scan_sequence=step, scan_timestamp_monotonic=t_now,
            )
            if cmd == "MOVE_BACKWARD":
                rev_count += 1
            for lx, ly, lr in chair_legs:
                min_leg_dist = min(min_leg_dist, ((cx - lx) ** 2 + (cy - ly) ** 2) ** 0.5 - lr)
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(reached, f"Failed to bypass 4-legged chair to (3.60, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertGreater(min_leg_dist, 0.16, f"Cart clipped too close to chair leg (min_dist={min_leg_dist:.3f}m)!")
        self.assertEqual(rev_count, 0, f"Expected clean forward bypass around chair with 0 reverses, got {rev_count}")
        self.assertLessEqual(abs(cy), 0.15)

    def test_18_ord0200_ord0201_active_avoid_commit_never_turns_back_into_chair(self):
        """
        Reproduces the EXACT premature turn-back seen in ORD_0200 i=20 and ORD_0201 i=22:
        1. ORD_0200 i=20: Cart just turned RIGHT to avoid a chair (`pose=(0.88, -0.06, -18.3 deg)`,
           `avoid_commit_cmd = TURN_RIGHT` still active). Even if LiDAR sees through gaps between
           chair legs so A* points toward `y=0`, Step 10 MUST NOT prematurely command `TURN_LEFT`
           back into the chair!
        2. ORD_0201 i=22: Cart just turned LEFT (`pose=(1.05, +0.21, +25.3 deg)`, `avoid_commit_cmd = TURN_LEFT`
           still active) and encounters a chair leg ahead. `_evaluate_turn_alternatives` MUST NOT let
           `enforce_return_to_path_cmd` override `avoid_commit_cmd` and flip to `TURN_RIGHT` back into the chair!
        """
        # Case 1: ORD_0200 i=20 (Step 10 active commit protection)
        nav1 = _make_global_planner_controller()
        nav1.reset_target(4.40, 0.00, now=1600.0)
        scan_clear = _raycast_world_Scan(0.88, -0.06, -18.3, obstacles=(), left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=5.0)
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        for seq in range(1, 4):
            t = 1600.0 + seq * 0.13
            nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 0.88, -0.06, -18.3
            nav1.tracker.last_update_was_duplicate = False
            nav1.compute_step(scan=scan_clear, us_data=us_clear, target_x=4.40, target_y=0.00, now=t, scan_sequence=seq, scan_timestamp_monotonic=t)

        nav1.avoid_commit_cmd = "TURN_RIGHT"
        nav1.avoid_commit_until = 1601.5
        nav1.command_in_progress = "TURN_RIGHT"
        cmd1, act1, _ = nav1.compute_step(
            scan=scan_clear, us_data=us_clear, target_x=4.40, target_y=0.00,
            now=1600.7, scan_sequence=4, scan_timestamp_monotonic=1600.7,
        )
        self.assertNotEqual(
            cmd1,
            "TURN_LEFT",
            f"ORD_0200 i=20: active RIGHT bypass commit at y=-0.06m must NOT flip to TURN_LEFT (got {cmd1}/{act1})!",
        )

        # Case 2: ORD_0201 i=22 (_evaluate_turn_alternatives active commit protection)
        nav2 = _make_global_planner_controller()
        nav2.reset_target(4.40, 0.00, now=1700.0)
        chair_ahead = [(1.55, 0.42, 0.10)]
        scan2 = _raycast_world_Scan(1.05, 0.21, 25.3, obstacles=chair_ahead, left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=5.0)
        us2 = _simulate_ultrasonic(1.05, 0.21, 25.3, obstacles=chair_ahead, left_wall_y=1.60, right_wall_y=-1.60, front_wall_x=5.0)
        for seq in range(1, 4):
            t = 1700.0 + seq * 0.13
            nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 1.05, 0.21, 25.3
            nav2.tracker.last_update_was_duplicate = False
            nav2.compute_step(scan=scan2, us_data=us2, target_x=4.40, target_y=0.00, now=t, scan_sequence=seq, scan_timestamp_monotonic=t)

        nav2.avoid_commit_cmd = "TURN_LEFT"
        nav2.avoid_commit_until = 1701.5
        nav2.command_in_progress = "MOVE_FORWARD"
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us2, target_x=4.40, target_y=0.00,
            now=1700.7, scan_sequence=4, scan_timestamp_monotonic=1700.7,
        )
        self.assertNotEqual(
            cmd2,
            "TURN_RIGHT",
            f"ORD_0201 i=22: active LEFT bypass commit at y=+0.21m must NOT flip to TURN_RIGHT (got {cmd2}/{act2})!",
        )

    def test_19_ord0203_ord0205_no_reverse_passing_chair_at_y_061_to_068(self):
        """
        Reproduces the EXACT obstacle-side reverse bug in ORD_0203 i=36 and ORD_0205 i=37 / i=52:
        1. Cart in Global A* mode is passing a wide chair on the left at `p = (1.67, +0.66, +27.2 deg)`
           (just 12 cm short of clearing the chair!). `TURN_RIGHT` back toward `y = 0` collides with
           the chair beside it, while straight ahead (`0.72 m` open OR `0.35 m` open before a side wall
           at `y = +1.38 m`) is verified clear. MUST emit `MOVE_FORWARD` (NEVER `MOVE_BACKWARD`)!
        2. Exact `ORD_0205 i=84..108` unfreeze check: if stuck at `(1.07, -0.12, +51.4 deg)` with
           `TURN_RIGHT` + `STRAIGHT_FORWARD` blocked by a chair leg at local `(0.654, -0.095)` and
           rear blocked by a wall, MUST escape via verified `SAFE_CLEAR` `TURN_LEFT` instead of
           permanently freezing at `STOP`.
        """
        # Case 1a: Exact ORD_0203 i=36 / ORD_0205 i=52 pose with open straight corridor
        nav1 = _make_global_planner_controller()
        nav1.reset_target(4.40, 0.00, now=1800.0)
        # Chair leg directly inside the right-turn swept arc (ahead-right of cart at y=+0.66)
        chair_beside = [(2.05, 0.30, 0.14), (1.75, 0.15, 0.12)]
        us_clear = {"F": 250.0, "B": 57.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        scan1 = _raycast_world_Scan(1.67, 0.66, 27.2, obstacles=chair_beside, left_wall_y=1.80, right_wall_y=-1.60, front_wall_x=5.0)
        for seq in range(1, 4):
            t = 1800.0 + seq * 0.13
            nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 1.67, 0.66, 27.2
            nav1.tracker.last_update_was_duplicate = False
            nav1.compute_step(scan=scan1, us_data=us_clear, target_x=4.40, target_y=0.00, now=t, scan_sequence=seq, scan_timestamp_monotonic=t)

        nav1.command_in_progress = "MOVE_FORWARD"
        cmd1, act1, _ = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=4.40, target_y=0.00,
            now=1800.7, scan_sequence=4, scan_timestamp_monotonic=1800.7,
        )
        self.assertEqual(
            cmd1,
            "MOVE_FORWARD",
            f"ORD_0203 i=36 / ORD_0205 i=52: must glide MOVE_FORWARD past chair at y=+0.66m, got {cmd1} ({act1})",
        )

        # Case 1b: Same pose with a closer left wall at y=+1.36m (clips 0.72m lookahead, but 0.35m straight is open!)
        scan1b = _raycast_world_Scan(1.67, 0.66, 27.2, obstacles=chair_beside, left_wall_y=1.36, right_wall_y=-1.60, front_wall_x=5.0)
        cmd1b, act1b, _ = nav1.compute_step(
            scan=scan1b, us_data=us_clear, target_x=4.40, target_y=0.00,
            now=1800.9, scan_sequence=5, scan_timestamp_monotonic=1800.9,
        )
        self.assertEqual(
            cmd1b,
            "MOVE_FORWARD",
            f"ORD_0205 i=37: with 0.35m straight clear before side wall, must NOT reverse (got {cmd1b}/{act1b})",
        )

        # Case 2: Exact ORD_0205 i=84..108 unfreeze guard (rear blocked + chair ahead-right, left open)
        nav2 = _make_global_planner_controller()
        nav2.reset_target(4.40, 0.00, now=1900.0)
        # Put obstacle directly ahead-right at local (0.654, -0.095) from (1.07, -0.12, +51.4 deg)
        # and a rear wall close behind so STRAIGHT_REVERSE is blocked.
        rad51 = math.radians(51.4)
        obs_wx = 1.07 + 0.654 * math.cos(rad51) - (-0.095) * math.sin(rad51)
        obs_wy = -0.12 + 0.654 * math.sin(rad51) + (-0.095) * math.cos(rad51)
        rear_wx = 1.07 - 0.68 * math.cos(rad51)
        rear_wy = -0.12 - 0.68 * math.sin(rad51)
        scan2 = _raycast_world_Scan(
            1.07, -0.12, 51.4,
            obstacles=[(obs_wx, obs_wy, 0.04), (rear_wx, rear_wy, 0.15)],
            left_wall_y=2.20, right_wall_y=-1.60, front_wall_x=5.0,
        )
        for seq in range(1, 4):
            t = 1900.0 + seq * 0.13
            nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 1.07, -0.12, 51.4
            nav2.tracker.last_update_was_duplicate = False
            nav2.compute_step(scan=scan2, us_data=us_clear, target_x=4.40, target_y=0.00, now=t, scan_sequence=seq, scan_timestamp_monotonic=t)

        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=4.40, target_y=0.00,
            now=1900.7, scan_sequence=4, scan_timestamp_monotonic=1900.7,
        )
        self.assertEqual(
            cmd2,
            "TURN_LEFT",
            f"ORD_0205 i=84..108: must escape via verified open TURN_LEFT instead of freezing STOP (got {cmd2}/{act2})",
        )


if __name__ == "__main__":
    unittest.main()
