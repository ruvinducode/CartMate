#!/usr/bin/env python3
"""
Stage 3 (P2) Offline Verification Tests — MQTT Target Immutability & Non-Authoritative Hint
===========================================================================================
Strictly offline tests (zero hardware access):
1. Dense off-axis LiDAR points within 0.75m of (1.80, 0.00) (reproducing ORD_0122's
   (2.20, -0.55) / 2.268m shift) must NEVER overwrite the active navigation target.
2. Shelf-alignment centroid information is still computed and returned as a separate
   non-authoritative hint (`authoritative=False`, `hint_x`, `hint_y`).
3. Multi-cycle closed-loop navigation with dense shifting LiDAR clusters keeps
   `target_x`, `target_y`, `dist_to_target`, and `angle_err_deg` anchored strictly to
   the original immutable MQTT destination.
4. Non-SHELF waypoints and post-arrival frozen targets preserve the original destination.
5. `format_navigation_diagnostics` always displays the immutable MQTT target and
   renders any confirmed LiDAR cluster separately as a non-authoritative `[Hint=(...)]`.
"""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import main
from navigation.lidar_mapper import LidarMapper
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from tests.test_basic_autonomous_navigation import make_room_scan


def _healthy_us() -> dict:
    return {
        "F": 250.0,
        "B": 250.0,
        "L": 250.0,
        "R": 250.0,
        "is_fresh": True,
        "age_s": 0.05,
    }


def _make_controller() -> NavigationController:
    return NavigationController(
        path_planner=PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0),
        obstacle_detector=ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0),
        odometry_tracker=LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0),
    )


def _polar_point(x_m: float, y_m: float):
    r_mm = math.hypot(x_m, y_m) * 1000.0
    ang_deg = (math.degrees(math.atan2(y_m, x_m)) + 360.0) % 360.0
    return (15, ang_deg, r_mm)


class TestStage3P2TargetImmutability(unittest.TestCase):
    """Offline P2 tests ensuring MQTT destination immutability against LiDAR centroid drift."""

    def test_01_dense_off_axis_lidar_cluster_cannot_overwrite_mqtt_target(self):
        """
        Reproduces the ORD_0122 defect where wall/furniture points near (2.20, -0.55)
        (0.68 m from SHELF_A=(1.80, 0.00)) previously shifted active Target to (2.20, -0.55)
        and Dist from 1.80m to 2.268m.
        """
        mapper = LidarMapper(map_range_m=6.0)
        nav = _make_controller()

        # Populate a dense cluster centered around (2.20, -0.55) (within 0.75m search_radius)
        cluster_pts = [
            _polar_point(2.15 + 0.05 * i, -0.60 + 0.05 * j)
            for i in range(3)
            for j in range(3)
        ]
        mapper.update_scan(cluster_pts, {"x": 0.0, "y": 0.0, "theta": 0.0})

        eff_x, eff_y, hint = main.resolve_navigation_target_and_shelf_hint(
            target_x=1.80,
            target_y=0.00,
            shelf_id="SHELF_A",
            lidar_mapper=mapper,
            nav_controller=nav,
        )

        # Active navigation target MUST remain strictly immutable at MQTT (1.80, 0.00)
        self.assertEqual(eff_x, 1.80)
        self.assertEqual(eff_y, 0.00)

        # Separate non-authoritative hint MUST still capture the observed cluster
        self.assertTrue(hint["confirmed"])
        self.assertFalse(hint["authoritative"])
        self.assertEqual(hint["original_x"], 1.80)
        self.assertEqual(hint["original_y"], 0.00)
        self.assertAlmostEqual(hint["hint_x"], 2.20, delta=0.06)
        self.assertAlmostEqual(hint["hint_y"], -0.55, delta=0.06)
        self.assertGreaterEqual(hint["pts_count"], 4)

    def test_02_closed_loop_navigation_target_remains_fixed_across_shifting_lidar_clouds(self):
        """
        Across multiple cycles with shifting nearby LiDAR clusters (as observed in ORD_0122),
        NavigationController must always steer toward immutable (1.80, 0.00) with zero off-axis drift.
        """
        mapper = LidarMapper(map_range_m=6.0)
        nav = _make_controller()
        nav.reset_target(1.80, 0.00, now=10.0)
        us = _healthy_us()
        base_room = make_room_scan(cart_x=0.0, cart_y=0.0)

        # Simulate shifting nearby clusters at 5 different positions inside the 0.75m search circle
        offsets = [
            (2.20, -0.55),
            (2.10, -0.50),
            (2.00, -0.45),
            (1.90, +0.40),
            (1.65, -0.35),
        ]
        for step, (cx, cy) in enumerate(offsets, start=1):
            cluster = [
                _polar_point(cx + 0.06 * i, cy + 0.06 * j)
                for i in (-1, 0, 1)
                for j in (-1, 0, 1)
            ]
            mapper.history.clear()
            mapper.update_scan(cluster, {"x": 0.0, "y": 0.0, "theta": 0.0})

            eff_x, eff_y, hint = main.resolve_navigation_target_and_shelf_hint(
                target_x=1.80,
                target_y=0.00,
                shelf_id="SHELF_A",
                lidar_mapper=mapper,
                nav_controller=nav,
            )
            self.assertEqual((eff_x, eff_y), (1.80, 0.00))
            self.assertFalse(hint["authoritative"])

            cmd, act, diag = nav.compute_step(
                scan=base_room,
                us_data=us,
                target_x=eff_x,
                target_y=eff_y,
                now=10.0 + step * 0.15,
                scan_sequence=step,
            )
            self.assertEqual(cmd, "MOVE_FORWARD")
            self.assertEqual(act, "DRIVING_FORWARD")
            self.assertEqual(diag["target_x"], 1.80)
            self.assertEqual(diag["target_y"], 0.00)
            self.assertAlmostEqual(diag["dist_to_target"], 1.80, delta=0.001)
            self.assertAlmostEqual(diag["angle_err_deg"], 0.0, delta=0.1)

    def test_03_non_shelf_target_and_frozen_arrival_preserve_original_destination(self):
        mapper = LidarMapper(map_range_m=6.0)
        nav = _make_controller()
        cluster_pts = [_polar_point(2.20 + 0.05 * i, -0.55 + 0.05 * j) for i in range(3) for j in range(3)]
        mapper.update_scan(cluster_pts, {"x": 0.0, "y": 0.0, "theta": 0.0})

        # Non-SHELF waypoint
        ex, ey, hint = main.resolve_navigation_target_and_shelf_hint(
            target_x=1.80,
            target_y=0.00,
            shelf_id="CHECKOUT",
            lidar_mapper=mapper,
            nav_controller=nav,
        )
        self.assertEqual((ex, ey), (1.80, 0.00))
        self.assertFalse(hint["confirmed"])
        self.assertFalse(hint["authoritative"])
        self.assertIsNone(hint["hint_x"])

        # Arrival reached freezes original MQTT target cleanly
        nav.arrival_reached = True
        nav.frozen_target_x = 1.80
        nav.frozen_target_y = 0.00
        fx, fy, fhint = main.resolve_navigation_target_and_shelf_hint(
            target_x=1.80,
            target_y=0.00,
            shelf_id="SHELF_A",
            lidar_mapper=mapper,
            nav_controller=nav,
        )
        self.assertEqual((fx, fy), (1.80, 0.00))
        self.assertTrue(fhint["confirmed"])
        self.assertFalse(fhint["authoritative"])

    def test_04_diagnostic_formatter_displays_immutable_target_and_separate_hint(self):
        nav = _make_controller()
        nav.reset_target(1.80, 0.00, now=10.0)
        cmd, act, diag = nav.compute_step(
            scan=make_room_scan(),
            us_data=_healthy_us(),
            target_x=1.80,
            target_y=0.00,
            now=10.1,
            scan_sequence=1,
        )
        hint = {
            "shelf_id": "SHELF_A",
            "x": 2.20,
            "y": -0.55,
            "hint_x": 2.20,
            "hint_y": -0.55,
            "original_x": 1.80,
            "original_y": 0.00,
            "confirmed": True,
            "authoritative": False,
            "pts_count": 9,
        }
        line = main.format_navigation_diagnostics(
            wp_index=0,
            total_waypoints=1,
            shelf_id="SHELF_A",
            confirmed=True,
            eff_target_x=1.80,
            eff_target_y=0.00,
            cmd=cmd,
            current_action=act,
            ack="ACK: EXECUTING_MOVE_FORWARD",
            diag=diag,
            scan_pts=160,
            shelf_hint=hint,
        )
        self.assertIn("Target=(1.80m,0.00m)", line)
        self.assertIn("[Hint=(2.20m,-0.55m)]", line)
        self.assertNotIn("Target=(2.20m,-0.55m)", line)


if __name__ == "__main__":
    unittest.main()
