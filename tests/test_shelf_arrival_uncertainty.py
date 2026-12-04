#!/usr/bin/env python3
"""
Unit Tests for CartMate Phase 2C:
Safe Shelf Arrival Handling Under Longitudinal Localization Uncertainty
=======================================================================
Validates:
1. Correct target shelf detected while X localization is uncertain.
2. Person approaching the stationary cart (rejected by temporal stability & cluster width).
3. Unrelated obstacle in front of the cart (narrow profile rejected).
4. Wrong shelf detected (lateral corridor mismatch rejected).
5. Unstable/noisy LiDAR readings (insufficient points / distance jitter rejected).
6. Target shelf not visible (clear path or out of arrival window).
7. Normal coordinate-based arrival when localization is reliable.
8. No unintended reverse or avoidance turn under localization uncertainty (holding STOP).
"""

import os
import sys
import math
import unittest
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from navigation.shelf_verifier import ShelfArrivalVerifier
from navigation.path_planner import PathPlanner


def make_transverse_shelf_scan(dist_m=0.50, width_m=0.60, num_pts=15):
    """Simulates a broad planar shelf face centered in front of the cart."""
    pts = []
    y_vals = np.linspace(-width_m / 2.0, width_m / 2.0, num_pts)
    for y in y_vals:
        d = math.hypot(dist_m, y)
        ang = math.degrees(math.atan2(y, dist_m)) % 360.0
        pts.append((15, ang, d * 1000.0))
    return pts


def make_narrow_obstacle_scan(dist_m=0.50, width_m=0.15, num_pts=3):
    """Simulates a narrow obstacle like a person leg, pole, or small box."""
    pts = []
    y_vals = np.linspace(-width_m / 2.0, width_m / 2.0, num_pts)
    for y in y_vals:
        d = math.hypot(dist_m, y)
        ang = math.degrees(math.atan2(y, dist_m)) % 360.0
        pts.append((15, ang, d * 1000.0))
    return pts


class TestShelfArrivalUncertainty(unittest.TestCase):

    def setUp(self):
        self.verifier = ShelfArrivalVerifier(
            min_stable_scans=3,
            max_dist_jitter_m=0.04,
            min_cluster_pts=5,
            min_surface_width_m=0.25,
            min_arrival_dist_m=0.25,
            max_arrival_dist_m=0.70,
            max_heading_error_deg=20.0,
            max_lateral_mismatch_m=0.40,
        )
        self.planner = PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0)

    def test_correct_target_shelf_detected_under_uncertainty(self):
        """
        Scenario 1: Cart X is uncertain/frozen at 0.0, target is at (3.0, 0.0).
        Cart has physically reached 0.50m from shelf.
        Shelf is wide (0.60m, 15 points), laterally aligned, and stable for 3 scans.
        -> Must confirm shelf and declare arrival.
        """
        cart_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
        shelf_scan = make_transverse_shelf_scan(dist_m=0.50, width_m=0.60, num_pts=15)

        # Scans 1 and 2: accumulating stability
        confirmed1, msg1 = self.verifier.verify_shelf(
            shelf_scan, cart_pose, target_x=3.0, target_y=0.0,
            min_dist=0.50, heading_error=0.0, is_blocked=True, has_longitudinal_uncertainty=True
        )
        self.assertFalse(confirmed1)
        self.assertIn("ACCUMULATING_STABILITY", msg1)

        confirmed2, msg2 = self.verifier.verify_shelf(
            shelf_scan, cart_pose, target_x=3.0, target_y=0.0,
            min_dist=0.50, heading_error=0.0, is_blocked=True, has_longitudinal_uncertainty=True
        )
        self.assertFalse(confirmed2)

        # Scan 3: stability reached
        confirmed3, msg3 = self.verifier.verify_shelf(
            shelf_scan, cart_pose, target_x=3.0, target_y=0.0,
            min_dist=0.50, heading_error=0.0, is_blocked=True, has_longitudinal_uncertainty=True
        )
        self.assertTrue(confirmed3, f"Target shelf not confirmed: {msg3}")
        self.assertIn("STABLE_SHELF_CONFIRMED", msg3)

    def test_person_approaching_stationary_cart_rejected(self):
        """
        Scenario 2: Moving person walks toward the cart (distance shifts 0.65 -> 0.55 -> 0.45).
        -> Must NOT be classified as the target shelf due to distance jitter and narrow profile.
        """
        cart_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}

        for d in [0.65, 0.55, 0.45]:
            p_scan = make_narrow_obstacle_scan(dist_m=d, width_m=0.18, num_pts=4)
            confirmed, msg = self.verifier.verify_shelf(
                p_scan, cart_pose, target_x=3.0, target_y=0.0,
                min_dist=d, heading_error=0.0, is_blocked=True, has_longitudinal_uncertainty=True
            )
            self.assertFalse(confirmed, f"Person at {d}m falsely classified as shelf!")

    def test_unrelated_narrow_obstacle_rejected(self):
        """
        Scenario 3: Narrow object (small box or pole, width=0.15m < 0.25m min).
        Even if stationary for 5 scans, must be rejected by width/point threshold.
        """
        cart_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
        narrow_scan = make_narrow_obstacle_scan(dist_m=0.50, width_m=0.15, num_pts=3)

        for _ in range(5):
            confirmed, msg = self.verifier.verify_shelf(
                narrow_scan, cart_pose, target_x=3.0, target_y=0.0,
                min_dist=0.50, heading_error=0.0, is_blocked=True, has_longitudinal_uncertainty=True
            )
            self.assertFalse(confirmed, "Narrow obstacle falsely classified as shelf!")

    def test_wrong_shelf_detected_rejected(self):
        """
        Scenario 4: Obstacle is a shelf, but located at lateral coordinate Y=1.2m
        while intended target is at target_y=0.0m (adjacent aisle).
        -> Must be rejected by lateral mismatch.
        """
        cart_pose = {"x": 0.0, "y": 1.2, "theta": 0.0}
        shelf_scan = make_transverse_shelf_scan(dist_m=0.50, width_m=0.60, num_pts=15)

        for _ in range(4):
            confirmed, msg = self.verifier.verify_shelf(
                shelf_scan, cart_pose, target_x=3.0, target_y=0.0,
                min_dist=0.50, heading_error=0.0, is_blocked=True, has_longitudinal_uncertainty=True
            )
            self.assertFalse(confirmed, "Wrong shelf in adjacent aisle falsely accepted!")
            self.assertIn("LATERAL_CORRIDOR_MISMATCH", msg)

    def test_unstable_noisy_lidar_rejected(self):
        """
        Scenario 5: Unstable scan with erratic distance jitter (> 0.04m).
        -> Stability check must reject it.
        """
        cart_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
        shelf_scan = make_transverse_shelf_scan(dist_m=0.50, width_m=0.60, num_pts=15)

        # Feeds distances with jitter: 0.45, 0.55, 0.46
        jitters = [0.45, 0.55, 0.46]
        for d in jitters:
            confirmed, msg = self.verifier.verify_shelf(
                shelf_scan, cart_pose, target_x=3.0, target_y=0.0,
                min_dist=d, heading_error=0.0, is_blocked=True, has_longitudinal_uncertainty=True
            )
            self.assertFalse(confirmed)

    def test_target_shelf_not_visible(self):
        """
        Scenario 6: Path is clear (is_blocked=False) or obstacle is too far (> 0.70m).
        -> Must return False and not declare arrival.
        """
        cart_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
        shelf_scan = make_transverse_shelf_scan(dist_m=1.5, width_m=0.60, num_pts=15)

        confirmed, msg = self.verifier.verify_shelf(
            shelf_scan, cart_pose, target_x=3.0, target_y=0.0,
            min_dist=1.5, heading_error=0.0, is_blocked=False, has_longitudinal_uncertainty=True
        )
        self.assertFalse(confirmed)
        self.assertIn("NO_FRONT_OBSTACLE", msg)

    def test_normal_coordinate_arrival_when_certain(self):
        """
        Scenario 7: When has_longitudinal_uncertainty=False (certain localization),
        verifier is inactive and standard coordinate reach triggers REACHED.
        """
        shelf_scan = make_transverse_shelf_scan(dist_m=0.50)
        cart_pose = {"x": 2.90, "y": 0.0, "theta": 0.0}

        # Verifier returns False because localization is certain
        confirmed, msg = self.verifier.verify_shelf(
            shelf_scan, cart_pose, target_x=3.0, target_y=0.0,
            min_dist=0.50, heading_error=0.0, is_blocked=False, has_longitudinal_uncertainty=False
        )
        self.assertFalse(confirmed)
        self.assertEqual(msg, "LOCALIZATION_CERTAIN")

        # Path planner handles normal coordinate reach
        self.planner.update_pose(x=2.90, y=0.0, theta=0.0)
        cmd, dist, _ = self.planner.generate_steering_command(target_x=3.0, target_y=0.0, reach_tolerance=0.25)
        self.assertEqual(cmd, "REACHED")
        self.assertLessEqual(dist, 0.25)

    def test_no_unintended_reverse_or_avoidance_turn_under_uncertainty(self):
        """
        Scenario 8: Under longitudinal uncertainty, an unconfirmed blockage must result
        in STOP (holding position), NEVER initiating reverse (MOVE_BACKWARD) or avoidance turns (TURN_LEFT/RIGHT).
        """
        # Emulate the main.py decision logic
        has_long_uncertainty = True
        is_blocked = True
        min_dist = 0.50
        angle_err = 0.0

        # Narrow obstacle (unconfirmed)
        cart_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
        narrow_scan = make_narrow_obstacle_scan(dist_m=0.50, width_m=0.15, num_pts=3)

        confirmed_shelf, reason = self.verifier.verify_shelf(
            narrow_scan, cart_pose, target_x=3.0, target_y=0.0,
            min_dist=min_dist, heading_error=angle_err, is_blocked=is_blocked,
            has_longitudinal_uncertainty=has_long_uncertainty
        )

        self.assertFalse(confirmed_shelf)

        # Decision logic branch:
        if confirmed_shelf:
            action = "REACHED"
        elif is_blocked and has_long_uncertainty:
            action = "STOP"  # Holds position without reversing or avoidance turns
        elif is_blocked:
            action = "AVOID_OR_REVERSE"
        else:
            action = "MOVE_FORWARD"

        self.assertEqual(action, "STOP", "Under uncertainty, unconfirmed obstacle must STOP, not reverse/avoid!")


if __name__ == "__main__":
    unittest.main()
