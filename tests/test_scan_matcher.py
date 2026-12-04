#!/usr/bin/env python3
"""
Unit Tests for CartMate 2D Point-to-Line ICP LiDAR Scan Matcher
==============================================================
Validates:
1. Static environment (zero movement).
2. Forward translation (+X).
3. Lateral translation (+Y).
4. Pure rotation (theta).
5. Forward curved movement with simultaneous translation and rotation.
6. Robustness against moving-object outliers (dynamic obstacles).
7. Insufficient points handling (empty / sparse scans).
8. Supermarket parallel-wall geometric degeneracy detection.
9. Raw RPLiDAR format (quality, angle_deg, distance_mm) processing.
"""

import os
import sys
import math
import unittest
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from navigation.scan_matcher import ScanMatcher2D, ScanMatchResult


def generate_synthetic_room(
    width: float = 4.0,
    length: float = 4.0,
    points_per_wall: int = 50,
) -> np.ndarray:
    """
    Generates a 2D rectangular room centered at (0, 0).
    Points ordered counter-clockwise around the perimeter.
    """
    hx = length / 2.0
    hy = width / 2.0

    # 4 walls: North (+Y), West (-X), South (-Y), East (+X)
    w_north = np.column_stack([np.linspace(-hx, hx, points_per_wall, endpoint=False), np.full(points_per_wall, hy)])
    w_east = np.column_stack([np.full(points_per_wall, hx), np.linspace(hy, -hy, points_per_wall, endpoint=False)])
    w_south = np.column_stack([np.linspace(hx, -hx, points_per_wall, endpoint=False), np.full(points_per_wall, -hy)])
    w_west = np.column_stack([np.full(points_per_wall, -hx), np.linspace(-hy, hy, points_per_wall, endpoint=False)])

    return np.vstack([w_north, w_east, w_south, w_west])


def cartesian_to_rplidar_format(points: np.ndarray, quality: int = 15) -> list:
    """
    Converts Cartesian (x, y) points into RPLiDAR tuples:
    (quality, angle_deg, distance_mm).
    Angle convention: 0° = +X, 90° = +Y, 180° = -X, 270° = -Y.
    """
    rplidar_scan = []
    for x, y in points:
        dist_m = math.hypot(x, y)
        angle_rad = math.atan2(y, x)
        angle_deg = math.degrees(angle_rad) % 360.0
        dist_mm = dist_m * 1000.0
        rplidar_scan.append((quality, angle_deg, dist_mm))

    # Sort by angle to mimic real RPLiDAR scan stream
    rplidar_scan.sort(key=lambda item: item[1])
    return rplidar_scan


def transform_robot_observation(
    world_points: np.ndarray,
    dx: float,
    dy: float,
    dtheta_deg: float,
) -> np.ndarray:
    """
    Simulates the scan observed by a robot that moved by (dx, dy) and rotated by dtheta_deg.
    World points observed in the new robot frame:
    p_robot = R(-dtheta) * (p_world - [dx, dy])
    """
    theta_rad = math.radians(dtheta_deg)
    c = math.cos(theta_rad)
    s = math.sin(theta_rad)
    # R(-theta) = [[c, s], [-s, c]]
    R_inv = np.array([[c, s], [-s, c]], dtype=np.float64)
    translated = world_points - np.array([dx, dy], dtype=np.float64)
    return translated @ R_inv.T


class TestScanMatcher2D(unittest.TestCase):

    def setUp(self):
        self.matcher = ScanMatcher2D(
            voxel_size=0.05,
            max_iterations=15,
            convergence_tol=1e-4,
            max_correspondence_dist=0.40,
            huber_delta=0.05,
            min_inliers=15,
            min_inlier_ratio=0.25,
            max_rmse=0.10,
        )
        self.room_points = generate_synthetic_room(width=4.0, length=4.0, points_per_wall=50)
        self.ref_scan = cartesian_to_rplidar_format(self.room_points)

    def test_static_zero_movement(self):
        """Test identical scans: displacement must be zero and valid=True."""
        cur_scan = list(self.ref_scan)
        res = self.matcher.match(cur_scan, self.ref_scan)

        self.assertTrue(res.valid, f"Match failed: {res.message}")
        self.assertAlmostEqual(res.dx, 0.0, delta=0.005)
        self.assertAlmostEqual(res.dy, 0.0, delta=0.005)
        self.assertAlmostEqual(res.dtheta_deg, 0.0, delta=0.1)
        self.assertLess(res.rmse, 0.01)
        self.assertGreaterEqual(res.inliers, 50)
        self.assertFalse(res.is_degenerate)

    def test_forward_translation(self):
        """Test pure forward movement (+0.12 m along +X axis)."""
        true_dx = 0.12
        true_dy = 0.00
        true_dtheta = 0.00

        robot_pts = transform_robot_observation(self.room_points, true_dx, true_dy, true_dtheta)
        cur_scan = cartesian_to_rplidar_format(robot_pts)

        res = self.matcher.match(cur_scan, self.ref_scan)

        self.assertTrue(res.valid, f"Match failed: {res.message}")
        self.assertAlmostEqual(res.dx, true_dx, delta=0.01)
        self.assertAlmostEqual(res.dy, true_dy, delta=0.01)
        self.assertAlmostEqual(res.dtheta_deg, true_dtheta, delta=0.2)
        self.assertLess(res.rmse, 0.02)
        self.assertFalse(res.is_degenerate)

    def test_lateral_translation(self):
        """Test pure lateral movement (+0.10 m along +Y axis)."""
        true_dx = 0.00
        true_dy = 0.10
        true_dtheta = 0.00

        robot_pts = transform_robot_observation(self.room_points, true_dx, true_dy, true_dtheta)
        cur_scan = cartesian_to_rplidar_format(robot_pts)

        res = self.matcher.match(cur_scan, self.ref_scan)

        self.assertTrue(res.valid, f"Match failed: {res.message}")
        self.assertAlmostEqual(res.dx, true_dx, delta=0.01)
        self.assertAlmostEqual(res.dy, true_dy, delta=0.01)
        self.assertAlmostEqual(res.dtheta_deg, true_dtheta, delta=0.2)
        self.assertLess(res.rmse, 0.02)

    def test_pure_rotation(self):
        """Test pure counter-clockwise rotation (+6.0 degrees)."""
        true_dx = 0.00
        true_dy = 0.00
        true_dtheta = 6.00

        robot_pts = transform_robot_observation(self.room_points, true_dx, true_dy, true_dtheta)
        cur_scan = cartesian_to_rplidar_format(robot_pts)

        res = self.matcher.match(cur_scan, self.ref_scan)

        self.assertTrue(res.valid, f"Match failed: {res.message}")
        self.assertAlmostEqual(res.dx, true_dx, delta=0.01)
        self.assertAlmostEqual(res.dy, true_dy, delta=0.01)
        self.assertAlmostEqual(res.dtheta_deg, true_dtheta, delta=0.2)
        self.assertLess(res.rmse, 0.02)

    def test_forward_curved_movement_with_initial_guess(self):
        """
        Test combined forward translation and rotation modeling CartMate's curved turn:
        dx = +0.10 m, dy = +0.03 m, dtheta = +4.5 deg.
        Verify convergence with initial odometry guess.
        """
        true_dx = 0.10
        true_dy = 0.03
        true_dtheta = 4.5

        robot_pts = transform_robot_observation(self.room_points, true_dx, true_dy, true_dtheta)
        cur_scan = cartesian_to_rplidar_format(robot_pts)

        # Pass a rough wheel-odometry guess
        guess = (0.08, 0.02, 4.0)
        res = self.matcher.match(cur_scan, self.ref_scan, initial_guess=guess)

        self.assertTrue(res.valid, f"Match failed: {res.message}")
        self.assertAlmostEqual(res.dx, true_dx, delta=0.01)
        self.assertAlmostEqual(res.dy, true_dy, delta=0.01)
        self.assertAlmostEqual(res.dtheta_deg, true_dtheta, delta=0.25)
        self.assertLess(res.rmse, 0.02)

    def test_moving_object_outliers(self):
        """
        Inject 15% random moving-object outliers (dynamic obstacles like a person walking).
        Verify Huber loss rejects outliers and recovers true motion.
        """
        true_dx = 0.08
        true_dy = 0.02
        true_dtheta = 3.0

        robot_pts = transform_robot_observation(self.room_points, true_dx, true_dy, true_dtheta)

        # Inject moving obstacle points inside the room
        n_outliers = int(len(robot_pts) * 0.15)
        np.random.seed(42)
        # Random cluster simulating a person standing at (0.5, 0.5)
        outlier_pts = np.random.normal(loc=[0.5, 0.5], scale=0.1, size=(n_outliers, 2))
        corrupted_pts = np.vstack([robot_pts, outlier_pts])

        cur_scan = cartesian_to_rplidar_format(corrupted_pts)
        res = self.matcher.match(cur_scan, self.ref_scan)

        self.assertTrue(res.valid, f"Match failed: {res.message}")
        self.assertAlmostEqual(res.dx, true_dx, delta=0.02)
        self.assertAlmostEqual(res.dy, true_dy, delta=0.02)
        self.assertAlmostEqual(res.dtheta_deg, true_dtheta, delta=0.4)
        self.assertLess(res.rmse, 0.04)

    def test_insufficient_points_handling(self):
        """Verify graceful failure on empty or sparse scan without throwing unhandled exceptions."""
        empty_scan = []
        res_empty = self.matcher.match(empty_scan, self.ref_scan)
        self.assertFalse(res_empty.valid)
        self.assertIn("Insufficient points", res_empty.message)

        sparse_scan = [(15, 0.0, 1000.0), (15, 45.0, 1000.0)]
        res_sparse = self.matcher.match(sparse_scan, self.ref_scan)
        self.assertFalse(res_sparse.valid)
        self.assertIn("Insufficient points", res_sparse.message)

    def test_parallel_wall_degeneracy_detection(self):
        """
        Supermarket aisle scenario: two long parallel walls at Y = +1.0m and Y = -1.0m,
        extending along X from -4m to +4m, with open ends (no front/rear walls).
        Verify that ScanMatcher detects translation ambiguity along X.
        """
        pts_x = np.linspace(-4.0, 4.0, 80)
        wall_north = np.column_stack([pts_x, np.full_like(pts_x, 1.0)])
        wall_south = np.column_stack([pts_x, np.full_like(pts_x, -1.0)])
        corridor_points = np.vstack([wall_north, wall_south])

        ref_corridor = cartesian_to_rplidar_format(corridor_points)

        # Move by dx=0.10 along the corridor
        robot_corridor = transform_robot_observation(corridor_points, dx=0.10, dy=0.0, dtheta_deg=0.0)
        cur_corridor = cartesian_to_rplidar_format(robot_corridor)

        res = self.matcher.match(cur_corridor, ref_corridor)

        self.assertTrue(res.is_degenerate, "Expected degeneracy detection in parallel corridor")
        self.assertEqual(res.degeneracy_axis, "x", f"Expected 'x' axis degeneracy, got {res.degeneracy_axis}")
        self.assertGreater(res.condition_number, 50.0)


if __name__ == "__main__":
    unittest.main()
