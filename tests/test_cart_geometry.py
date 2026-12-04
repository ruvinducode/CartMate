#!/usr/bin/env python3
"""
CartMate Navigation Phase 2.1 — Cart Geometry Offline Unit Test Suite.
=====================================================================
Validates:
1. Cart footprint dimensions and physical parameters.
2. Cart footprint transformation at zero heading (theta = 0).
3. Cart footprint transformation at 90-degree heading (theta = pi/2).
4. Cart footprint transformation at 180-degree heading (theta = pi).
5. Local-to-world coordinate transformations.
6. World-to-local coordinate transformations.
7. Transformation round-trip accuracy.
8. LiDAR sensor offset transformations (Cartesian and Polar).
9. LiDAR offset transformation under various cart poses and headings.
10. Boundary containment, distance calculation, and invalid-input handling.

All tests are strictly offline (no hardware, serial, network, or robot movement).
"""

import math
import os
import sys
import unittest

# Ensure cartmate root is on python path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from navigation.geometry import (
    CartDimensions,
    CartFootprint,
    CartGeometry,
    DEFAULT_CART_GEOMETRY,
    Point2D,
    Pose2D,
    lidar_polar_to_local,
    lidar_polar_to_world,
    lidar_to_local,
    lidar_to_world,
    local_to_lidar,
    local_to_world,
    world_to_local,
)


class TestCartGeometry(unittest.TestCase):

    def setUp(self) -> None:
        self.geom = DEFAULT_CART_GEOMETRY
        self.dims = self.geom.dimensions
        self.footprint = self.geom.footprint

    # =========================================================================
    # 1. Cart Footprint Dimensions
    # =========================================================================
    def test_cart_dimensions_values_and_metadata(self) -> None:
        """Validates all confirmed, approximate, and derived cart dimensions."""
        # Confirmed measurements
        self.assertAlmostEqual(self.dims.wheel_radius, 0.040, places=4)
        self.assertAlmostEqual(self.dims.track_width, 0.311, places=4)

        # Approximate measurements
        self.assertAlmostEqual(self.dims.cart_width, 0.310, places=4)
        self.assertAlmostEqual(self.dims.front_overhang, 0.310, places=4)
        self.assertAlmostEqual(self.dims.rear_overhang, 0.080, places=4)
        self.assertAlmostEqual(self.dims.lidar_x_offset, 0.240, places=4)

        # Estimated measurements
        self.assertAlmostEqual(self.dims.lidar_y_offset, 0.000, places=4)

        # Derived boundary properties
        self.assertAlmostEqual(self.dims.total_length, 0.390, places=4)
        self.assertAlmostEqual(self.dims.half_width, 0.155, places=4)
        self.assertAlmostEqual(self.dims.x_front, 0.310, places=4)
        self.assertAlmostEqual(self.dims.x_rear, -0.080, places=4)
        self.assertAlmostEqual(self.dims.y_left, 0.155, places=4)
        self.assertAlmostEqual(self.dims.y_right, -0.155, places=4)

        # Local bounding box
        x_min, x_max, y_min, y_max = self.footprint.local_bounding_box()
        self.assertAlmostEqual(x_min, -0.080, places=4)
        self.assertAlmostEqual(x_max, 0.310, places=4)
        self.assertAlmostEqual(y_min, -0.155, places=4)
        self.assertAlmostEqual(y_max, 0.155, places=4)

        # Provenance metadata
        prov = self.dims.provenance
        self.assertEqual(prov["wheel_radius"], "confirmed")
        self.assertEqual(prov["track_width"], "confirmed")
        self.assertEqual(prov["cart_width"], "approximate")
        self.assertEqual(prov["front_overhang"], "approximate")
        self.assertEqual(prov["rear_overhang"], "approximate")
        self.assertEqual(prov["lidar_x_offset"], "approximate")
        self.assertEqual(prov["lidar_y_offset"], "estimated")
        self.assertEqual(prov["lidar_yaw_offset"], "unverified")
        self.assertNotEqual(prov["lidar_yaw_offset"], "confirmed")
        # Uncalibrated LiDAR parameters must not claim physical confirmation
        for key in ("lidar_x_offset", "lidar_y_offset", "lidar_yaw_offset"):
            self.assertNotEqual(prov[key], "confirmed")
        # Offsets remain unchanged (not invented)
        self.assertAlmostEqual(self.dims.lidar_yaw_offset, 0.0, places=6)

    # =========================================================================
    # 2. Cart Footprint at Zero Heading
    # =========================================================================
    def test_cart_footprint_at_zero_heading(self) -> None:
        """When pose is (0, 0, 0), world footprint vertices must exactly match local vertices."""
        pose_zero = Pose2D(x=0.0, y=0.0, theta=0.0)
        local_v = self.footprint.local_vertices()
        world_v = self.footprint.world_vertices(pose_zero)

        self.assertEqual(len(world_v), 4)
        # Order: FL, RL, RR, FR
        fl, rl, rr, fr = world_v

        self.assertAlmostEqual(fl.x, 0.310, places=5)
        self.assertAlmostEqual(fl.y, 0.155, places=5)

        self.assertAlmostEqual(rl.x, -0.080, places=5)
        self.assertAlmostEqual(rl.y, 0.155, places=5)

        self.assertAlmostEqual(rr.x, -0.080, places=5)
        self.assertAlmostEqual(rr.y, -0.155, places=5)

        self.assertAlmostEqual(fr.x, 0.310, places=5)
        self.assertAlmostEqual(fr.y, -0.155, places=5)

        # Confirm equality with local vertices
        for lv, wv in zip(local_v, world_v):
            self.assertAlmostEqual(lv.x, wv.x, places=6)
            self.assertAlmostEqual(lv.y, wv.y, places=6)

    # =========================================================================
    # 3. Cart Footprint at 90-Degree Heading
    # =========================================================================
    def test_cart_footprint_at_90_degree_heading(self) -> None:
        """
        At theta = +pi/2 (+90 deg):
        local +X maps to world +Y, local +Y maps to world -X.
        Formula: x_w = -y_l, y_w = x_l
        """
        pose_90 = Pose2D(x=0.0, y=0.0, theta=math.pi / 2.0)
        fl, rl, rr, fr = self.footprint.world_vertices(pose_90)

        # FL: local (+0.310, +0.155) -> world (-0.155, +0.310)
        self.assertAlmostEqual(fl.x, -0.155, places=5)
        self.assertAlmostEqual(fl.y, 0.310, places=5)

        # RL: local (-0.080, +0.155) -> world (-0.155, -0.080)
        self.assertAlmostEqual(rl.x, -0.155, places=5)
        self.assertAlmostEqual(rl.y, -0.080, places=5)

        # RR: local (-0.080, -0.155) -> world (+0.155, -0.080)
        self.assertAlmostEqual(rr.x, 0.155, places=5)
        self.assertAlmostEqual(rr.y, -0.080, places=5)

        # FR: local (+0.310, -0.155) -> world (+0.155, +0.310)
        self.assertAlmostEqual(fr.x, 0.155, places=5)
        self.assertAlmostEqual(fr.y, 0.310, places=5)

    # =========================================================================
    # 4. Cart Footprint at 180-Degree Heading
    # =========================================================================
    def test_cart_footprint_at_180_degree_heading(self) -> None:
        """
        At theta = pi (180 deg):
        local +X maps to world -X, local +Y maps to world -Y.
        Formula: x_w = -x_l, y_w = -y_l
        """
        pose_180 = Pose2D(x=0.0, y=0.0, theta=math.pi)
        fl, rl, rr, fr = self.footprint.world_vertices(pose_180)

        # FL: local (+0.310, +0.155) -> world (-0.310, -0.155)
        self.assertAlmostEqual(fl.x, -0.310, places=5)
        self.assertAlmostEqual(fl.y, -0.155, places=5)

        # RL: local (-0.080, +0.155) -> world (+0.080, -0.155)
        self.assertAlmostEqual(rl.x, 0.080, places=5)
        self.assertAlmostEqual(rl.y, -0.155, places=5)

        # RR: local (-0.080, -0.155) -> world (+0.080, +0.155)
        self.assertAlmostEqual(rr.x, 0.080, places=5)
        self.assertAlmostEqual(rr.y, 0.155, places=5)

        # FR: local (+0.310, -0.155) -> world (-0.310, +0.155)
        self.assertAlmostEqual(fr.x, -0.310, places=5)
        self.assertAlmostEqual(fr.y, 0.155, places=5)

    # =========================================================================
    # 5. Local-to-World Transformation
    # =========================================================================
    def test_local_to_world_transformation(self) -> None:
        """Tests local-to-world point transformation with translation and rotation."""
        # Case 1: Pure translation at (2.0, 3.0), theta = 0
        pose_trans = Pose2D(x=2.0, y=3.0, theta=0.0)
        p_local = Point2D(0.5, -0.2)
        p_world = local_to_world(p_local, pose_trans)
        self.assertAlmostEqual(p_world.x, 2.5, places=5)
        self.assertAlmostEqual(p_world.y, 2.8, places=5)

        # Case 2: Translation + 45 degree rotation
        pose_rot = Pose2D(x=1.0, y=1.0, theta=math.pi / 4.0)
        # Point (1, 0) in local frame should rotate by 45 deg -> (cos45, sin45) + (1, 1)
        p_unit_x = Point2D(1.0, 0.0)
        p_w = local_to_world(p_unit_x, pose_rot)
        self.assertAlmostEqual(p_w.x, 1.0 + math.sqrt(2) / 2.0, places=5)
        self.assertAlmostEqual(p_w.y, 1.0 + math.sqrt(2) / 2.0, places=5)

        # Accepts tuple inputs
        p_tuple = local_to_world((1.0, 0.0), pose_rot)
        self.assertAlmostEqual(p_tuple.x, p_w.x, places=5)
        self.assertAlmostEqual(p_tuple.y, p_w.y, places=5)

    # =========================================================================
    # 6. World-to-Local Transformation
    # =========================================================================
    def test_world_to_local_transformation(self) -> None:
        """Tests world-to-local point transformation with translation and rotation."""
        # Cart at (5.0, 2.0) with heading -90 deg (-pi/2)
        pose = Pose2D(x=5.0, y=2.0, theta=-math.pi / 2.0)

        # A world point at (5.0, 0.0) is 2.0m directly ahead of the cart
        # Because cart heading is -90 deg (facing down towards -Y), (5.0, 0.0) is in local +X
        p_world = Point2D(5.0, 0.0)
        p_local = world_to_local(p_world, pose)
        self.assertAlmostEqual(p_local.x, 2.0, places=5)
        self.assertAlmostEqual(p_local.y, 0.0, places=5)

        # A world point at (7.0, 2.0) is to the left of the facing direction (local +Y)
        p_world_left = Point2D(7.0, 2.0)
        p_local_left = world_to_local(p_world_left, pose)
        self.assertAlmostEqual(p_local_left.x, 0.0, places=5)
        self.assertAlmostEqual(p_local_left.y, 2.0, places=5)

    # =========================================================================
    # 7. Transformation Round-Trip Accuracy
    # =========================================================================
    def test_transformation_round_trip(self) -> None:
        """Verifies local -> world -> local preserves exact coordinates (< 1e-12 error)."""
        test_poses = [
            Pose2D(0.0, 0.0, 0.0),
            Pose2D(3.25, -1.80, 0.45),
            Pose2D(-10.5, 22.1, -2.87),
            Pose2D(100.0, 100.0, math.pi),
        ]
        test_points = [
            Point2D(0.0, 0.0),
            Point2D(0.31, 0.155),
            Point2D(-0.08, -0.155),
            Point2D(12.345, -67.89),
        ]

        for pose in test_poses:
            for pt in test_points:
                # Local -> World -> Local
                p_world = local_to_world(pt, pose)
                p_back_local = world_to_local(p_world, pose)
                self.assertAlmostEqual(p_back_local.x, pt.x, places=9)
                self.assertAlmostEqual(p_back_local.y, pt.y, places=9)

                # World -> Local -> World
                p_loc = world_to_local(pt, pose)
                p_back_world = local_to_world(p_loc, pose)
                self.assertAlmostEqual(p_back_world.x, pt.x, places=9)
                self.assertAlmostEqual(p_back_world.y, pt.y, places=9)

    # =========================================================================
    # 8. LiDAR Sensor Offset Transformation
    # =========================================================================
    def test_lidar_sensor_offset_transformations(self) -> None:
        """Validates translation from LiDAR optical center (+0.240, 0.0) to cart axle frame."""
        # 1. Point at origin of LiDAR frame -> (+0.240, 0.000) in cart frame
        p_sensor_origin = Point2D(0.0, 0.0)
        p_cart = lidar_to_local(p_sensor_origin)
        self.assertAlmostEqual(p_cart.x, 0.240, places=5)
        self.assertAlmostEqual(p_cart.y, 0.000, places=5)

        # 2. Point 1.0m ahead of LiDAR (+1.0, 0.0) -> (+1.240, 0.000) in cart frame
        p_sensor_fwd = Point2D(1.0, 0.0)
        p_cart_fwd = lidar_to_local(p_sensor_fwd)
        self.assertAlmostEqual(p_cart_fwd.x, 1.240, places=5)
        self.assertAlmostEqual(p_cart_fwd.y, 0.000, places=5)

        # 3. Point 0.5m to the left of LiDAR (0.0, 0.5) -> (+0.240, +0.500) in cart frame
        p_sensor_left = Point2D(0.0, 0.5)
        p_cart_left = lidar_to_local(p_sensor_left)
        self.assertAlmostEqual(p_cart_left.x, 0.240, places=5)
        self.assertAlmostEqual(p_cart_left.y, 0.500, places=5)

        # 4. Inverse round-trip: local_to_lidar
        p_back = local_to_lidar(p_cart_fwd)
        self.assertAlmostEqual(p_back.x, p_sensor_fwd.x, places=6)
        self.assertAlmostEqual(p_back.y, p_sensor_fwd.y, places=6)

        # 5. Polar conversion: 1.0m distance at 0 degrees -> (+1.240, 0.0)
        p_polar_0 = lidar_polar_to_local(distance_m=1.0, angle=0.0, is_degrees=True)
        self.assertAlmostEqual(p_polar_0.x, 1.240, places=5)
        self.assertAlmostEqual(p_polar_0.y, 0.000, places=5)

        # 6. Polar conversion: 1.0m distance at 90 degrees -> (+0.240, 1.0)
        p_polar_90 = lidar_polar_to_local(distance_m=1.0, angle=90.0, is_degrees=True)
        self.assertAlmostEqual(p_polar_90.x, 0.240, places=5)
        self.assertAlmostEqual(p_polar_90.y, 1.000, places=5)

        # 7. Polar conversion: 1.0m distance at 180 degrees -> (+0.240 - 1.0 = -0.760, 0.0)
        p_polar_180 = lidar_polar_to_local(distance_m=1.0, angle=180.0, is_degrees=True)
        self.assertAlmostEqual(p_polar_180.x, -0.760, places=5)
        self.assertAlmostEqual(p_polar_180.y, 0.000, places=5)

    # =========================================================================
    # 9. LiDAR Offset Transformation at Different Cart Headings
    # =========================================================================
    def test_lidar_transformation_at_various_headings(self) -> None:
        """Tests LiDAR measurements mapped directly to world coordinates under varied cart poses."""
        # Cart at (10.0, 5.0), heading +90 deg (facing +Y)
        pose_90 = Pose2D(x=10.0, y=5.0, theta=math.pi / 2.0)

        # Physical location of the LiDAR sensor in world coordinates:
        # At theta = +90 deg, the +0.24m forward offset points in world +Y
        # Sensor world position should be (10.0, 5.240)
        p_lidar_center_world = lidar_to_world((0.0, 0.0), pose_90)
        self.assertAlmostEqual(p_lidar_center_world.x, 10.000, places=5)
        self.assertAlmostEqual(p_lidar_center_world.y, 5.240, places=5)

        # An obstacle detected 2.0m directly ahead of the LiDAR (angle = 0 deg):
        # In world frame, this point is at (10.0, 5.240 + 2.0) = (10.0, 7.240)
        p_obs_world = lidar_polar_to_world(distance_m=2.0, angle=0.0, pose=pose_90, is_degrees=True)
        self.assertAlmostEqual(p_obs_world.x, 10.000, places=5)
        self.assertAlmostEqual(p_obs_world.y, 7.240, places=5)

        # Cart at (-3.0, 4.0), heading 180 deg (facing -X)
        pose_180 = Pose2D(x=-3.0, y=4.0, theta=math.pi)
        # LiDAR sensor in world: (-3.0 - 0.240, 4.0) = (-3.240, 4.0)
        p_sensor_180 = lidar_to_world((0.0, 0.0), pose_180)
        self.assertAlmostEqual(p_sensor_180.x, -3.240, places=5)
        self.assertAlmostEqual(p_sensor_180.y, 4.000, places=5)

    # =========================================================================
    # 10. Boundary and Invalid-Input Handling
    # =========================================================================
    def test_boundary_containment_and_invalid_inputs(self) -> None:
        """Validates footprint containment, margin inflation, and robust error handling."""
        pose_origin = Pose2D(0.0, 0.0, 0.0)

        # Inside points
        self.assertTrue(self.footprint.contains_point((0.0, 0.0), pose_origin))
        self.assertTrue(self.footprint.contains_point((0.20, 0.10), pose_origin))
        self.assertTrue(self.footprint.contains_point((-0.05, -0.10), pose_origin))

        # Boundary points (inclusive)
        self.assertTrue(self.footprint.contains_point((0.310, 0.155), pose_origin))
        self.assertTrue(self.footprint.contains_point((-0.080, -0.155), pose_origin))

        # Outside points
        self.assertFalse(self.footprint.contains_point((0.311, 0.0), pose_origin))
        self.assertFalse(self.footprint.contains_point((-0.081, 0.0), pose_origin))
        self.assertFalse(self.footprint.contains_point((0.0, 0.156), pose_origin))
        self.assertFalse(self.footprint.contains_point((0.0, -0.156), pose_origin))

        # Margin expansion (+0.05m margin expands X: [-0.13, 0.36], Y: [-0.205, 0.205])
        margin = 0.05
        self.assertTrue(self.footprint.contains_point((0.35, 0.0), pose_origin, margin=margin))
        self.assertTrue(self.footprint.contains_point((-0.12, 0.0), pose_origin, margin=margin))
        self.assertTrue(self.footprint.contains_point((0.0, 0.20), pose_origin, margin=margin))
        self.assertFalse(self.footprint.contains_point((0.37, 0.0), pose_origin, margin=margin))

        # Distance calculation
        # Point inside -> distance 0.0
        self.assertEqual(self.footprint.distance_to_point((0.1, 0.0), pose_origin), 0.0)
        # Point 0.1m ahead of front edge (0.41, 0.0) -> distance 0.10m
        self.assertAlmostEqual(self.footprint.distance_to_point((0.410, 0.0), pose_origin), 0.100, places=5)
        # Point 0.1m to left of left edge (0.0, 0.255) -> distance 0.10m
        self.assertAlmostEqual(self.footprint.distance_to_point((0.0, 0.255), pose_origin), 0.100, places=5)

        # Invalid input handling
        with self.assertRaises(ValueError):
            Point2D(float('nan'), 1.0)
        with self.assertRaises(ValueError):
            Point2D(1.0, float('inf'))
        with self.assertRaises(TypeError):
            Point2D("1.0", 2.0)  # type: ignore

        with self.assertRaises(ValueError):
            Pose2D(float('nan'), 0.0, 0.0)
        with self.assertRaises(TypeError):
            Pose2D(0.0, "0.0", 0.0)  # type: ignore

        with self.assertRaises(ValueError):
            self.footprint.local_bounding_box(margin=-0.01)

        with self.assertRaises(ValueError):
            lidar_polar_to_local(distance_m=-1.0, angle=0.0)

        with self.assertRaises(ValueError):
            CartDimensions(wheel_radius=-0.04)
        with self.assertRaises(ValueError):
            CartDimensions(front_overhang=0.0)


if __name__ == '__main__':
    unittest.main()
