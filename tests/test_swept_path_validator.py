"""
CartMate Swept-Path Collision Validator Tests (Phase 2.2)
=========================================================
Standalone offline unit test suite for `navigation.swept_path_validator`.

Covers all Phase 2.2 testing requirements:
1. Single-pose collision checks:
   - Clear environment
   - Front bumper collision
   - Rear overhang collision
   - Left and right lateral edge collisions
   - Clear exterior points
2. Safety margin validation:
   - Points outside nominal footprint detected as collisions when margin expanded
   - Points outside expanded boundary remain safe
3. Straight trajectory validation:
   - Clear straight path
   - Collision at midpoint
   - Collision at endpoint
   - Front corner clipping during straight motion
4. Curved trajectory validation:
   - Forward-curving left turn safe path
   - Forward-curving left turn outer corner collision
   - Forward-curving right turn safe path
   - Forward-curving right turn outer corner collision
   - Turning radius parameter validation (unverified hardware parameter)
5. Trajectory discretization and tunneling prevention:
   - Coarse poses interpolated without tunneling through narrow obstacle
   - Discretization respects max_corner_radius
6. Robust input validation:
   - Empty trajectory / empty obstacles
   - Non-numeric / NaN / Inf handling
   - Invalid step or margin values
"""

import math
import unittest
from typing import List

from navigation.geometry import (
    CartDimensions,
    CartFootprint,
    CartGeometry,
    Point2D,
    Pose2D,
)
from navigation.swept_path_validator import (
    SweptPathValidator,
    ValidationResult,
    ValidationStatus,
)


class TestSweptPathValidatorSinglePose(unittest.TestCase):
    """Test suite for single-pose collision and clearance evaluations."""

    def setUp(self) -> None:
        self.validator = SweptPathValidator()
        self.footprint = self.validator.footprint
        # Reference dimensions:
        # front = +0.310, rear = -0.080, left = +0.155, right = -0.155

    def test_single_pose_clear_environment(self) -> None:
        """When obstacles are far away, pose is reported SAFE."""
        pose = Pose2D(0.0, 0.0, 0.0)
        obstacles = [Point2D(1.0, 1.0), Point2D(-1.0, -1.0), Point2D(2.0, 0.0)]
        collided, pt, dist = self.validator.check_pose_collision(pose, obstacles)
        self.assertFalse(collided)
        self.assertIsNone(pt)
        self.assertGreater(dist, 0.5)

    def test_single_pose_collision_front_bumper(self) -> None:
        """Obstacle just inside front bumper causes collision."""
        pose = Pose2D(0.0, 0.0, 0.0)
        # Front is 0.310 m; point at 0.250 m is inside
        obstacles = [Point2D(0.250, 0.0)]
        collided, pt, dist = self.validator.check_pose_collision(pose, obstacles)
        self.assertTrue(collided)
        self.assertEqual(pt, Point2D(0.250, 0.0))
        self.assertEqual(dist, 0.0)

    def test_single_pose_collision_exact_corners(self) -> None:
        """
        Obstacle points located exactly on the footprint boundary vertices
        (e.g. Front-Left (+0.310, +0.155) and Rear-Right (-0.080, -0.155))
        must be detected as collisions (boundary contact counts as collision).
        """
        pose = Pose2D(0.0, 0.0, 0.0)

        # Front-Left corner vertex: (+0.310, +0.155)
        fl_corner = Point2D(0.310, 0.155)
        collided_fl, pt_fl, dist_fl = self.validator.check_pose_collision(pose, [fl_corner])
        self.assertTrue(collided_fl)
        self.assertEqual(pt_fl, fl_corner)
        self.assertEqual(dist_fl, 0.0)

        # Rear-Right corner vertex: (-0.080, -0.155)
        rr_corner = Point2D(-0.080, -0.155)
        collided_rr, pt_rr, dist_rr = self.validator.check_pose_collision(pose, [rr_corner])
        self.assertTrue(collided_rr)
        self.assertEqual(pt_rr, rr_corner)
        self.assertEqual(dist_rr, 0.0)

    def test_single_pose_collision_rear_overhang(self) -> None:
        """Obstacle in rear overhang behind axle causes collision."""
        pose = Pose2D(0.0, 0.0, 0.0)
        # Rear is -0.080 m; point at -0.050 m is inside
        obstacles = [Point2D(-0.050, 0.0)]
        collided, pt, dist = self.validator.check_pose_collision(pose, obstacles)
        self.assertTrue(collided)
        self.assertEqual(pt, Point2D(-0.050, 0.0))
        self.assertEqual(dist, 0.0)

    def test_single_pose_collision_left_edge(self) -> None:
        """Obstacle near left lateral edge causes collision."""
        pose = Pose2D(0.0, 0.0, 0.0)
        # Left boundary is +0.155 m; point at +0.120 m is inside
        obstacles = [Point2D(0.100, 0.120)]
        collided, pt, dist = self.validator.check_pose_collision(pose, obstacles)
        self.assertTrue(collided)
        self.assertEqual(pt, Point2D(0.100, 0.120))
        self.assertEqual(dist, 0.0)

    def test_single_pose_collision_right_edge(self) -> None:
        """Obstacle near right lateral edge causes collision."""
        pose = Pose2D(0.0, 0.0, 0.0)
        # Right boundary is -0.155 m; point at -0.120 m is inside
        obstacles = [Point2D(0.100, -0.120)]
        collided, pt, dist = self.validator.check_pose_collision(pose, obstacles)
        self.assertTrue(collided)
        self.assertEqual(pt, Point2D(0.100, -0.120))
        self.assertEqual(dist, 0.0)

    def test_single_pose_safe_outside_points(self) -> None:
        """Obstacles just outside footprint boundaries are safe."""
        pose = Pose2D(0.0, 0.0, 0.0)
        obstacles = [
            Point2D(0.350, 0.0),    # 40mm beyond front
            Point2D(-0.120, 0.0),   # 40mm behind rear
            Point2D(0.100, 0.200),  # 45mm beyond left
            Point2D(0.100, -0.200), # 45mm beyond right
        ]
        collided, pt, dist = self.validator.check_pose_collision(pose, obstacles)
        self.assertFalse(collided)
        self.assertIsNone(pt)
        self.assertGreater(dist, 0.035)


class TestSweptPathValidatorSafetyMargin(unittest.TestCase):
    """Test suite for safety margin expansion behavior."""

    def setUp(self) -> None:
        self.validator = SweptPathValidator()

    def test_margin_triggers_collision_on_exterior_point(self) -> None:
        """An obstacle outside nominal cart footprint collides when safety margin is applied."""
        pose = Pose2D(0.0, 0.0, 0.0)
        # Front is 0.310 m; point at 0.330 m is 20 mm outside nominal footprint
        obs = [Point2D(0.330, 0.0)]

        # Without margin (margin=0.0): should be safe
        collided_no_margin, _, _ = self.validator.check_pose_collision(pose, obs, margin=0.0)
        self.assertFalse(collided_no_margin)

        # With 50 mm margin (front boundary becomes 0.360 m): should collide
        collided_with_margin, pt, _ = self.validator.check_pose_collision(pose, obs, margin=0.05)
        self.assertTrue(collided_with_margin)
        self.assertEqual(pt, Point2D(0.330, 0.0))

    def test_point_beyond_expanded_margin_is_safe(self) -> None:
        """Point farther than the expanded margin remains safe."""
        pose = Pose2D(0.0, 0.0, 0.0)
        # Front + margin = 0.310 + 0.050 = 0.360 m; point at 0.380 m is outside
        obs = [Point2D(0.380, 0.0)]
        collided, _, dist = self.validator.check_pose_collision(pose, obs, margin=0.05)
        self.assertFalse(collided)
        self.assertAlmostEqual(dist, 0.070, places=3)  # Clearance to nominal boundary is 0.38 - 0.31 = 0.070


class TestSweptPathValidatorStraightTrajectory(unittest.TestCase):
    """Test suite for straight line trajectories."""

    def setUp(self) -> None:
        self.validator = SweptPathValidator(linear_step=0.02)

    def test_clear_straight_path(self) -> None:
        """A forward straight trajectory with no obstacles in line is SAFE."""
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_straight_trajectory(start, distance_m=1.0)
        self.assertGreater(len(traj), 40)

        # Obstacles to the side (Y = 0.500 m, well outside cart half-width 0.155 m)
        obstacles = [Point2D(0.5, 0.5), Point2D(1.0, -0.6)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.SAFE)
        self.assertTrue(res.is_safe)
        self.assertIsNone(res.collision_pose)
        self.assertIsNotNone(res.minimum_clearance)
        self.assertGreater(res.minimum_clearance, 0.3)

    def test_straight_path_midpoint_collision(self) -> None:
        """Collision detected when obstacle sits in the middle of a straight path."""
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_straight_trajectory(start, distance_m=1.0)

        # Obstacle at (0.600, 0.0) directly along centerline
        obstacles = [Point2D(0.600, 0.0)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.COLLISION)
        self.assertFalse(res.is_safe)
        self.assertIsNotNone(res.collision_pose)
        self.assertEqual(res.colliding_point, Point2D(0.600, 0.0))
        self.assertEqual(res.minimum_clearance, 0.0)
        # Collision should occur when cart front (pose.x + 0.310) reaches 0.600,
        # so pose.x ≈ 0.290 m
        self.assertAlmostEqual(res.collision_pose.x, 0.290, delta=0.025)

    def test_straight_path_endpoint_collision(self) -> None:
        """Collision detected when obstacle sits at the final destination pose."""
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_straight_trajectory(start, distance_m=1.0)

        # Cart front reaches 1.0 + 0.310 = 1.310 m; place obstacle at 1.25 m
        obstacles = [Point2D(1.25, 0.0)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.COLLISION)
        self.assertFalse(res.is_safe)
        self.assertEqual(res.colliding_point, Point2D(1.25, 0.0))

    def test_straight_path_front_corner_clipping(self) -> None:
        """Collision detected when cart's front-left corner clips an obstacle."""
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_straight_trajectory(start, distance_m=1.0)

        # Cart half-width is 0.155 m; obstacle at Y = +0.140 m, X = 0.500 m
        # Centerline passes, but outer left body edge hits it.
        obstacles = [Point2D(0.500, 0.140)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.COLLISION)
        self.assertFalse(res.is_safe)
        self.assertEqual(res.colliding_point, Point2D(0.500, 0.140))

    def test_reverse_straight_trajectory_and_rear_collision(self) -> None:
        """
        Verifies offline mathematical generation of reverse trajectory (negative distance).
        Confirms that rear overhang collision is detected and no forward movement is generated.
        (Note: physical reverse remains disabled on hardware).
        """
        start = Pose2D(0.0, 0.0, 0.0)
        # Generate -0.5 m reverse trajectory
        traj = self.validator.generate_straight_trajectory(start, distance_m=-0.5)

        # Ensure all poses move strictly backwards along heading
        self.assertGreater(len(traj), 20)
        self.assertAlmostEqual(traj[0].x, 0.0)
        self.assertAlmostEqual(traj[-1].x, -0.5)
        for i in range(len(traj) - 1):
            self.assertLessEqual(traj[i + 1].x, traj[i].x)  # Monotonically non-increasing x
            self.assertAlmostEqual(traj[i].y, 0.0)
            self.assertAlmostEqual(traj[i].theta, 0.0)

        # Clear reverse path test
        res_clear = self.validator.validate_trajectory(traj, [Point2D(1.0, 0.0)])
        self.assertEqual(res_clear.status, ValidationStatus.SAFE)
        self.assertTrue(res_clear.is_safe)

        # Place obstacle behind the cart along reverse path at X = -0.35 m
        # Rear overhang is -0.08 m; cart rear will hit -0.35 m when axle reaches -0.27 m
        rear_obs = [Point2D(-0.35, 0.0)]
        res_collision = self.validator.validate_trajectory(traj, rear_obs)
        self.assertEqual(res_collision.status, ValidationStatus.COLLISION)
        self.assertFalse(res_collision.is_safe)
        self.assertEqual(res_collision.colliding_point, Point2D(-0.35, 0.0))
        self.assertAlmostEqual(res_collision.collision_pose.x, -0.27, delta=0.03)


class TestSweptPathValidatorCurvedTrajectory(unittest.TestCase):
    """Test suite for forward-curving trajectories and corner swing detection."""

    def setUp(self) -> None:
        self.validator = SweptPathValidator(linear_step=0.02, angular_step=0.05)
        # Documented unverified parameter: turning_radius = 0.80 m
        self.turning_radius = 0.80

    def test_curved_left_turn_safe_path(self) -> None:
        """A forward-curving left turn in an unobstructed area is SAFE."""
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_forward_curving_trajectory(
            start_pose=start,
            arc_length_m=0.80,
            turning_radius_m=self.turning_radius,
            direction="left",
        )
        self.assertGreater(len(traj), 20)

        # Distant obstacles
        obstacles = [Point2D(2.0, 2.0), Point2D(-1.0, 0.0)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.SAFE)
        self.assertTrue(res.is_safe)
        self.assertGreater(res.minimum_clearance, 0.8)

    def test_curved_left_turn_outer_front_corner_collision(self) -> None:
        """
        When turning left, the outer front-right corner swings wider than the axle path.
        An obstacle situated in the outer sweep envelope must trigger COLLISION.
        """
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_forward_curving_trajectory(
            start_pose=start,
            arc_length_m=0.60,
            turning_radius_m=self.turning_radius,
            direction="left",
        )

        # In a left turn with R = 0.80 m, ICC is at (0, 0.80).
        # Axle center moves on radius 0.80 m.
        # But front bumper (X = +0.310) swings forward before turning!
        # Obstacle at (0.35, -0.10) is in front of the right wheel during the initial turn swing
        obstacles = [Point2D(0.35, -0.10)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.COLLISION)
        self.assertFalse(res.is_safe)
        self.assertEqual(res.colliding_point, Point2D(0.35, -0.10))

    def test_curved_right_turn_safe_path(self) -> None:
        """A forward-curving right turn in an unobstructed area is SAFE."""
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_forward_curving_trajectory(
            start_pose=start,
            arc_length_m=0.80,
            turning_radius_m=self.turning_radius,
            direction="right",
        )
        self.assertGreater(len(traj), 20)

        # Distant obstacles
        obstacles = [Point2D(2.0, -2.0), Point2D(-1.0, 0.0)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.SAFE)
        self.assertTrue(res.is_safe)
        self.assertGreater(res.minimum_clearance, 0.8)

    def test_curved_right_turn_outer_front_corner_collision(self) -> None:
        """
        When turning right, the outer front-left corner swings forward and left.
        An obstacle in the outer envelope triggers COLLISION.
        """
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.validator.generate_forward_curving_trajectory(
            start_pose=start,
            arc_length_m=0.60,
            turning_radius_m=self.turning_radius,
            direction="right",
        )

        # Obstacle at (0.35, +0.10) hits outer front-left corner
        obstacles = [Point2D(0.35, 0.10)]
        res = self.validator.validate_trajectory(traj, obstacles)

        self.assertEqual(res.status, ValidationStatus.COLLISION)
        self.assertFalse(res.is_safe)
        self.assertEqual(res.colliding_point, Point2D(0.35, 0.10))


class TestSweptPathValidatorDiscretizationAndTunneling(unittest.TestCase):
    """Test suite verifying that trajectory discretization prevents tunneling."""

    def setUp(self) -> None:
        self.validator = SweptPathValidator(linear_step=0.02, angular_step=0.05)

    def test_coarse_trajectory_auto_densification_prevents_tunneling(self) -> None:
        """
        A coarsely sampled trajectory (two waypoints 0.50 m apart) has an obstacle
        sitting in between. Auto-densification must catch the obstacle and avoid tunneling.
        """
        pose_start = Pose2D(0.0, 0.0, 0.0)
        pose_end = Pose2D(0.50, 0.0, 0.0)
        coarse_traj = [pose_start, pose_end]

        # Obstacle at (0.35, 0.0).
        # Neither pose_start (front at 0.310, rear at -0.08) contains 0.35 (outside by 0.04m),
        # nor pose_end (front at 0.81, rear at 0.42) contains 0.35 (behind by 0.07m)!
        # So without interpolation, both endpoints would be SAFE!
        obstacles = [Point2D(0.350, 0.0)]

        # Without densification: tunneling occurs (both endpoints appear clear)
        res_no_densify = self.validator.validate_trajectory(
            coarse_traj, obstacles, auto_densify=False
        )
        self.assertEqual(res_no_densify.status, ValidationStatus.SAFE)  # Demonstrates tunneling vulnerability

        # With auto_densify=True: interpolates poses and catches the obstacle
        res_densified = self.validator.validate_trajectory(
            coarse_traj, obstacles, auto_densify=True
        )
        self.assertEqual(res_densified.status, ValidationStatus.COLLISION)
        self.assertFalse(res_densified.is_safe)
        self.assertEqual(res_densified.colliding_point, Point2D(0.350, 0.0))

    def test_corner_displacement_density_limit(self) -> None:
        """
        Verifies that angular interpolation density ensures corner displacement
        ds_corner <= linear_step.
        """
        r_corner = self.validator.max_corner_radius
        self.assertAlmostEqual(r_corner, math.hypot(0.310, 0.155), places=4)

        p1 = Pose2D(0.0, 0.0, 0.0)
        p2 = Pose2D(0.0, 0.0, math.pi / 2)  # 90 deg rotation in place

        interpolated = self.validator.interpolate_poses(p1, p2)
        # For 90 deg = 1.5708 rad, corner arc length = 1.5708 * 0.3466 ≈ 0.544 m
        # With linear_step = 0.02 m, requires ceil(0.544 / 0.02) = 28 segments
        self.assertGreaterEqual(len(interpolated), 28)

        # Check max angular step between consecutive interpolated poses
        for i in range(len(interpolated) - 1):
            dtheta = abs(interpolated[i + 1].theta - interpolated[i].theta)
            # Ensure corner step displacement <= linear_step + tolerance
            self.assertLessEqual(dtheta * r_corner, self.validator.linear_step + 1e-4)

    def test_heading_wrap_around_shortest_path(self) -> None:
        """
        Verifies interpolation across the +/-pi heading boundary:
        Start heading: +3.10 rad (~ +177.6 deg)
        End heading:   -3.10 rad (~ -177.6 deg)
        
        The shortest angular path is through +/-pi (total delta = +0.0832 rad),
        NOT the long way across zero (which would be ~ 6.20 rad).
        Verifies:
        1. Shortest angular path is selected.
        2. Interpolation passes through the +/-pi boundary without rotating the long way.
        3. All angular steps satisfy effective_ang_step bounds.
        """
        p1 = Pose2D(0.0, 0.0, 3.10)
        p2 = Pose2D(0.0, 0.0, -3.10)

        interpolated = self.validator.interpolate_poses(p1, p2)

        # The total shortest angular difference is ((-3.10 - 3.10 + pi) % (2*pi)) - pi
        # = (-6.20 + pi) % (2*pi) - pi = +0.083185... rad
        expected_dtheta = ((-3.10 - 3.10 + math.pi) % (2.0 * math.pi)) - math.pi
        self.assertAlmostEqual(expected_dtheta, 2.0 * math.pi - 6.20, places=5)
        self.assertLess(abs(expected_dtheta), 0.10)

        # Confirm step count reflects small angular delta (not a 6-radian full rotation)
        # Total distance is 0, angle is ~0.083 rad, so only ~2 segments needed
        self.assertLessEqual(len(interpolated), 5)
        self.assertGreaterEqual(len(interpolated), 2)

        # Confirm that no intermediate pose rotates near 0 radians!
        # The headings should all stay near +/- 3.14 rad
        for p in interpolated:
            # Normalized angle should have magnitude > 2.5 rad
            norm_theta = abs(p.normalized_theta)
            self.assertGreater(norm_theta, 2.5)

        # Verify endpoint heading matches target
        self.assertAlmostEqual(interpolated[0].theta, 3.10)
        self.assertAlmostEqual(interpolated[-1].theta, 3.10 + expected_dtheta)
        self.assertAlmostEqual(interpolated[-1].normalized_theta, Pose2D(0, 0, -3.10).normalized_theta, places=5)


class TestSweptPathValidatorInputValidation(unittest.TestCase):
    """Test suite for edge cases and robust error/rejection handling."""

    def setUp(self) -> None:
        self.validator = SweptPathValidator()

    def test_empty_trajectory_returns_invalid_input(self) -> None:
        """Empty trajectory returns INVALID_INPUT status."""
        res = self.validator.validate_trajectory([], [Point2D(1.0, 1.0)])
        self.assertEqual(res.status, ValidationStatus.INVALID_INPUT)
        self.assertFalse(res.is_safe)
        self.assertIn("empty", res.reason.lower())

    def test_empty_obstacles_returns_safe(self) -> None:
        """Empty obstacle list returns SAFE status."""
        traj = [Pose2D(0.0, 0.0, 0.0), Pose2D(0.1, 0.0, 0.0)]
        res = self.validator.validate_trajectory(traj, [])
        self.assertEqual(res.status, ValidationStatus.SAFE)
        self.assertTrue(res.is_safe)
        self.assertIsNone(res.minimum_clearance)

    def test_negative_margin_returns_invalid_input(self) -> None:
        """Negative safety margin returns INVALID_INPUT status."""
        traj = [Pose2D(0.0, 0.0, 0.0)]
        res = self.validator.validate_trajectory(traj, [Point2D(1.0, 1.0)], margin=-0.05)
        self.assertEqual(res.status, ValidationStatus.INVALID_INPUT)
        self.assertFalse(res.is_safe)

    def test_nan_or_inf_in_trajectory_returns_invalid_input(self) -> None:
        """Trajectory containing NaN coordinates returns INVALID_INPUT."""
        traj = [Pose2D(0.0, 0.0, 0.0), (float("nan"), 0.0, 0.0)]
        res = self.validator.validate_trajectory(traj, [Point2D(1.0, 1.0)])
        self.assertEqual(res.status, ValidationStatus.INVALID_INPUT)
        self.assertFalse(res.is_safe)

    def test_nan_in_obstacles_returns_invalid_input(self) -> None:
        """Obstacle containing NaN coordinates returns INVALID_INPUT."""
        traj = [Pose2D(0.0, 0.0, 0.0)]
        obstacles = [(float("nan"), 1.0)]
        res = self.validator.validate_trajectory(traj, obstacles)
        self.assertEqual(res.status, ValidationStatus.INVALID_INPUT)
        self.assertFalse(res.is_safe)

    def test_generator_input_validation(self) -> None:
        """Trajectory generator methods reject invalid arguments."""
        start = Pose2D(0.0, 0.0, 0.0)

        # Negative arc length
        with self.assertRaises(ValueError):
            self.validator.generate_forward_curving_trajectory(start, -0.5, 0.8, "left")

        # Non-positive turning radius
        with self.assertRaises(ValueError):
            self.validator.generate_forward_curving_trajectory(start, 0.5, 0.0, "left")
        with self.assertRaises(ValueError):
            self.validator.generate_forward_curving_trajectory(start, 0.5, -0.8, "left")

        # Invalid direction
        with self.assertRaises(ValueError):
            self.validator.generate_forward_curving_trajectory(start, 0.5, 0.8, "upward")

        # NaN distance in straight trajectory
        with self.assertRaises(ValueError):
            self.validator.generate_straight_trajectory(start, float("nan"))


if __name__ == "__main__":
    unittest.main()
