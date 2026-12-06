#!/usr/bin/env python3
"""
Unit and Integration Tests for CartMate Phase 2B:
LiDAR Scan Matcher & Odometry Integration
=================================================
Validates:
1. Stationary scans (no fake coordinate drift or creep).
2. Forward movement tracking using 2D scan matching.
3. Lateral movement tracking.
4. Curved movement (simultaneous translation and rotation).
5. Parallel-wall supermarket aisle degeneracy detection and uncertainty preservation:
   - Longitudinal translation unconstrained: uncertainty preserved.
   - Lateral drift and heading: accurately constrained and corrected.
6. Invalid and sparse scans handling (graceful fallback).
7. Rejected matches handling (excessive RMSE / divergence).
8. Recovery after invalid/sparse scans back to normal 2D tracking.
9. Coordinate frame consistency: relative displacement integrated into world pose.
10. ACK gating: no motion tracking when is_executing=False.
"""

import os
import sys
import math
import unittest
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from navigation.odometry import LidarOdometryTracker
from tests.test_scan_matcher import (
    generate_synthetic_room,
    cartesian_to_rplidar_format,
    transform_robot_observation,
)


class TestOdometryScanMatcherIntegration(unittest.TestCase):

    def setUp(self):
        self.tracker = LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0)
        # Synthetic room: 4m x 4m with 60 points per wall (240 points)
        self.room_points = generate_synthetic_room(width=4.0, length=4.0, points_per_wall=60)
        self.baseline_scan = cartesian_to_rplidar_format(self.room_points)

    def test_stationary_scans_zero_drift(self):
        """Stationary scans must not cause position creep, even when is_executing is True."""
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)

        # Baseline seed
        self.tracker.update_from_scan(self.baseline_scan, commanded_action="IDLE", dt=0.1, is_executing=False)

        # 10 identical stationary scans
        for i in range(10):
            d, moving, pose = self.tracker.update_from_scan(
                self.baseline_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
            )
            self.assertEqual(pose["x"], 0.0)
            self.assertEqual(pose["y"], 0.0)
            self.assertEqual(pose["theta"], 0.0)
            self.assertFalse(moving, f"Stationary scan reported moving=True at iteration {i}")
            self.assertAlmostEqual(d, 0.0, delta=0.001)

    def test_ack_rejection_locks_pose(self):
        """When is_executing=False (command rejected/not ACKed), pose must stay frozen."""
        self.tracker.reset(x=1.5, y=2.0, theta=45.0)

        # Even if scan has changed physically:
        robot_pts = transform_robot_observation(self.room_points, dx=0.15, dy=0.0, dtheta_deg=0.0)
        moved_scan = cartesian_to_rplidar_format(robot_pts)

        d, moving, pose = self.tracker.update_from_scan(
            moved_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=False
        )

        self.assertEqual(pose["x"], 1.5, "X advanced despite is_executing=False!")
        self.assertEqual(pose["y"], 2.0, "Y advanced despite is_executing=False!")
        self.assertEqual(pose["theta"], 45.0, "Theta advanced despite is_executing=False!")
        self.assertFalse(moving)
        self.assertEqual(d, 0.0)

    def test_forward_movement_tracking(self):
        """Pure forward translation along +X axis (+0.10 m per scan)."""
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)

        # Initialize baseline
        self.tracker.update_from_scan(self.baseline_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True)

        # Step 1: Advance by +0.10m
        pts_step1 = transform_robot_observation(self.room_points, dx=0.10, dy=0.0, dtheta_deg=0.0)
        scan1 = cartesian_to_rplidar_format(pts_step1)
        d1, moving1, pose1 = self.tracker.update_from_scan(
            scan1, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
        )

        self.assertTrue(moving1)
        self.assertAlmostEqual(d1, 0.10, delta=0.01)
        self.assertAlmostEqual(pose1["x"], 0.10, delta=0.01)
        self.assertAlmostEqual(pose1["y"], 0.0, delta=0.01)
        self.assertAlmostEqual(pose1["theta"], 0.0, delta=0.2)
        self.assertFalse(self.tracker.is_degenerate)

    def test_lateral_movement_tracking(self):
        """Lateral translation (+0.08 m along +Y axis)."""
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)
        self.tracker.update_from_scan(self.baseline_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True)

        pts_lat = transform_robot_observation(self.room_points, dx=0.0, dy=0.08, dtheta_deg=0.0)
        scan_lat = cartesian_to_rplidar_format(pts_lat)
        d, moving, pose = self.tracker.update_from_scan(
            scan_lat, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
        )

        self.assertTrue(moving)
        self.assertAlmostEqual(pose["x"], 0.0, delta=0.01)
        self.assertAlmostEqual(pose["y"], 0.08, delta=0.01)
        self.assertAlmostEqual(pose["theta"], 0.0, delta=0.2)

    def test_curved_movement_with_rotation(self):
        """Forward curved turn: dx=+0.10m, dy=+0.02m, dtheta=+5.0 deg."""
        self.tracker.reset(x=1.0, y=0.5, theta=30.0)
        self.tracker.update_from_scan(self.baseline_scan, commanded_action="TURN_LEFT", dt=0.1, is_executing=True)

        # Motion relative to reference frame: dx=0.10, dy=0.02, dtheta=5.0
        pts_curve = transform_robot_observation(self.room_points, dx=0.10, dy=0.02, dtheta_deg=5.0)
        scan_curve = cartesian_to_rplidar_format(pts_curve)

        d, moving, pose = self.tracker.update_from_scan(
            scan_curve, commanded_action="TURN_LEFT", dt=0.1, is_executing=True
        )

        self.assertTrue(moving)
        self.assertAlmostEqual(pose["theta"], 35.0, delta=0.3)

        # Expected world displacement from theta=30 deg:
        # dx_world = 0.10 * cos(30°) - 0.02 * sin(30°) = 0.10 * 0.866 - 0.02 * 0.5 = 0.0766
        # dy_world = 0.10 * sin(30°) + 0.02 * cos(30°) = 0.10 * 0.5 + 0.02 * 0.866 = 0.0673
        expected_x = 1.0 + (0.10 * math.cos(math.radians(30)) - 0.02 * math.sin(math.radians(30)))
        expected_y = 0.5 + (0.10 * math.sin(math.radians(30)) + 0.02 * math.cos(math.radians(30)))

        self.assertAlmostEqual(pose["x"], expected_x, delta=0.015)
        self.assertAlmostEqual(pose["y"], expected_y, delta=0.015)

    def test_parallel_wall_aisle_degeneracy_and_uncertainty(self):
        """
        Supermarket parallel aisle: walls at Y = +1.0m and Y = -1.0m.
        Verify:
        - is_degenerate = True, degeneracy_axis = 'x'.
        - has_longitudinal_uncertainty = True.
        - Forward displacement does not accumulate unconstrained fake numbers.
        - Lateral drift (dy) and heading (dtheta) ARE corrected.
        """
        pts_x = np.linspace(-5.0, 5.0, 100)
        wall_north = np.column_stack([pts_x, np.full_like(pts_x, 1.0)])
        wall_south = np.column_stack([pts_x, np.full_like(pts_x, -1.0)])
        aisle_pts = np.vstack([wall_north, wall_south])

        ref_aisle = cartesian_to_rplidar_format(aisle_pts)
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)
        self.tracker.update_from_scan(ref_aisle, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True)

        # Cart moves forward 0.15m (unconstrained), drifts left 0.03m (constrained), turns +2.0 deg (constrained)
        cur_pts = transform_robot_observation(aisle_pts, dx=0.15, dy=0.03, dtheta_deg=2.0)
        cur_scan = cartesian_to_rplidar_format(cur_pts)

        d, moving, pose = self.tracker.update_from_scan(
            cur_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
        )

        self.assertTrue(self.tracker.is_degenerate, "Failed to detect aisle degeneracy!")
        self.assertEqual(self.tracker.degeneracy_axis, "x")
        self.assertTrue(self.tracker.has_longitudinal_uncertainty, "Longitudinal uncertainty not flagged!")

        # Lateral drift must be constrained and corrected:
        self.assertAlmostEqual(pose["y"], 0.03, delta=0.015)
        # Heading must be constrained and corrected:
        self.assertAlmostEqual(pose["theta"], 2.0, delta=0.3)
        # Longitudinal X must NOT assume unconstrained 0.15m:
        self.assertNotAlmostEqual(pose["x"], 0.15, delta=0.01,
                                 msg="Aisle longitudinal movement was falsely treated as reliable!")

    def test_invalid_scans_fallback_and_recovery(self):
        """
        Verify that tracker handles:
        1. None or empty scan without crashing.
        2. Sparse scan (< 10 points) without crashing.
        3. Recovers smoothly back to 2D scan matching when valid scans resume.
        """
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)
        self.tracker.update_from_scan(self.baseline_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True)

        # 1. Invalid scan (None)
        d_none, moving_none, pose_none = self.tracker.update_from_scan(
            None, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
        )
        self.assertEqual(d_none, 0.0)
        self.assertEqual(pose_none["x"], 0.0)

        # 2. Sparse scan (only 2 points)
        sparse_scan = [(15, 0.0, 2000.0), (15, 180.0, 2000.0)]
        d_sparse, moving_sparse, pose_sparse = self.tracker.update_from_scan(
            sparse_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
        )
        self.assertEqual(d_sparse, 0.0)
        self.assertEqual(pose_sparse["x"], 0.0)

        # 3. Recovery: valid scan with motion resume
        self.tracker.update_from_scan(self.baseline_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True)
        pts_rec = transform_robot_observation(self.room_points, dx=0.08, dy=0.0, dtheta_deg=0.0)
        scan_rec = cartesian_to_rplidar_format(pts_rec)

        d_rec, moving_rec, pose_rec = self.tracker.update_from_scan(
            scan_rec, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
        )
        self.assertTrue(moving_rec, "Tracker failed to recover after invalid scans!")
        self.assertAlmostEqual(d_rec, 0.08, delta=0.01)
        self.assertAlmostEqual(pose_rec["x"], 0.08, delta=0.01)

    def test_rejected_matches_handling(self):
        """If scan matching diverges or returns invalid (e.g. random noise), pose does not corrupt."""
        self.tracker.reset(x=0.5, y=0.5, theta=10.0)
        self.tracker.update_from_scan(self.baseline_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True)

        # Completely unrelated random scatter scan
        np.random.seed(99)
        random_angles = np.random.uniform(0, 360, 50)
        random_dists = np.random.uniform(500, 4000, 50)
        noise_scan = [(15, float(a), float(d)) for a, d in zip(random_angles, random_dists)]

        d, moving, pose = self.tracker.update_from_scan(
            noise_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
        )

        # Pose must remain stable, not jump wildly
        self.assertAlmostEqual(pose["x"], 0.5, delta=0.05)
        self.assertAlmostEqual(pose["y"], 0.5, delta=0.05)

    def test_multi_step_trajectory_integration(self):
        """Multi-step continuous motion: cart executes 3 forward steps and 2 curved turn steps."""
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)

        # Initial seed
        current_world_pts = self.room_points.copy()
        current_scan = cartesian_to_rplidar_format(current_world_pts)
        self.tracker.update_from_scan(current_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True)

        total_dx = 0.0
        # 3 straight steps of 0.05m
        for step in range(3):
            total_dx += 0.05
            current_world_pts = transform_robot_observation(self.room_points, dx=total_dx, dy=0.0, dtheta_deg=0.0)
            current_scan = cartesian_to_rplidar_format(current_world_pts)
            d, moving, pose = self.tracker.update_from_scan(
                current_scan, commanded_action="MOVE_FORWARD", dt=0.1, is_executing=True
            )
            self.assertTrue(moving)
            self.assertAlmostEqual(pose["x"], total_dx, delta=0.015)
            self.assertAlmostEqual(pose["y"], 0.0, delta=0.01)
            self.assertAlmostEqual(pose["theta"], 0.0, delta=0.3)

        self.assertAlmostEqual(pose["x"], 0.15, delta=0.015)

    def test_moving_to_moving_transitions_never_drop_motion(self):
        """
        Reproduces ORD_0172 odometry drift where 103/103 MOVING -> MOVING transitions
        (e.g. MOVE_FORWARD -> TURN_RIGHT -> MOVE_FORWARD -> MOVE_BACKWARD) dropped real
        physical displacement/rotation. Verifies continuous 2D scan matching preserves
        accurate (x, y, theta) across EVERY moving transition while IDLE -> MOVE still re-seeds.
        """
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)
        # Seed baseline on IDLE -> MOVE_FORWARD
        self.tracker.update_from_scan(
            self.baseline_scan, commanded_action="MOVE_FORWARD", dt=0.13, is_executing=True, scan_sequence=1
        )

        # Sequence of continuous moving transitions with real physical motion on EVERY step:
        # 1. MOVE_FORWARD (+0.08, 0.00, 0 deg)
        # 2. TURN_RIGHT   (+0.14, -0.02, -6 deg)  <- transition! Must NOT be dropped!
        # 3. MOVE_FORWARD (+0.22, -0.03, -6 deg)  <- transition! Must NOT be dropped!
        # 4. TURN_LEFT    (+0.28, -0.02,  0 deg)  <- transition! Must NOT be dropped!
        # 5. MOVE_BACKWARD(+0.20, -0.02,  0 deg)  <- transition! Must NOT be dropped!
        steps = [
            ("MOVE_FORWARD", 0.08, 0.00, 0.0),
            ("TURN_RIGHT", 0.14, -0.02, -6.0),
            ("MOVE_FORWARD", 0.22, -0.03, -6.0),
            ("TURN_LEFT", 0.28, -0.02, 0.0),
            ("MOVE_BACKWARD", 0.20, -0.02, 0.0),
        ]
        for seq_idx, (cmd, wx, wy, wth) in enumerate(steps, start=2):
            pts = transform_robot_observation(self.room_points, dx=wx, dy=wy, dtheta_deg=wth)
            scan = cartesian_to_rplidar_format(pts)
            d, moving, pose = self.tracker.update_from_scan(
                scan, commanded_action=cmd, dt=0.13, is_executing=True, scan_sequence=seq_idx
            )
            self.assertTrue(moving, f"Transition to {cmd} (seq={seq_idx}) falsely dropped real movement!")
            self.assertAlmostEqual(pose["x"], wx, delta=0.025, msg=f"X drifted on {cmd} seq={seq_idx}")
            self.assertAlmostEqual(pose["y"], wy, delta=0.025, msg=f"Y drifted on {cmd} seq={seq_idx}")
            self.assertAlmostEqual(pose["theta"], wth, delta=1.0, msg=f"Theta drifted on {cmd} seq={seq_idx}")

    def test_resume_from_stop_and_single_rejected_match_preserve_pose(self):
        """
        Reproduces ORD_0243 odometry drift sources:
        1. `STOP -> MOVE_BACKWARD` when a valid stationary `last_scan` already exists must
           immediately match the first moving scan instead of throwing away real displacement.
        2. A single transient bad scan match must preserve `last_scan` so the very next clean
           scan recovers the full real displacement instead of dropping it permanently.
        """
        self.tracker.reset(x=0.0, y=0.0, theta=0.0)
        # Seed baseline while STOPPED
        self.tracker.update_from_scan(
            self.baseline_scan, commanded_action="STOP", dt=0.13, is_executing=False, scan_sequence=1
        )
        # First tick resuming MOVE_BACKWARD (-0.08m) must NOT drop motion!
        pts_rev = transform_robot_observation(self.room_points, dx=-0.08, dy=0.0, dtheta_deg=0.0)
        scan_rev = cartesian_to_rplidar_format(pts_rev)
        d_r, moving_r, pose_r = self.tracker.update_from_scan(
            scan_rev, commanded_action="MOVE_BACKWARD", dt=0.15, is_executing=True, scan_sequence=2
        )
        self.assertTrue(moving_r, "First tick resuming from STOP dropped real reverse displacement!")
        self.assertAlmostEqual(pose_r["x"], -0.08, delta=0.02)

        # Transient corrupted scan (too few points -> rejected match) must NOT clobber last_scan!
        bad_scan = [(15, 0.0, 2000.0), (15, 90.0, 2000.0)]
        self.tracker.update_from_scan(
            bad_scan, commanded_action="MOVE_BACKWARD", dt=0.15, is_executing=True, scan_sequence=3
        )
        # Next clean scan at -0.16m total recovers the full displacement from -0.08m -> -0.16m!
        pts_rev2 = transform_robot_observation(self.room_points, dx=-0.16, dy=0.0, dtheta_deg=0.0)
        scan_rev2 = cartesian_to_rplidar_format(pts_rev2)
        _, moving_r2, pose_r2 = self.tracker.update_from_scan(
            scan_rev2, commanded_action="MOVE_BACKWARD", dt=0.15, is_executing=True, scan_sequence=4
        )
        self.assertTrue(moving_r2)
        self.assertAlmostEqual(pose_r2["x"], -0.16, delta=0.025)


if __name__ == "__main__":
    unittest.main()
