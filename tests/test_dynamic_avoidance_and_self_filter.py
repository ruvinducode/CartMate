#!/usr/bin/env python3
"""
CartMate Offline Tests — Dynamic Obstacle Avoidance & Geometric LiDAR Self-Filtering
====================================================================================
Strictly offline verification suite (zero hardware, zero /dev/ttyACM0 or /dev/ttyUSB0):

Phase 1 — Dynamic Forward/Turn Alternative-Path Obstacle Avoidance:
1. Obstacle ahead & slightly left -> smoothly selects TURN_RIGHT (CURVING_RIGHT) via
   TemporaryAlternativeWaypoint without stopping, keeping original MQTT destination immutable.
2. Obstacle ahead & slightly right -> smoothly selects TURN_LEFT (CURVING_LEFT), keeping
   original MQTT destination immutable.
3. Full closed-loop simulation: cart encounters static mid-route obstacle, curves around it,
   drives past it (FOLLOWING_ALTERNATIVE_PATH), clears temporary waypoint, re-aligns to
   immutable SHELF_A destination, and reaches goal (TARGET_REACHED).
4. Dead-end (all forward + left + right trajectories blocked by obstacles) -> holds STOP
   (OBSTACLE_BLOCKED) and latches explicit OBSTACLE_BLOCKED_FAULT at >= 8.0 s.
5. Side blind gap (> 10.0 deg) blocks turning into unknown space (fail-closed).

Phase 2 — Geometric LiDAR Self-Component Filtering & Validated Reverse Gate:
6. Geometric `is_chassis_self_return` classifies rear chassis self-returns (`159 deg @ 298 mm`
   and `196 deg @ 300 mm`) as `is_self_return=True` (`self_chassis_points`), preserves raw
   `raw_points` and `valid_rays` stopping range intact, and NEVER uses a blanket `d < 0.31m`
   rule (external side obstacle at `r=0.175m` and rear obstacle `2cm` past rear bumper at
   `x=-0.10m` remain in `external_obstacle_points` and trigger COLLISION).
7. Real captured Boost scans (`boost_verification_raw.csv`): `CURVING_LEFT` and `CURVING_RIGHT`
   swept-path collision checks pass 20/20 after geometric self-return filtering (eliminating
   fake Pose-0 self-collisions).
8. Reverse navigation remains disabled by default (`enable_reverse_navigation=False`);
   `_evaluate_candidate_coverage("MOVE_BACKWARD")` validates the full rear swept path;
   on real captured Boost scans, reverse STILL fails 0/20 (`OCCLUDED_BEHIND_RETURN`) because
   unknown space behind the ~300 mm rear chassis components is NEVER hidden; when explicitly
   enabled in a fully observed 360-deg environment, reverse succeeds ONLY when rear swept
   footprint is both collision-free and coverage-verified (rejecting rear obstacles and >10 deg
   rear gaps even when front ultrasonics read clear 250 cm).
"""

import csv
import math
import os
import sys
import unittest
from collections import defaultdict
from typing import List, Optional, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
)
from navigation.coverage_validator import CandidateCoverageValidator
from navigation.geometry import CartDimensions, Point2D, Pose2D, local_to_lidar, world_to_local
from navigation.lidar_scan_snapshot import LidarScanSnapshot, is_chassis_self_return
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from navigation.swept_path_validator import SweptPathValidator

BOOST_CAPTURE_CSV = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "logs",
        "lidar_boost_verification_20261125_102218",
        "boost_verification_raw.csv",
    )
)


def _fresh_us(dist_cm: float = 250.0) -> dict:
    return {
        "F": dist_cm,
        "B": dist_cm,
        "L": dist_cm,
        "R": dist_cm,
        "is_fresh": True,
        "age_s": 0.05,
    }


def _make_controller(**kwargs) -> NavigationController:
    return NavigationController(
        path_planner=PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0),
        obstacle_detector=ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0),
        odometry_tracker=LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0),
        **kwargs,
    )


def _make_dense_scan_with_local_obstacles(
    local_obstacles: Optional[List[Tuple[float, float]]] = None,
    *,
    default_range_m: float = 3.5,
    step_deg: float = 2.0,
    skip_sector_deg: Optional[Tuple[float, float]] = None,
    extra_polar_mm: Optional[List[Tuple[int, float, float]]] = None,
) -> List[Tuple[int, float, float]]:
    """Builds a dense 360-deg raw scan (2 deg step) with optional cart-local obstacles."""
    dims = CartDimensions()
    raw: List[Tuple[int, float, float]] = []
    for i in range(int(round(360.0 / step_deg))):
        ang = (i * step_deg) % 360.0
        if skip_sector_deg is not None:
            lo, hi = skip_sector_deg
            if lo <= ang <= hi:
                continue
        raw.append((15, ang, default_range_m * 1000.0))

    if local_obstacles:
        for lx, ly in local_obstacles:
            sp = local_to_lidar(Point2D(lx, ly), dimensions=dims)
            r_mm = math.hypot(sp.x, sp.y) * 1000.0
            b_deg = math.degrees(math.atan2(sp.y, sp.x)) % 360.0
            raw = [pt for pt in raw if abs(((pt[1] - b_deg + 180.0) % 360.0) - 180.0) > 1.2]
            raw.append((15, b_deg, r_mm))

    if extra_polar_mm:
        raw.extend(extra_polar_mm)
    return raw


class TestDynamicAvoidanceAndSelfFilter(unittest.TestCase):
    """Offline tests for Phase 1 smart obstacle bypass & Phase 2 geometric self-filtering/reverse."""

    # ------------------------------------------------------------------
    # Phase 1: Forward/Turn Alternative-Path Obstacle Avoidance
    # ------------------------------------------------------------------
    def test_01_obstacle_ahead_left_smoothly_curves_right_preserving_destination(self):
        nav = _make_controller()
        nav.reset_target(2.0, 0.0, now=10.0)

        # Obstacle ahead and slightly left blocks STRAIGHT_FORWARD and CURVING_LEFT, leaving CURVING_RIGHT clear
        scan = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(0.72, 0.12), (0.72, 0.32)],
            extra_polar_mm=[(15, 159.0, 298.0), (15, 196.0, 300.0)],  # Include real rear self-returns!
        )
        cmd, act, diag = nav.compute_step(
            scan=scan,
            us_data=_fresh_us(),
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd, "TURN_RIGHT")
        self.assertEqual(act, "OBSTACLE_AVOIDING")
        self.assertIsNotNone(nav.temporary_bypass_waypoint)
        self.assertTrue(diag["avoidance_active"])
        # Original MQTT destination MUST remain strictly immutable
        self.assertEqual((diag["target_x"], diag["target_y"]), (2.0, 0.0))
        self.assertEqual((diag["original_target_x"], diag["original_target_y"]), (2.0, 0.0))
        self.assertEqual(diag["coverage_mode"], "FULL_SWEPT_PATH")
        self.assertTrue(diag["coverage_is_covered"])

    def test_02_obstacle_ahead_right_smoothly_curves_left_preserving_destination(self):
        nav = _make_controller()
        nav.reset_target(2.0, 0.0, now=10.0)

        scan = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(0.72, -0.12), (0.72, -0.32)],
            extra_polar_mm=[(15, 159.0, 298.0), (15, 196.0, 300.0)],
        )
        cmd, act, diag = nav.compute_step(
            scan=scan,
            us_data=_fresh_us(),
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd, "TURN_LEFT")
        self.assertEqual(act, "OBSTACLE_AVOIDING")
        self.assertIsNotNone(nav.temporary_bypass_waypoint)
        self.assertEqual((diag["target_x"], diag["target_y"]), (2.0, 0.0))

    def test_03_closed_loop_bypass_passes_obstacle_and_reaches_original_destination(self):
        """
        Full kinematic closed-loop simulation:
        Cart starts at (0, 0, 0 deg) targeting immutable SHELF_A = (2.20, 0.00).
        A static obstacle cluster sits in world frame at x=0.80, y in [-0.15, -0.02].
        Cart curves left around the obstacle without stopping, passes it via
        FOLLOWING_ALTERNATIVE_PATH, clears the temporary waypoint, re-aligns toward
        SHELF_A, and reaches TARGET_REACHED!
        """
        nav = _make_controller(reach_tolerance=0.25)
        target_x, target_y = 2.20, 0.00
        nav.reset_target(target_x, target_y, now=0.0)
        world_obstacles = [(0.80, -0.02), (0.80, -0.15), (0.85, -0.08)]

        cx, cy, ctheta_deg = 0.0, 0.0, 0.0
        seen_actions = set()
        reached = False

        for step in range(1, 80):
            t_now = step * 0.12
            pose_w = Pose2D(cx, cy, math.radians(ctheta_deg))
            # Project world obstacles into current cart-local frame
            local_obs = []
            for ox, oy in world_obstacles:
                lp = world_to_local(Point2D(ox, oy), pose_w)
                if math.hypot(lp.x, lp.y) < 3.0:
                    local_obs.append((lp.x, lp.y))

            scan = _make_dense_scan_with_local_obstacles(
                local_obstacles=local_obs,
                extra_polar_mm=[(15, 159.0, 298.0), (15, 196.0, 300.0)],
            )
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=_fresh_us(),
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=100.0 + t_now,
            )
            seen_actions.add(act)
            # Original destination never mutates
            self.assertEqual((diag["target_x"], diag["target_y"]), (target_x, target_y))

            if cmd == "REACHED":
                reached = True
                break

            # Must never freeze at STOP when a clean bypass around the obstacle exists
            self.assertIn(cmd, ("MOVE_FORWARD", "TURN_LEFT", "TURN_RIGHT"), f"Unexpected STOP at step {step}: {act} ({diag['obstacle_reason']})")

            # Advance kinematic pose (simulating real physical motion observed by tracker)
            dt = 0.12
            if cmd == "MOVE_FORWARD":
                ds = 0.055
                cx += ds * math.cos(math.radians(ctheta_deg))
                cy += ds * math.sin(math.radians(ctheta_deg))
            elif cmd == "TURN_LEFT":
                ds = 0.04
                dth = math.degrees(ds / 0.65)
                cx += ds * math.cos(math.radians(ctheta_deg + dth * 0.5))
                cy += ds * math.sin(math.radians(ctheta_deg + dth * 0.5))
                ctheta_deg += dth
            elif cmd == "TURN_RIGHT":
                ds = 0.04
                dth = -math.degrees(ds / 0.65)
                cx += ds * math.cos(math.radians(ctheta_deg + dth * 0.5))
                cy += ds * math.sin(math.radians(ctheta_deg + dth * 0.5))
                ctheta_deg += dth

            nav.tracker.x = cx
            nav.tracker.y = cy
            nav.tracker.theta = ctheta_deg
            nav.tracker.last_update_was_duplicate = False

            # Verify cart never came within 0.18 m of any obstacle point!
            for ox, oy in world_obstacles:
                self.assertGreater(math.hypot(cx - ox, cy - oy), 0.18)

        self.assertTrue(reached, f"Cart failed to bypass obstacle and reach destination; final=({cx:.2f},{cy:.2f},{ctheta_deg:.1f}), seen={seen_actions}")
        self.assertIn("OBSTACLE_AVOIDING", seen_actions)
        self.assertLessEqual(math.hypot(target_x - cx, target_y - cy), 0.25)

    def test_04_dead_end_all_alternatives_blocked_holds_stop_and_latches_fault(self):
        nav = _make_controller(max_obstacle_block_duration_s=2.0)
        nav.reset_target(2.0, 0.0, now=10.0)
        # Wall of obstacles blocking straight, left curve, and right curve
        scan = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(0.65, 0.0), (0.65, 0.22), (0.65, 0.42), (0.65, -0.22), (0.65, -0.42)]
        )

        cmds, acts = [], []
        for step in range(12):
            t_now = 10.0 + step * 0.25
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=_fresh_us(),
                target_x=2.0,
                target_y=0.0,
                now=t_now,
                scan_sequence=step + 1,
                scan_timestamp_monotonic=100.0 + step * 0.25,
            )
            cmds.append(cmd)
            acts.append(act)

        self.assertTrue(all(c == "STOP" for c in cmds))
        self.assertIn("OBSTACLE_BLOCKED", acts)
        self.assertEqual(acts[-1], "OBSTACLE_BLOCKED_FAULT")
        self.assertTrue(nav.mission_aborted)

    def test_05_blind_side_sector_blocks_turn_into_unknown_space(self):
        nav = _make_controller()
        nav.reset_target(2.0, 0.0, now=10.0)
        # Right curve blocked by obstacle; left side has a 25 deg unobserved blind gap (65..90 deg)
        scan = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(0.68, -0.05), (0.68, -0.28)],
            skip_sector_deg=(65.0, 90.0),
        )
        cmd, act, _ = nav.compute_step(
            scan=scan,
            us_data=_fresh_us(),
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd, "STOP")
        self.assertIn(act, ("OBSTACLE_BLOCKED", "UNKNOWN_SPACE_COVERAGE"))

    # ------------------------------------------------------------------
    # Phase 2: Geometric Self-Return Filtering & Validated Reverse Gate
    # ------------------------------------------------------------------
    def test_06_geometric_self_return_filter_preserves_close_external_obstacles_and_metadata(self):
        dims = CartDimensions()
        # Self-returns strictly inside [-0.080, +0.310] x [-0.155, +0.155]
        self.assertTrue(is_chassis_self_return(Point2D(-0.039, 0.106), dims))
        self.assertTrue(is_chassis_self_return(Point2D(-0.048, -0.083), dims))
        # Close external obstacles (< 0.31m from LiDAR on sides, or 2cm behind rear bumper!) MUST NOT be filtered!
        self.assertFalse(is_chassis_self_return(Point2D(0.240, 0.175), dims))   # r=0.175m (< 0.31m!) just outside left rail
        self.assertFalse(is_chassis_self_return(Point2D(-0.100, 0.000), dims))  # 2 cm behind rear bumper (r=0.340m)
        self.assertFalse(is_chassis_self_return(Point2D(0.330, 0.000), dims))   # 2 cm ahead of front bumper

        raw = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(-0.100, 0.000), (0.240, 0.175)],
            extra_polar_mm=[(15, 159.0, 298.0), (15, 196.0, 300.0)],
        )
        snap = LidarScanSnapshot.from_raw_scan(raw, sequence_number=7, timestamp_monotonic=50.0)

        # Raw points & valid_rays preserved 100% intact (never destroyed)
        self.assertEqual(len(snap.raw_points), len(raw))
        self.assertEqual(snap.filtering_stats.self_chassis_points, 2)
        self.assertEqual(len(snap.self_chassis_points), 2)
        self.assertEqual(
            snap.filtering_stats.valid_usable_points,
            snap.filtering_stats.self_chassis_points + snap.filtering_stats.external_usable_points,
        )
        self_rays = [r for r in snap.valid_rays if r.is_self_return]
        self.assertEqual(len(self_rays), 2)
        # Close external rear obstacle (-0.10, 0.0) triggers COLLISION on reverse candidate!
        gen = CandidateTrajectoryGenerator(default_turning_radius_m=0.65, default_margin=0.05)
        rev_traj = gen.generate_reverse_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.35)
        rev_ev = gen.evaluate_candidate(CandidatePathType.STRAIGHT_REVERSE, rev_traj, snap, now_monotonic=50.1)
        self.assertEqual(rev_ev.evaluation, CandidateSafetyEvaluation.COLLISION)

    def test_07_real_boost_scans_eliminate_fake_pose0_turn_self_collision_yet_keep_reverse_fail_closed(self):
        self.assertTrue(os.path.exists(BOOST_CAPTURE_CSV))
        revs = defaultdict(list)
        with open(BOOST_CAPTURE_CSV, "r", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                d = float(r["distance_mm"])
                if d > 0:
                    revs[int(r["revolution_index"])].append((int(r["quality"]), float(r["angle_deg"]), d))

        dims = CartDimensions()
        sv = SweptPathValidator(geometry=dims, default_margin=0.05)
        cv = CandidateCoverageValidator(swept_validator=sv, max_angular_gap_deg=10.0)
        gen = CandidateTrajectoryGenerator(
            validator=sv, default_turning_radius_m=0.65, default_margin=0.05, coverage_validator=cv
        )
        left_traj = gen.generate_curving_candidate(Pose2D(0.0, 0.0, 0.0), "left", 0.65, 0.45)
        right_traj = gen.generate_curving_candidate(Pose2D(0.0, 0.0, 0.0), "right", 0.65, 0.45)
        rev_traj = gen.generate_reverse_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.35)

        left_col_safe = right_col_safe = rev_pass = 0
        for ri in sorted(revs.keys()):
            snap = LidarScanSnapshot.from_raw_scan(revs[ri], sequence_number=ri, timestamp_monotonic=100.0)
            self.assertGreaterEqual(snap.filtering_stats.self_chassis_points, 1)
            if sv.validate_trajectory(left_traj, snap.external_obstacle_points, margin=0.05).is_safe:
                left_col_safe += 1
            if sv.validate_trajectory(right_traj, snap.external_obstacle_points, margin=0.05).is_safe:
                right_col_safe += 1
            rev_ev = gen.evaluate_candidate(
                CandidatePathType.STRAIGHT_REVERSE, rev_traj, snap, margin=0.05, now_monotonic=100.1
            )
            if rev_ev.evaluation == CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS:
                rev_pass += 1

        # All 20/20 Boost revolutions are now free of fake Pose-0 self-collisions on turns!
        self.assertEqual(left_col_safe, 20)
        self.assertEqual(right_col_safe, 20)
        # Yet reverse STILL fails 0/20 fail-closed because unknown space behind ~300mm rear parts is NOT hidden!
        self.assertEqual(rev_pass, 0)

    def test_08_reverse_disabled_by_default_and_validated_when_explicitly_enabled(self):
        # Default: reverse disabled
        nav_default = _make_controller()
        self.assertFalse(nav_default.enable_reverse_navigation)

        # Explicitly enabled: succeeds ONLY when all forward/turn paths are blocked AND rear is 100% clear & covered
        nav_rev = _make_controller(enable_reverse_navigation=True, reverse_distance_m=0.35)
        nav_rev.reset_target(2.0, 0.0, now=10.0)
        trapped_front_clear_rear = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(0.65, 0.0), (0.65, 0.25), (0.65, 0.45), (0.65, -0.25), (0.65, -0.45)]
        )
        cmd_ok, act_ok, diag_ok = nav_rev.compute_step(
            scan=trapped_front_clear_rear,
            us_data=_fresh_us(250.0),
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_ok, "MOVE_BACKWARD")
        self.assertEqual(act_ok, "REVERSING_VALIDATED")
        self.assertEqual(diag_ok["coverage_mode"], "FULL_REAR_SWEPT_PATH")
        self.assertTrue(diag_ok["coverage_is_covered"])

        # Reject reverse when an external obstacle sits behind the cart (-0.25m, 0.0), even with clear front ultrasonics!
        trapped_with_rear_obs = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(0.65, 0.0), (0.65, 0.25), (0.65, 0.45), (0.65, -0.25), (0.65, -0.45), (-0.25, 0.0)]
        )
        cmd_blk, act_blk, _ = nav_rev.compute_step(
            scan=trapped_with_rear_obs,
            us_data=_fresh_us(250.0),
            target_x=2.0,
            target_y=0.0,
            now=10.2,
            scan_sequence=2,
            scan_timestamp_monotonic=100.1,
        )
        self.assertEqual(cmd_blk, "STOP")
        self.assertEqual(act_blk, "OBSTACLE_BLOCKED")

        # Reject reverse when rear sector has > 10.0 deg unobserved angular gap (172..188 deg)
        trapped_with_rear_gap = _make_dense_scan_with_local_obstacles(
            local_obstacles=[(0.65, 0.0), (0.65, 0.25), (0.65, 0.45), (0.65, -0.25), (0.65, -0.45)],
            skip_sector_deg=(172.0, 188.0),
        )
        cmd_gap, act_gap, _ = nav_rev.compute_step(
            scan=trapped_with_rear_gap,
            us_data=_fresh_us(250.0),
            target_x=2.0,
            target_y=0.0,
            now=10.3,
            scan_sequence=3,
            scan_timestamp_monotonic=100.2,
        )
        self.assertEqual(cmd_gap, "STOP")
        self.assertEqual(act_gap, "OBSTACLE_BLOCKED")


if __name__ == "__main__":
    unittest.main()
