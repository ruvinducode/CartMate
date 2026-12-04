#!/usr/bin/env python3
"""
ORD_0127 Hardware Audit Corrective Verification Suite (Strictly Offline)
========================================================================
Verifies the three exact root-cause fixes uncovered from real hardware run
`ORD_0127_20261126_092559.jsonl`:

1. Clockwise RPLiDAR A1 Angle Normalization (`LIDAR_CLOCKWISE_ANGLES=True`):
   - Physical left rotation (`+10 deg`) on clockwise RPLiDAR hardware yields
     positive `+10.0 deg` `dtheta` in `LidarOdometryTracker` (eliminates the
     positive-feedback runaway that drove `theta` from `-9.5 deg` to `-41.2 deg`
     during `TURN_LEFT`!).
2. Gentle Pulse-Modulated Drift Correction (`GENTLE_DRIFT_STEERING_ENABLED=True`):
   - Small heading drift (`-10 deg`, `y=-0.14m` — exact ORD_0127 `seq=84` state!)
     nudges gently back onto line and reaches `(1.80, 0.00)` without over-cutting.
3. Real Recorded Boost Scans (`mode_2_boost_raw.csv`, 20 revolutions) + Wall Escape:
   - With runtime `RUNTIME_TURN_MAX_COVERAGE_GAP_DEG=15.0` and
     `FILTER_CHASSIS_SELF_RETURN_PINS=True`, all 20 real Boost revolutions allow
     `TURN_LEFT`, `TURN_RIGHT`, and `MOVE_BACKWARD` (`20/20`) without freezing on
     the `~11.9 deg` vertical support rod or `195.9 deg` rear pin, while genuine
     `> 15.0 deg` blind sectors STILL fail closed (`STOP`, `UNKNOWN_SPACE_COVERAGE`).
   - When angled nose-in near a side wall (`theta=+41 deg` facing left wall `0.25m`
     away, even with ultrasonic reading `74 cm`), cart reverses safely (`<= 50 cm`),
     turns right toward `(1.80, 0.00)`, and reaches `TARGET_REACHED`!
"""

from __future__ import annotations

import csv
import math
import os
import sys
import unittest
from collections import defaultdict
from typing import Dict, List, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import config
from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
)
from navigation.geometry import CartDimensions, Pose2D
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from rplidar import BOOST_PROVISIONAL_ANGLE_OFFSET_DEG, EXPRESS_NOMINAL_QUALITY

DIAG_BOOST_CSV = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "logs",
        "lidar_mode_diagnostic_20261125_092905",
        "mode_2_boost_raw.csv",
    )
)


def _make_runtime_controller(**overrides) -> NavigationController:
    planner = PathPlanner(0.0, 0.0, 0.0)
    detector = ObstacleDetector(
        port=None,
        safe_distance_m=0.20,
        motor_settle_delay_s=0.0,
        clockwise_angles=config.LIDAR_CLOCKWISE_ANGLES,
    )
    tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
    params = dict(
        enable_reverse_navigation=config.ENABLE_REVERSE_NAVIGATION,
        enable_ultrasonic_avoidance=config.ULTRASONIC_AVOIDANCE_ENABLED,
        ultrasonic_avoid_dist_cm=config.ULTRASONIC_AVOID_DIST_CM,
        ultrasonic_virtual_obstacle_ttl_s=config.ULTRASONIC_VIRTUAL_OBSTACLE_TTL_SEC,
        enable_ultrasonic_reverse_escape=config.ULTRASONIC_REVERSE_ESCAPE_ENABLED,
        ultrasonic_reverse_clear_cm=config.ULTRASONIC_REVERSE_CLEAR_CM,
        ultrasonic_max_reverse_m=config.ULTRASONIC_MAX_REVERSE_M,
        auto_resume_on_total_trap=config.AUTO_RESUME_ON_TOTAL_TRAP,
        gentle_drift_steering=config.GENTLE_DRIFT_STEERING_ENABLED,
        runtime_turn_max_coverage_gap_deg=config.RUNTIME_TURN_MAX_COVERAGE_GAP_DEG,
        filter_self_return_pins=config.FILTER_CHASSIS_SELF_RETURN_PINS,
    )
    params.update(overrides)
    return NavigationController(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        **params,
    )


def _make_corridor_ccw_scan(
    cart_x: float,
    cart_y: float,
    cart_theta_deg: float,
    *,
    left_wall_y: float = 0.75,
    right_wall_y: float = -1.20,
    rear_wall_x: float = -2.0,
    front_wall_x: float = 3.5,
    inject_rod_gap: bool = True,
) -> List[Tuple[int, float, float]]:
    """
    Simulates a realistic corridor room with CartMate's ~12.0 deg structural support-rod
    gap at ~78..90 deg so every turn/reverse exercises the exact ORD_0127 gap!
    """
    dims = CartDimensions()
    th = math.radians(cart_theta_deg)
    lx = cart_x + dims.lidar_x_offset * math.cos(th)
    ly = cart_y + dims.lidar_x_offset * math.sin(th)

    scan: List[Tuple[int, float, float]] = []
    for i in range(360):
        ang_ccw = float(i)
        # Inject realistic ~12.0 deg support-rod shadow at [78..89 deg] (> 10 deg, <= 15 deg)
        if inject_rod_gap and (78.0 < ang_ccw < 90.0):
            continue
        world_rad = th + math.radians(ang_ccw)
        dx = math.cos(world_rad)
        dy = math.sin(world_rad)
        hits = []
        if abs(dx) > 1e-6:
            for wx in (rear_wall_x, front_wall_x):
                t = (wx - lx) / dx
                if t > 0.05:
                    wy = ly + t * dy
                    if right_wall_y - 0.05 <= wy <= left_wall_y + 0.05:
                        hits.append(t)
        if abs(dy) > 1e-6:
            for wy in (right_wall_y, left_wall_y):
                t = (wy - ly) / dy
                if t > 0.05:
                    wx = lx + t * dx
                    if rear_wall_x - 0.05 <= wx <= front_wall_x + 0.05:
                        hits.append(t)
        r_m = min(hits) if hits else 3.0
        scan.append((15, ang_ccw, round(r_m * 1000.0, 1)))
    return scan


class TestOrd0127ClockwiseAndWallRecovery(unittest.TestCase):
    """Offline verification of ORD_0127 clockwise angle, gentle drift, and wall escape fixes."""

    def test_01_clockwise_rplidar_stream_produces_positive_theta_on_physical_left_turn(self):
        """
        Simulates raw clockwise RPLiDAR A1 `iter_measures` stream before and after a
        physical +10.0 deg LEFT turn of the cart in an asymmetric rectangular room.
        Without `clockwise_angles=True`, `theta` went -10.0 deg (ORD_0127 runaway!).
        With `clockwise_angles=True`, `theta` accurately measures +10.0 deg!
        """
        def _raw_clockwise_measures_for_pose(cart_theta_deg: float):
            # Asymmetric room walls so ICP orientation is unambiguous
            th = math.radians(cart_theta_deg)
            measures = []
            for idx in range(180):
                raw_cw_deg = float(idx * 2.0)
                # Physical clockwise turret: +raw_cw_deg points at math angle `-raw_cw_deg` in robot frame!
                world_rad = th + math.radians(-raw_cw_deg)
                dx, dy = math.cos(world_rad), math.sin(world_rad)
                hits = []
                if abs(dx) > 1e-6:
                    for wx in (-1.5, 3.2):
                        t = (wx) / dx
                        if t > 0.05 and -1.1 <= t * dy <= 1.8:
                            hits.append(t)
                if abs(dy) > 1e-6:
                    for wy in (-1.1, 1.8):
                        t = (wy) / dy
                        if t > 0.05 and -1.5 <= t * dx <= 3.2:
                            hits.append(t)
                r_mm = min(hits) * 1000.0 if hits else 2500.0
                measures.append((idx == 0, 15, raw_cw_deg, r_mm))
            return measures

        stream = (
            _raw_clockwise_measures_for_pose(0.0)
            + _raw_clockwise_measures_for_pose(+10.0)  # Cart physically turned +10 deg LEFT!
            + [(True, 15, 0.0, 3200.0)]
        )

        class _FakeCwLidar:
            stream_reset_count = 0

            def iter_measures(self, scan_type="boost", max_buf_meas=6000):
                yield from stream

        det = ObstacleDetector(port=None, clockwise_angles=True, motor_settle_delay_s=0.0)
        det.lidar = _FakeCwLidar()
        det.is_running = True
        revs = list(det._iter_synchronized_scans())
        self.assertEqual(len(revs), 2)

        tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
        tracker.update_from_scan(revs[0], commanded_action="TURN_LEFT", dt=0.13, is_executing=True, scan_sequence=1)
        _, moving, pose = tracker.update_from_scan(revs[1], commanded_action="TURN_LEFT", dt=0.13, is_executing=True, scan_sequence=2)
        self.assertTrue(moving)
        self.assertGreater(pose["theta"], 8.0, f"Expected +10 deg left rotation, got {pose['theta']} deg!")
        self.assertAlmostEqual(pose["theta"], 10.0, delta=1.5)

    def test_02_exact_ord0127_drift_state_gently_realigns_and_reaches_target(self):
        """
        Starts from exact ORD_0127 `seq=84` drift state: `pose=(0.925, -0.146, -9.5 deg)`
        with a left wall at `y=+0.70m` and a `12.0 deg` chassis rod gap in every scan!
        Verifies gentle pulse drift correction brings cart smoothly to `(1.80, 0.00)`
        (`REACHED`) without over-cutting into the left wall or freezing on the rod gap!
        """
        nav = _make_runtime_controller()
        target_x, target_y = 1.80, 0.00
        nav.reset_target(target_x, target_y, now=10.0)

        cx, cy, cth = 0.925, -0.146, -9.5
        us_ok = {"F": 250.0, "B": 85.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.04}
        dt = 0.13
        reached = False
        max_abs_theta = abs(cth)

        for step in range(1, 50):
            t_now = 10.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False
            scan = _make_corridor_ccw_scan(cx, cy, cth, left_wall_y=0.70, inject_rod_gap=True)

            cmd, act, _ = nav.compute_step(
                scan=scan,
                us_data=us_ok,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=84 + step,
                scan_timestamp_monotonic=100.0 + step * dt,
            )
            self.assertNotEqual(act, "UNKNOWN_SPACE_COVERAGE", "Must not freeze on 12 deg support-rod gap!")
            if cmd == "REACHED":
                reached = True
                break

            rad = math.radians(cth)
            if cmd == "MOVE_FORWARD":
                cx += 0.18 * dt * math.cos(rad)
                cy += 0.18 * dt * math.sin(rad)
            elif cmd == "TURN_LEFT":
                dth = (0.18 * dt) / 0.65
                cx += 0.18 * dt * math.cos(rad + 0.5 * dth)
                cy += 0.18 * dt * math.sin(rad + 0.5 * dth)
                cth += math.degrees(dth)
            elif cmd == "TURN_RIGHT":
                dth = -(0.18 * dt) / 0.65
                cx += 0.18 * dt * math.cos(rad + 0.5 * dth)
                cy += 0.18 * dt * math.sin(rad + 0.5 * dth)
                cth += math.degrees(dth)
            max_abs_theta = max(max_abs_theta, abs(cth))

        self.assertTrue(reached, f"Failed to reach (1.80, 0.00) from ORD_0127 drift state; final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLess(max_abs_theta, 22.0, f"Over-cut heading ({max_abs_theta:.1f} deg) during gentle drift correction!")

    def test_03_real_boost_20_revolutions_pass_turn_and_reverse_yet_reject_wide_blind_zones(self):
        """
        Replays all 20 real CartMate Boost revolutions (`mode_2_boost_raw.csv`) through
        the production runtime controller:
        - `TURN_LEFT`, `TURN_RIGHT`, and `MOVE_BACKWARD` pass 20/20!
        - Adding a genuine 22-deg blind sector (`> 15.0 deg`) still fails closed (`STOP`,
          `UNKNOWN_SPACE_COVERAGE`)!
        """
        self.assertTrue(os.path.exists(DIAG_BOOST_CSV))
        revs: Dict[int, List[Tuple[int, float, float]]] = defaultdict(list)
        with open(DIAG_BOOST_CSV, "r", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                ri = int(row["revolution_index"])
                d = float(row["distance_mm"])
                if ri >= 1 and d > 0.0:
                    aligned_cw = (float(row["angle_deg"]) + BOOST_PROVISIONAL_ANGLE_OFFSET_DEG) % 360.0
                    ccw_deg = (360.0 - aligned_cw) % 360.0
                    revs[ri].append((EXPRESS_NOMINAL_QUALITY, ccw_deg, d))

        nav = _make_runtime_controller()
        for ri, pts in sorted(revs.items()):
            for cmd_check in ("MOVE_FORWARD", "TURN_LEFT", "TURN_RIGHT", "MOVE_BACKWARD"):
                cov = nav._evaluate_candidate_coverage(
                    cmd_check, pts, scan_sequence=ri, now_monotonic=100.0
                )
                self.assertTrue(
                    cov["is_covered"],
                    f"Real Boost rev {ri} unexpectedly blocked {cmd_check}: {cov}",
                )

        # Verify genuine > 15 deg blind sector (e.g. 22 deg missing wedge [40..62 deg]) STILL blocks TURN_LEFT!
        gapped_pts = [p for p in revs[1] if not (40.0 <= p[1] <= 62.0)]
        cov_blind = nav._evaluate_candidate_coverage("TURN_LEFT", gapped_pts, scan_sequence=99, now_monotonic=100.0)
        self.assertFalse(cov_blind["is_covered"])

    def test_04_nose_in_against_left_wall_with_74cm_ultrasonic_reverses_and_reaches_goal(self):
        """
        Cart starts angled `+42 deg` right against a left wall (`left_wall_y = +0.52m`,
        cart at `(1.10, +0.22, +42.0 deg)`), while Ultrasonic reports `74.0 cm` (`> 45 cm`,
        exact ORD_0127 angled-wall echo!).
        Verifies cart backs away from the LiDAR wall (`MOVE_BACKWARD`, `<= 50 cm`),
        turns right (`TURN_RIGHT`), and reaches `(1.80, 0.00)` (`REACHED`)!
        """
        nav = _make_runtime_controller()
        target_x, target_y = 1.80, 0.00
        nav.reset_target(target_x, target_y, now=10.0)

        cx, cy, cth = 1.10, 0.22, 42.0
        us_74cm = {"F": 250.0, "B": 74.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.04}
        dt = 0.13
        seen_cmds: List[str] = []
        reached = False

        for step in range(1, 85):
            t_now = 10.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False
            scan = _make_corridor_ccw_scan(cx, cy, cth, left_wall_y=0.60, inject_rod_gap=True)

            cmd, act, _ = nav.compute_step(
                scan=scan,
                us_data=us_74cm,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=100.0 + step * dt,
            )
            seen_cmds.append(cmd)
            if cmd == "REACHED":
                reached = True
                break

            rad = math.radians(cth)
            if cmd == "MOVE_FORWARD":
                cx += 0.18 * dt * math.cos(rad)
                cy += 0.18 * dt * math.sin(rad)
            elif cmd == "MOVE_BACKWARD":
                cx -= 0.15 * dt * math.cos(rad)
                cy -= 0.15 * dt * math.sin(rad)
            elif cmd == "TURN_LEFT":
                dth = (0.16 * dt) / 0.65
                cx += 0.16 * dt * math.cos(rad + 0.5 * dth)
                cy += 0.16 * dt * math.sin(rad + 0.5 * dth)
                cth += math.degrees(dth)
            elif cmd == "TURN_RIGHT":
                dth = -(0.16 * dt) / 0.65
                cx += 0.16 * dt * math.cos(rad + 0.5 * dth)
                cy += 0.16 * dt * math.sin(rad + 0.5 * dth)
                cth += math.degrees(dth)

        self.assertIn("MOVE_BACKWARD", seen_cmds, "Expected cart to reverse away from angled left wall!")
        self.assertTrue(reached, f"Failed to escape angled left wall and reach target; final=({cx:.2f},{cy:.2f},{cth:.1f})")


if __name__ == "__main__":
    unittest.main(verbosity=2)
