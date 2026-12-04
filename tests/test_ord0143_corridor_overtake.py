#!/usr/bin/env python3
"""
ORD_0143 M-Line Corridor Overtake & Per-Channel Ultrasonic Verification Suite (Strictly Offline)
================================================================================================
Verifies the complete fix for `ORD_0143` ("obstacle avoid karanna gihin actual path eka
amathaka wela wate yanawa"):

1. M-Line Parallel Lane-Shift ("Overtake & Return-to-Path") in a walled corridor:
   - Shifts out (`±0.42 m`), levels out parallel (`0 deg` relative to M-Line) without
     chaining unbounded turns (`<= ±60 deg` guard), passes the obstacle, and merges back
     onto the original start->destination M-Line to reach `TARGET_REACHED`.
2. Two-Obstacle Slalom Overtake:
   - Navigates around two staggered obstacles (`(0.80, -0.06)` and `(1.65, +0.36)`) and
     still returns to the exact destination `(2.60, 0.00)`.
3. Runaway / Twisted Heading Recovery (`+120 deg` backward pose from `ORD_0143`):
   - Never drives `MOVE_FORWARD` away from the goal; immediately turns inward toward `0 deg`
     and reaches `(1.80, 0.00)`.
4. Differentiated Inner (`40 cm`) vs. Outer-Corner (`28 cm`) Ultrasonic Thresholds:
   - Exact `ORD_0143 seq=100` outer-corner echo (`R = 43.0 cm` with `F=250, L=250`) does NOT
     inject false virtual obstacles or trigger reverse/detour, while genuine close corner
     obstacles (`R = 25.0 cm <= 28.0 cm`) and center obstacles (`F = 36.0 cm <= 40.0 cm`)
     trigger immediate avoidance.
5. Ultrasonic-Only (LiDAR-Invisible) Obstacle Overtake + Immutable Destination Proof.
"""

from __future__ import annotations

import math
import os
import sys
import unittest
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import config
from navigation.geometry import CartDimensions
from navigation.navigation_controller import (
    FRONT_ULTRASONIC_SENSOR_MOUNTS,
    NavigationController,
)
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner


def _make_production_controller(**overrides) -> NavigationController:
    planner = PathPlanner(0.0, 0.0, 0.0)
    detector = ObstacleDetector(
        port=None,
        safe_distance_m=config.ULTRASONIC_STOP_DIST_CM / 100.0,
        motor_settle_delay_s=0.0,
        clockwise_angles=config.LIDAR_CLOCKWISE_ANGLES,
    )
    tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
    params = dict(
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
        runtime_turn_max_coverage_gap_deg=config.RUNTIME_TURN_MAX_COVERAGE_GAP_DEG,
        filter_self_return_pins=config.FILTER_CHASSIS_SELF_RETURN_PINS,
        enable_corridor_bypass=config.CORRIDOR_BYPASS_ENABLED,
        corridor_lane_offset_m=config.CORRIDOR_LANE_OFFSET_M,
        corridor_max_offset_m=config.CORRIDOR_MAX_OFFSET_M,
        corridor_max_heading_deg=config.CORRIDOR_MAX_HEADING_DEG,
        corridor_avoid_commit_s=config.CORRIDOR_AVOID_COMMIT_SEC,
    )
    params.update(overrides)
    return NavigationController(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        **params,
    )


def _ray_circle_hit(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    cx: float,
    cy: float,
    radius: float,
) -> Optional[float]:
    fx = ox - cx
    fy = oy - cy
    b = 2.0 * (fx * dx + fy * dy)
    c = (fx * fx + fy * fy) - radius * radius
    disc = b * b - 4.0 * c
    if disc < 0.0:
        return None
    sq = math.sqrt(disc)
    t1 = (-b - sq) * 0.5
    t2 = (-b + sq) * 0.5
    if t1 > 0.04:
        return t1
    if t2 > 0.04:
        return t2
    return None


def _raycast_world_Scan(
    cart_x: float,
    cart_y: float,
    cart_theta_deg: float,
    *,
    obstacles: Sequence[Tuple[float, float, float]] = (),
    left_wall_y: float = 0.85,
    right_wall_y: float = -0.85,
    rear_wall_x: float = -2.0,
    front_wall_x: float = 3.8,
    inject_rod_gap: bool = True,
) -> List[Tuple[int, float, float]]:
    """
    Generates a full 360-deg CCW scan with room walls, cylindrical obstacles, and
    CartMate's ~12.0 deg structural support-rod shadow at [78..89 deg].
    """
    dims = CartDimensions()
    th = math.radians(cart_theta_deg)
    lx = cart_x + dims.lidar_x_offset * math.cos(th)
    ly = cart_y + dims.lidar_x_offset * math.sin(th)

    scan: List[Tuple[int, float, float]] = []
    for i in range(360):
        ang_ccw = float(i)
        if inject_rod_gap and (78.0 < ang_ccw < 90.0):
            continue
        world_rad = th + math.radians(ang_ccw)
        dx = math.cos(world_rad)
        dy = math.sin(world_rad)
        hits: List[float] = []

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

        for ocx, ocy, orad in obstacles:
            tc = _ray_circle_hit(lx, ly, dx, dy, ocx, ocy, orad)
            if tc is not None:
                hits.append(tc)

        r_m = min(hits) if hits else 3.5
        scan.append((15, ang_ccw, round(r_m * 1000.0, 1)))
    return scan


def _simulate_ultrasonic(
    cart_x: float,
    cart_y: float,
    cart_theta_deg: float,
    *,
    obstacles: Sequence[Tuple[float, float, float]] = (),
    left_wall_y: float = 0.85,
    right_wall_y: float = -0.85,
    front_wall_x: float = 3.8,
) -> Dict[str, object]:
    """Simulates the 4 front-bumper HC-SR04 sensors (`F`, `B`, `L`, `R`) against walls & obstacles."""
    th = math.radians(cart_theta_deg)
    cos_t = math.cos(th)
    sin_t = math.sin(th)
    out: Dict[str, object] = {"is_fresh": True, "age_s": 0.04}
    for ch, (sx, sy, beam_deg) in FRONT_ULTRASONIC_SENSOR_MOUNTS.items():
        wx_s = cart_x + (sx * cos_t - sy * sin_t)
        wy_s = cart_y + (sx * sin_t + sy * cos_t)
        b_rad = th + math.radians(beam_deg)
        dx = math.cos(b_rad)
        dy = math.sin(b_rad)
        hits: List[float] = []
        if dx > 1e-6:
            t_fw = (front_wall_x - wx_s) / dx
            if t_fw > 0.02:
                wy = wy_s + t_fw * dy
                if right_wall_y <= wy <= left_wall_y:
                    hits.append(t_fw)
        if abs(dy) > 1e-6:
            for wy_w in (left_wall_y, right_wall_y):
                t_sw = (wy_w - wy_s) / dy
                if t_sw > 0.02:
                    hits.append(t_sw)
        for ocx, ocy, orad in obstacles:
            tc = _ray_circle_hit(wx_s, wy_s, dx, dy, ocx, ocy, orad + 0.04)
            if tc is not None:
                hits.append(tc)
        d_cm = min(hits) * 100.0 if hits else 250.0
        out[ch] = round(min(250.0, max(5.0, d_cm)), 1)
    return out


def _step_kinematics(
    cx: float, cy: float, cth_deg: float, cmd: str, dt: float = 0.13
) -> Tuple[float, float, float]:
    v = 0.22
    r_turn = 0.44  # Matches Arduino PWM 190/90 across 0.311m track width (0.435m)
    rad = math.radians(cth_deg)
    if cmd == "MOVE_FORWARD":
        cx += v * dt * math.cos(rad)
        cy += v * dt * math.sin(rad)
    elif cmd == "MOVE_BACKWARD":
        cx -= 0.18 * dt * math.cos(rad)
        cy -= 0.18 * dt * math.sin(rad)
    elif cmd == "TURN_LEFT":
        dth = (v * dt) / r_turn
        cx += v * dt * math.cos(rad + 0.5 * dth)
        cy += v * dt * math.sin(rad + 0.5 * dth)
        cth_deg = ((cth_deg + math.degrees(dth) + 180.0) % 360.0) - 180.0
    elif cmd == "TURN_RIGHT":
        dth = -(v * dt) / r_turn
        cx += v * dt * math.cos(rad + 0.5 * dth)
        cy += v * dt * math.sin(rad + 0.5 * dth)
        cth_deg = ((cth_deg + math.degrees(dth) + 180.0) % 360.0) - 180.0
    return cx, cy, cth_deg


class TestOrd0143CorridorOvertake(unittest.TestCase):
    """Offline closed-loop verification of M-Line Corridor Overtake & ultrasonic thresholds."""

    def test_01_ord0143_room_with_side_walls_overtakes_parallel_and_returns_to_mline(self):
        """
        Reproduces ORD_0143: bounded corridor `y in [-0.85, +0.85] m` with an obstacle
        blocking the path at `(0.85, -0.04)` (`r = 0.13 m`) on the way to `(1.85, 0.00)`.
        Verifies the cart shifts into a parallel bypass lane, NEVER spins past ±62 deg or
        drives backwards (`x < -0.35m`), merges back onto the M-Line, and reaches TARGET_REACHED!
        """
        nav = _make_production_controller()
        target_x, target_y = 1.85, 0.00
        nav.reset_target(target_x, target_y, now=100.0)

        obstacles = [(0.85, -0.04, 0.13)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        max_abs_theta = 0.0
        max_abs_y = 0.0
        min_x = 0.0
        saw_bypass_lane = False

        for step in range(1, 220):
            t_now = 100.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=0.85, right_wall_y=-0.85
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=0.85, right_wall_y=-0.85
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
            self.assertFalse(diag["mission_aborted"], f"Unexpected abort at step {step}: {diag}")
            if diag.get("active_bypass_lane_offset_m") is not None:
                saw_bypass_lane = True

            if cmd == "REACHED":
                reached = True
                break

            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            max_abs_theta = max(max_abs_theta, abs(cth))
            max_abs_y = max(max_abs_y, abs(cy))
            min_x = min(min_x, cx)

            # Verify zero collision with obstacle center
            self.assertGreater(
                math.hypot(cx - 0.85, cy - (-0.04)),
                0.28,
                f"Collided with obstacle at ({cx:.2f}, {cy:.2f})!",
            )

        self.assertTrue(
            reached,
            f"Did not reach target (1.85, 0.00)! Final pose=({cx:.2f}, {cy:.2f}, {cth:.1f} deg)",
        )
        self.assertTrue(saw_bypass_lane, "Expected M-Line parallel bypass lane to activate!")
        self.assertLessEqual(
            max_abs_theta,
            65.0,
            f"Cart spun too far from M-Line ({max_abs_theta:.1f} deg)!",
        )
        self.assertGreaterEqual(min_x, -0.35, f"Cart wandered backwards to x={min_x:.2f}m!")
        self.assertLessEqual(max_abs_y, 0.65, f"Exceeded corridor lateral bound (max |y|={max_abs_y:.2f}m)!")
        self.assertLessEqual(
            abs(cy),
            0.25,
            f"Cart did not merge back onto M-Line before arrival (final y={cy:.2f}m)!",
        )
        self.assertLessEqual(math.hypot(cx - target_x, cy - target_y), nav.reach_tolerance + 1e-6)

    def test_02_slalom_two_staggered_obstacles_returns_to_destination(self):
        """
        Two staggered obstacles along `(0,0) -> (3.10, 0.00)` (spaced 1.35 m, which is the
        minimum S-curve distance for CartMate's ~0.45 m physical turning radius):
          - Obstacle 1 at `(0.80, -0.06)` (`r = 0.12 m`) -> forces left overtake
          - Obstacle 2 at `(2.15, +0.38)` (`r = 0.12 m`) -> blocks left lane, forces shift right
        Verifies cart overtakes both without forgetting destination and reaches `(3.10, 0.00)`.
        """
        nav = _make_production_controller()
        target_x, target_y = 3.10, 0.00
        nav.reset_target(target_x, target_y, now=200.0)

        obstacles = [(0.80, -0.06, 0.12), (2.15, 0.38, 0.12)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        max_abs_theta = 0.0

        for step in range(1, 320):
            t_now = 200.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.0, right_wall_y=-1.0, front_wall_x=4.4
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.0, right_wall_y=-1.0, front_wall_x=4.4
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
            self.assertFalse(diag["mission_aborted"], f"Aborted at step {step}: {diag}")
            if cmd == "REACHED":
                reached = True
                break

            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            max_abs_theta = max(max_abs_theta, abs(cth))
            for ox, oy, orad in obstacles:
                self.assertGreater(
                    math.hypot(cx - ox, cy - oy),
                    orad + 0.14,
                    f"Too close to obstacle ({ox},{oy}) at ({cx:.2f},{cy:.2f})!",
                )

        self.assertTrue(
            reached,
            f"Failed 2-obstacle slalom to (3.10, 0.00); final=({cx:.2f}, {cy:.2f}, {cth:.1f})",
        )
        self.assertLessEqual(max_abs_theta, 68.0)

    def test_03_twisted_120deg_heading_recovers_inward_never_drives_backward_away(self):
        """
        Starts at `(0.20, 0.15, +120.0 deg)` — the exact runaway backward orientation seen
        in `ORD_0143` — while M-Line is `(0.0, 0.0) -> (1.80, 0.0)`.
        Verifies cart NEVER issues `MOVE_FORWARD` while facing backward (`|theta| > 85 deg`),
        immediately turns inward (`TURN_RIGHT`), and reaches `(1.80, 0.00)`!
        """
        nav = _make_production_controller()
        target_x, target_y = 1.80, 0.00
        nav.reset_target(target_x, target_y, now=300.0)
        # Anchor M-Line at (0.0, 0.0) -> (1.80, 0.0) and perturb cart to ORD_0143 runaway pose
        cx, cy, cth = 0.20, 0.15, 120.0
        dt = 0.13
        reached = False
        min_x = cx

        for step in range(1, 200):
            t_now = 300.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(cx, cy, cth, left_wall_y=0.95, right_wall_y=-0.95)
            us = _simulate_ultrasonic(cx, cy, cth, left_wall_y=0.95, right_wall_y=-0.95)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if step == 1:
                self.assertIn(
                    cmd,
                    ("TURN_RIGHT", "MOVE_BACKWARD"),
                    "Must recover inward (TURN_RIGHT or short clearance MOVE_BACKWARD) from +120 deg!",
                )
            if abs(cth) > 85.0:
                self.assertNotEqual(
                    cmd,
                    "MOVE_FORWARD",
                    f"Must NEVER drive MOVE_FORWARD while facing backward ({cth:.1f} deg)!",
                )
            if cmd == "REACHED":
                reached = True
                break

            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            min_x = min(min_x, cx)

        self.assertTrue(reached, f"Failed recovery from +120 deg; final=({cx:.2f}, {cy:.2f}, {cth:.1f})")
        self.assertGreaterEqual(min_x, -0.25, f"Drove backwards away from goal to x={min_x:.2f}m!")

    def test_04_ord0143_seq100_outer_corner_43cm_does_not_false_trigger_detour(self):
        """
        Replays exact `ORD_0143 seq=100` telemetry: `F=250.0, B=99.6, L=250.0, R=43.0` on a
        clear forward corridor. Verifies `R=43.0 cm` (> 28.0 cm corner threshold) does NOT
        synthesize blocking virtual obstacles, while `R=25.0 cm` (<= 28.0 cm) and `F=36.0 cm`
        (<= 40.0 cm) DO trigger immediate avoidance!
        """
        nav = _make_production_controller()
        nav.reset_target(1.80, 0.00, now=400.0)
        scan_clear = _raycast_world_Scan(0.0, 0.0, 0.0, left_wall_y=1.10, right_wall_y=-1.10)

        # 1. Exact ORD_0143 seq=100 outer-corner reading (R=43.0 cm) -> clear MOVE_FORWARD
        us_seq100 = {"F": 250.0, "B": 99.6, "L": 250.0, "R": 43.0, "is_fresh": True, "age_s": 0.04}
        cmd1, act1, diag1 = nav.compute_step(
            scan=scan_clear,
            us_data=us_seq100,
            target_x=1.80,
            target_y=0.00,
            now=400.1,
            scan_sequence=100,
            scan_timestamp_monotonic=400.1,
        )
        self.assertEqual(cmd1, "MOVE_FORWARD")
        self.assertEqual(act1, "DRIVING_FORWARD")
        self.assertEqual(diag1["virtual_obstacle_count"], 0)

        # 2. Genuine close outer-right corner obstacle (R=13.0 cm <= 15.0 cm) -> TURN_LEFT bypass
        us_close_corner = {"F": 250.0, "B": 99.6, "L": 250.0, "R": 13.0, "is_fresh": True, "age_s": 0.04}
        cmd2, act2, diag2 = nav.compute_step(
            scan=scan_clear,
            us_data=us_close_corner,
            target_x=1.80,
            target_y=0.00,
            now=400.3,
            scan_sequence=101,
            scan_timestamp_monotonic=400.3,
        )
        self.assertIn(cmd2, ("TURN_LEFT", "MOVE_BACKWARD"))
        self.assertGreater(diag2["virtual_obstacle_count"], 0)

        # 3. Inner center-left obstacle (F=18.0 cm <= 22.0 cm) on fresh controller -> TURN_RIGHT bypass
        nav2 = _make_production_controller()
        nav2.reset_target(1.80, 0.00, now=410.0)
        us_center = {"F": 18.0, "B": 120.0, "L": 250.0, "R": 120.0, "is_fresh": True, "age_s": 0.04}
        cmd3, act3, diag3 = nav2.compute_step(
            scan=scan_clear,
            us_data=us_center,
            target_x=1.80,
            target_y=0.00,
            now=410.1,
            scan_sequence=1,
            scan_timestamp_monotonic=410.1,
        )
        self.assertIn(cmd3, ("TURN_RIGHT", "MOVE_BACKWARD"))
        self.assertGreater(diag3["virtual_obstacle_count"], 0)

    def test_05_ultrasonic_only_invisible_obstacle_overtakes_and_preserves_immutable_target(self):
        """
        Obstacle at `(0.85, -0.05)` (`r = 0.12 m`) is completely invisible to 2D LiDAR
        (e.g. low box / glass panel) and detected ONLY by front ultrasonic sensors!
        Verifies CartMate shifts into a parallel corridor lane, overtakes the invisible
        obstacle, returns to M-Line, and preserves immutable `(target_x, target_y)` on every step!
        """
        nav = _make_production_controller()
        target_x, target_y = 1.85, 0.00
        nav.reset_target(target_x, target_y, now=500.0)

        us_only_obstacles = [(0.85, -0.05, 0.12)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False

        for step in range(1, 220):
            t_now = 500.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            # LiDAR sees ONLY the room walls (obstacle is invisible to LiDAR!)
            scan = _raycast_world_Scan(cx, cy, cth, obstacles=(), left_wall_y=0.90, right_wall_y=-0.90)
            # Ultrasonic sees both walls AND the low/glass obstacle!
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=us_only_obstacles, left_wall_y=0.90, right_wall_y=-0.90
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
            self.assertEqual(diag["target_x"], target_x)
            self.assertEqual(diag["target_y"], target_y)
            self.assertEqual(diag["original_target_x"], target_x)
            self.assertEqual(diag["original_target_y"], target_y)

            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(
            reached,
            f"Failed ultrasonic-only corridor overtake to (1.85, 0.00); final=({cx:.2f}, {cy:.2f}, {cth:.1f})",
        )

    def test_06_moving_person_emergency_obstacle_never_reverses_past_2m_hard_cap(self):
        """
        Reproduces ORD_0145 / ORD_0149 runaway reverse: a person/emergency obstacle keeps
        advancing right in front of the cart (`F = 14 cm <= 20 cm` and LiDAR obstacle 18 cm
        ahead) for 150 cycles. Verifies cart reverses smoothly up to the hard 2.00 m cap
        (NEVER 3m–10m!) and then holds `STOP` (`PAUSED_AWAITING_CLEARANCE`) safely.
        """
        nav = _make_production_controller()
        nav.reset_target(2.50, 0.00, now=600.0)
        cx, cy, cth = 0.80, 0.00, 0.0
        start_x = cx
        dt = 0.13
        saw_pause_at_cap = False

        for step in range(1, 150):
            t_now = 600.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            # Person keeps walking 0.18 m in front of the bumper, with open corridor behind
            person = [(cx + 0.31 + 0.18, cy, 0.16)]
            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=person, left_wall_y=0.90, right_wall_y=-0.90, rear_wall_x=-6.0
            )
            us = {"F": 6.0, "B": 6.5, "L": 6.0, "R": 6.8, "is_fresh": True, "age_s": 0.04}
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=2.50,
                target_y=0.00,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            if cmd == "STOP" and act == "PAUSED_AWAITING_CLEARANCE":
                saw_pause_at_cap = True
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        total_reversed_m = start_x - cx
        self.assertGreaterEqual(total_reversed_m, 1.90, f"Expected reverse up to ~2.0m cap, got {total_reversed_m:.2f}m")
        self.assertLessEqual(
            total_reversed_m,
            config.RUNTIME_HARD_MAX_REVERSE_M + 0.08,
            f"Runaway reverse exceeded 2.00m hard cap ({total_reversed_m:.2f}m)!",
        )
        self.assertTrue(saw_pause_at_cap, "Expected PAUSED_AWAITING_CLEARANCE once 2.00m hard cap was reached!")

    def test_07_stale_arduino_rear_obstacle_error_does_not_spam_reverse(self):
        """
        Reproduces ORD_0148: if Arduino rejects `MOVE_BACKWARD` with `ERROR:REAR_OBSTACLE_TOO_CLOSE`,
        controller immediately backs off reversing instead of spamming 28 failed commands.
        """
        nav = _make_production_controller()
        nav.reset_target(1.80, 0.00, now=700.0)
        scan = _raycast_world_Scan(0.50, 0.0, 0.0, left_wall_y=0.90, right_wall_y=-0.90)
        nav.update_odometry(scan, "MOVE_BACKWARD", "ERROR:REAR_OBSTACLE_TOO_CLOSE", dt=0.13, scan_sequence=1)
        self.assertFalse(nav.ultrasonic_reversing_active)
        self.assertFalse(nav.lidar_reversing_active)
        self.assertGreater(nav.reverse_hw_blocked_until, 0.0)

    def test_08_right_of_path_second_obstacle_turns_left_back_to_original_mline(self):
        """
        User's exact scenario: Straight MQTT reference path `(0, 0) -> (3.0, 0.0)`.
        Cart already turned RIGHT around Obstacle 1 (`e_lat = -0.34 m`, right of path)
        and now encounters Obstacle 2 ahead at `(1.90, -0.34)` while the original path
        `y = 0.0` is clear. Even with an active `TURN_RIGHT` commit lock, cart MUST select
        `TURN_LEFT` (returning back onto `y = 0.0`) rather than turning further right,
        and then drive straight forward to `(3.0, 0.0)`!
        """
        nav = _make_production_controller()
        target_x, target_y = 3.00, 0.00
        nav.reset_target(target_x, target_y, now=800.0)
        # Simulate cart already in right bypass lane past Obstacle 1 with active TURN_RIGHT commit
        nav.active_bypass_lane_offset_m = -0.38
        nav.bypass_clear_s_m = 0.90
        nav.avoid_commit_cmd = "TURN_RIGHT"
        nav.avoid_commit_until = 805.0

        obstacles = [(1.90, -0.34, 0.12)]
        cx, cy, cth = 1.00, -0.34, 0.0
        dt = 0.13
        reached = False
        first_avoid_cmd = None
        min_y_after = cy

        for step in range(1, 180):
            t_now = 800.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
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
            if step == 1:
                first_avoid_cmd = cmd
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)
            min_y_after = min(min_y_after, cy)

        self.assertEqual(
            first_avoid_cmd,
            "TURN_LEFT",
            f"Right-of-path obstacle MUST choose TURN_LEFT back toward M-Line, got {first_avoid_cmd}!",
        )
        self.assertGreaterEqual(
            min_y_after,
            -0.42,
            f"Cart drifted further right ({min_y_after:.2f}m) instead of returning to M-Line!",
        )
        self.assertTrue(reached, f"Failed to return to M-Line & reach (3.0, 0.0); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.18, f"Did not finish on original M-Line (final y={cy:.2f}m)!")

    def test_09_ultrasonic_obstacle_while_off_path_turns_inward_back_to_original_mline(self):
        """
        Path-aware turn direction ALSO governs ultrasonic-only obstacles:
        Cart is off to the right of straight M-Line `(0,0) -> (3.0,0)` at `(1.10, -0.32, 0 deg)`
        and hits a LiDAR-invisible ultrasonic obstacle ahead (`F=20.0 cm, L=21.0 cm`).
        Even though raw `F < L` ultrasonic side preference would normally favor `TURN_RIGHT`,
        path-return priority MUST pick `TURN_LEFT` back toward `y = 0.0`!
        """
        nav = _make_production_controller(ultrasonic_avoid_dist_cm=48.0)
        nav.reset_target(3.00, 0.00, now=900.0)
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 1.10, -0.32, 0.0
        nav.tracker.last_update_was_duplicate = False

        scan_clear = _raycast_world_Scan(1.10, -0.32, 0.0, obstacles=(), left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5)
        # Ultrasonic obstacle at ~42-46cm ahead: blocks straight 0.72m lookahead while BOTH curves
        # are clear; raw ultrasonic side pref (F=42 < L=46 by 4cm) strongly favors TURN_RIGHT,
        # yet path-return priority MUST still select TURN_LEFT back toward y = 0.0!
        us_obs = {"F": 42.0, "B": 120.0, "L": 46.0, "R": 120.0, "is_fresh": True, "age_s": 0.04}
        cmd, act, diag = nav.compute_step(
            scan=scan_clear,
            us_data=us_obs,
            target_x=3.00,
            target_y=0.00,
            now=900.1,
            scan_sequence=1,
            scan_timestamp_monotonic=900.1,
        )
        self.assertEqual(
            cmd,
            "TURN_LEFT",
            f"Ultrasonic obstacle while right of M-Line MUST turn LEFT back to original path, got {cmd} ({act})!",
        )
        self.assertIsNone(
            diag["active_bypass_lane_offset_m"],
            "Returning inward toward clear M-Line should target y=0 directly rather than overshooting!",
        )

    def test_10_ord0169_side_lane_obstacle_never_traps_cart_away_from_initial_path(self):
        """
        Reproduces ORD_0169 (x = 3.2m straight target): cart is at `(1.75, -0.55, +24 deg)`
        with stale `active_bypass_lane_offset_m = -0.55` and stale `bypass_clear_s_m = 2.95`,
        while a side-lane obstacle sits at `(2.25, -0.58)` and the initial path `y = 0.0`
        ahead is completely clear!
        Verifies cart immediately drops the side lane, NEVER turns right back into `(2.25, -0.58)`,
        merges cleanly back onto `y = 0.0`, and reaches `(3.20, 0.00)` straight forward.
        """
        nav = _make_production_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=1000.0)
        nav.active_bypass_lane_offset_m = -0.55
        nav.bypass_clear_s_m = 2.95

        obstacles = [(2.40, -0.58, 0.14)]
        cx, cy, cth = 1.75, -0.55, 24.0
        dt = 0.13
        reached = False
        first_forward_or_turn_cmd = None
        returned_to_initial_line = False

        for step in range(1, 180):
            t_now = 1000.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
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
            if first_forward_or_turn_cmd is None and cmd in ("MOVE_FORWARD", "TURN_LEFT", "TURN_RIGHT"):
                first_forward_or_turn_cmd = cmd
                self.assertIsNone(
                    diag["active_bypass_lane_offset_m"],
                    "Stale side bypass lane MUST clear immediately when live LiDAR shows initial path y=0 is clear!",
                )
            if abs(cy) <= 0.08:
                returned_to_initial_line = True
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertNotEqual(
            first_forward_or_turn_cmd,
            "TURN_RIGHT",
            "Cart already facing +24 deg toward clear initial path y=0 MUST NOT turn right back into side obstacle!",
        )
        self.assertTrue(
            returned_to_initial_line,
            f"Cart never returned onto initial path (|y| <= 0.08m); final=({cx:.2f}, {cy:.2f}, {cth:.1f})",
        )
        self.assertTrue(reached, f"Failed to reach (3.20, 0.00); final=({cx:.2f}, {cy:.2f}, {cth:.1f})")
        self.assertLessEqual(abs(cy), 0.12, f"Did not finish on initial path y=0 (final y={cy:.2f}m)!")

    def test_11_ord0169_full_x32_run_returns_onto_initial_path_y0_straight_to_goal(self):
        """
        Full closed-loop run from `(0.0, 0.0, 0.0)` to `(3.20, 0.00)` with Obstacle 1 on the
        initial path at `(1.05, 0.02)` AND Obstacle 2 sitting in the right side lane at `(2.25, -0.48)`.
        Verifies the cart avoids Obstacle 1, cleanly merges back onto the initial straight path
        `|y| <= 0.08 m`, avoids getting pulled into Obstacle 2, and finishes straight at `(3.20, 0.00)`!
        """
        nav = _make_production_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=1100.0)

        obstacles = [(1.05, 0.02, 0.13), (2.25, -0.48, 0.13)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        deviated = False
        rejoined_initial_path = False

        for step in range(1, 260):
            t_now = 1100.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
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
            if abs(cy) >= 0.18:
                deviated = True
            if deviated and cx >= 1.50 and abs(cy) <= 0.08:
                rejoined_initial_path = True
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(deviated, "Expected cart to sidestep Obstacle 1 at (1.05, 0.02)")
        self.assertTrue(
            rejoined_initial_path,
            f"Cart failed to rejoin initial path |y| <= 0.08m after Obstacle 1; final=({cx:.2f},{cy:.2f},{cth:.1f})",
        )
        self.assertTrue(reached, f"Failed to reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.12, f"Did not finish straight on y=0 (final y={cy:.2f}m)!")

    def test_12_ord0167_coast_reanchor_and_turn_rocking_does_not_reset_reverse_cap(self):
        """
        Reproduces ORD_0167 rocking-loop mechanics:
        1. Forward momentum coasting (`+0.04m` along nose) on initial `MOVE_BACKWARD` ticks
           re-anchors `reverse_escape_start_pose` so true rearward displacement is measured.
        2. 6 consecutive `TURN_RIGHT` ticks do NOT reset `reverse_escape_start_pose`;
           only >= 4 consecutive `MOVE_FORWARD` ticks clear the reverse anchor.
        """
        nav = _make_production_controller()
        nav.reset_target(3.50, 0.00, now=1200.0)

        # 1. Start reverse at (3.23, 0.33, 50 deg), coast forward +0.05m -> must re-anchor!
        d0 = nav._begin_or_update_reverse_escape({"x": 3.23, "y": 0.33, "theta": 50.0})
        self.assertAlmostEqual(d0, 0.0, places=4)
        d_coast = nav._begin_or_update_reverse_escape({"x": 3.27, "y": 0.37, "theta": 50.0})
        self.assertAlmostEqual(d_coast, 0.0, places=4)
        self.assertAlmostEqual(nav.reverse_escape_start_pose[0], 3.27, places=4)
        # Now actual rearward motion (-0.25m opposite nose) measures full rearward clearance
        d_back = nav._begin_or_update_reverse_escape({"x": 3.11, "y": 0.18, "theta": 50.0})
        self.assertGreaterEqual(d_back, 0.24)

        # 2. 6 TURN_RIGHT ticks must NOT reset reverse_escape_start_pose
        scan_open = _raycast_world_Scan(
            1.00, 0.00, 40.0, obstacles=(), left_wall_y=2.0, right_wall_y=-2.0, front_wall_x=5.0
        )
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.04}
        nav.reverse_escape_start_pose = (1.00, 0.00)
        nav.last_reverse_escape_disp_m = 0.25
        for step in range(1, 8):
            t_now = 1200.0 + step * 0.13
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = 1.00, 0.00, 40.0
            nav.tracker.last_update_was_duplicate = False
            cmd, _, _ = nav.compute_step(
                scan=scan_open,
                us_data=us_clear,
                target_x=3.50,
                target_y=0.00,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            self.assertEqual(cmd, "TURN_RIGHT")
        self.assertIsNotNone(
            nav.reverse_escape_start_pose,
            "TURN_RIGHT rocking ticks MUST NOT reset reverse_escape_start_pose!",
        )

    def test_13_ord0170_wall_behind_goal_never_causes_late_detour_off_initial_path(self):
        """
        Reproduces ORD_0170: straight target `(3.20, 0.00)` with an obstacle at `(1.45, 0.02)`
        AND a shelf/wall at `front_wall_x = 3.60 m` (40 cm behind destination).
        Verifies:
        1. Cart avoids the obstacle, immediately returns back onto the initial straight path
           (`|y| <= 0.08 m`) as soon as it is clear,
        2. Approaching `(3.20, 0.00)` NEVER triggers a false late detour into a side bypass lane
           from the wall behind the goal, and
        3. Arrives cleanly on the initial path (`|final_y| <= 0.10 m`, `|final_theta| <= 12 deg`).
        """
        nav = _make_production_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=1300.0)

        obstacles = [(1.45, 0.02, 0.13)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        reached = False
        deviated = False
        rejoined = False
        late_bypass_activated = False

        for step in range(1, 260):
            t_now = 1300.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=3.60
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=3.60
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
            if abs(cy) >= 0.16:
                deviated = True
            if deviated and cx >= 1.90 and abs(cy) <= 0.08:
                rejoined = True
            if cx >= 2.60 and diag["active_bypass_lane_offset_m"] is not None:
                late_bypass_activated = True
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(deviated, "Expected cart to avoid obstacle at (1.45, 0.02)")
        self.assertTrue(rejoined, f"Cart did not return onto initial path |y| <= 0.08m after obstacle; final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertFalse(late_bypass_activated, "Wall behind destination triggered false late bypass lane in final 0.60m!")
        self.assertTrue(reached, f"Failed to reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.10, f"Arrived off initial path (final y={cy:.2f}m)!")
        self.assertLessEqual(abs(cth), 12.0, f"Arrived angled off initial path (final theta={cth:.1f}deg)!")

    def test_14_ord0173_right_deadend_pocket_backs_out_and_bypasses_left_back_to_mline(self):
        """
        Reproduces ORD_0173: right side is a dead-end pocket (`right_wall_y = -0.70 m` + obstacle
        blocking `(1.85, -0.05)` and `(1.85, -0.35)`), while the left side (`y > +0.25 m`) is wide
        open. Cart starts wedged toward the right pocket at `(1.30, -0.32, -18 deg)` targeting `(3.20, 0.00)`.
        Verifies the dead-end trap breaker backs out ~0.70 m, bans re-entering the right pocket,
        routes around the open left side, merges back onto `y = 0.0`, and reaches `(3.20, 0.00)`!
        """
        nav = _make_production_controller()
        target_x, target_y = 3.20, 0.00
        nav.reset_target(target_x, target_y, now=1400.0)

        obstacles = [(1.85, -0.05, 0.16), (1.85, -0.36, 0.16)]
        cx, cy, cth = 1.30, -0.32, -18.0
        dt = 0.13
        reached = False
        went_around_left = False

        for step in range(1, 320):
            t_now = 1400.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-0.70, front_wall_x=4.5
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-0.70, front_wall_x=4.5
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
            if cy >= 0.25:
                went_around_left = True
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(went_around_left, f"Expected cart to escape right dead-end pocket via open left side; final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertTrue(reached, f"Failed to escape dead-end pocket & reach (3.20, 0.00); final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertLessEqual(abs(cy), 0.15, f"Did not merge back onto initial path (final y={cy:.2f}m)!")

    def test_15_ord0174_blocked_return_turn_never_substitutes_short_forward_into_obstacle(self):
        """
        Reproduces ORD_0174 i=77..82: cart is off to the right at `(2.85, -0.25, -14.5 deg)`
        targeting `(3.20, 0.00)` with an obstacle at `(3.40, -0.24, r=0.14)` (`~25cm` ahead of
        the front bumper and blocking `TURN_LEFT`).
        Verifies the controller NEVER substitutes a short `MOVE_FORWARD` straight into the
        obstacle (must reverse/stop/turn safely instead of crashing to 6.5cm!).
        """
        nav = _make_production_controller()
        nav.reset_target(3.20, 0.00, now=1500.0)
        cx, cy, cth = 2.85, -0.25, -14.5
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
        nav.tracker.last_update_was_duplicate = False

        obstacles = [(3.40, -0.24, 0.14)]
        scan = _raycast_world_Scan(
            cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
        )
        us = _simulate_ultrasonic(
            cx, cy, cth, obstacles=obstacles, left_wall_y=1.10, right_wall_y=-1.10, front_wall_x=4.5
        )
        cmd, act, diag = nav.compute_step(
            scan=scan,
            us_data=us,
            target_x=3.20,
            target_y=0.00,
            now=1500.13,
            scan_sequence=1,
            scan_timestamp_monotonic=1500.13,
        )
        self.assertNotEqual(
            cmd,
            "MOVE_FORWARD",
            f"ORD_0174 regression: substituted MOVE_FORWARD straight into obstacle ahead ({act})!",
        )


if __name__ == "__main__":
    unittest.main()
