#!/usr/bin/env python3
"""
Offline Verification Suite for 3-Zone Ultrasonic + LiDAR Smart Obstacle Recovery
================================================================================
Strictly offline unit & closed-loop simulation tests (ZERO hardware/serial access):

1. Zone 2 Left-Front Ultrasonic Obstacle (22..45 cm, invisible to LiDAR):
   - Synthesizes world-frame virtual obstacle, selects `TURN_RIGHT`, preserves
     immutable MQTT destination, holds straight past obstacle, and reaches goal.
2. Zone 2 Right-Front Ultrasonic Obstacle (22..45 cm, invisible to LiDAR):
   - Synthesizes virtual obstacle on right corner (`L`/`R`), selects `TURN_LEFT`,
     preserves immutable MQTT destination.
3. Zone 3 Close Ultrasonic Obstacle (< 10 cm, invisible to LiDAR) — Full Closed-Loop:
   - Immediate first-contact `STOP` (`OBSTACLE_BLOCKED`) brake-settle (never emits
     rejected `TURN_LEFT`/`TURN_RIGHT` while <= 20 cm).
   - Validated `MOVE_BACKWARD` (`ULTRASONIC_REVERSING`) up to `>= 35 cm` clearance
     (`<= 0.50 m` cap).
   - Even if ultrasonic reports `250.0 cm NO_ECHO` after backing away, virtual
     obstacle memory prevents yoyo re-collision, curves around obstacle via
     `TemporaryAlternativeWaypoint`, and reaches immutable destination `(2.0, 0.0)`!
4. Hard 50 cm (`0.50 m`) Maximum Reverse Cap:
   - Reversing stops strictly once net reverse displacement reaches `0.50 m`.
5. Fail-Closed Rear LiDAR Protection During Zone 3 Reverse:
   - Blocks `MOVE_BACKWARD` when a rear external obstacle or `> 10.0 deg` rear
     angular gap is present (never uses front ultrasonic as rear coverage).
6. Safe Pause & Automatic Resume on 4-Way Total Trap (`auto_resume_on_total_trap=True`):
   - Holds `STOP` (`PAUSED_AWAITING_CLEARANCE`) without permanent `mission_aborted`
     across > 8 s when surrounded, then automatically resumes and reaches goal once
     clearance opens.
7. Active Turn Protection Against Ultrasonic Corner Obstacles:
   - Prevents curving into a newly detected ultrasonic obstacle during heading alignment.
"""

from __future__ import annotations

import math
import os
import sys
import unittest
from typing import Dict, List, Optional, Tuple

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


def _make_clear_360_room_scan(
    cart_x: float = 0.0,
    cart_y: float = 0.0,
    cart_theta_deg: float = 0.0,
    extra_world_obstacles: Optional[List[Tuple[float, float]]] = None,
    skip_sector_deg: Optional[Tuple[float, float]] = None,
) -> List[Tuple[int, float, float]]:
    """
    Generates a dense 360-deg room scan (2-deg spacing, walls far away so LiDAR sees
    open floor) plus optional LiDAR-visible world obstacles.
    """
    dims = CartDimensions()
    th = math.radians(cart_theta_deg)
    lx_w = cart_x + dims.lidar_x_offset * math.cos(th)
    ly_w = cart_y + dims.lidar_x_offset * math.sin(th)

    # Room walls x in [-3.0, +5.0], y in [-3.0, +3.0]
    scan: List[Tuple[int, float, float]] = []
    for i in range(180):
        ang_deg = round(i * 2.0, 2)
        if skip_sector_deg is not None and (skip_sector_deg[0] <= ang_deg <= skip_sector_deg[1]):
            continue
        # Local ray angle: +0 forward, +90 left (standard polar CW negative in lidar_polar_to_local ->
        # note lidar_polar_to_local uses clockwise raw angle: +90 raw -> right -Y, 270 raw -> left +Y)
        local_math_rad = math.radians(-ang_deg)
        world_rad = th + local_math_rad
        dx = math.cos(world_rad)
        dy = math.sin(world_rad)

        candidates_t = []
        if abs(dx) > 1e-6:
            for wx_wall in (-3.0, 5.0):
                t = (wx_wall - lx_w) / dx
                if t > 0.05:
                    wy_hit = ly_w + t * dy
                    if -3.05 <= wy_hit <= 3.05:
                        candidates_t.append(t)
        if abs(dy) > 1e-6:
            for wy_wall in (-3.0, 3.0):
                t = (wy_wall - ly_w) / dy
                if t > 0.05:
                    wx_hit = lx_w + t * dx
                    if -3.05 <= wx_hit <= 5.05:
                        candidates_t.append(t)

        r_m = min(candidates_t) if candidates_t else 3.5
        scan.append((15, ang_deg, round(r_m * 1000.0, 1)))

    if extra_world_obstacles:
        for ox, oy in extra_world_obstacles:
            ddx = ox - lx_w
            ddy = oy - ly_w
            r_m = math.hypot(ddx, ddy)
            if r_m <= 0.06:
                continue
            world_ang = math.atan2(ddy, ddx)
            local_math = world_ang - th
            raw_cw_deg = (-math.degrees(local_math)) % 360.0
            scan.append((15, round(raw_cw_deg, 2), round(r_m * 1000.0, 1)))

    return scan


def _simulate_front_ultrasonic(
    cart_x: float,
    cart_y: float,
    cart_theta_deg: float,
    low_obstacles_world: List[Tuple[float, float, float]],
    *,
    max_echo_range_m: float = 1.15,
) -> Dict[str, object]:
    """
    Simulates CartMate's 4 front-mounted HC-SR04 sensors (`F`, `B`, `L`, `R`) against
    circular low floor obstacles `(ox, oy, radius_m)` that are invisible to 2D LiDAR!
    """
    th = math.radians(cart_theta_deg)
    cos_t = math.cos(th)
    sin_t = math.sin(th)
    readings: Dict[str, object] = {"is_fresh": True, "age_s": 0.03}

    for ch, (sx, sy, beam_deg) in FRONT_ULTRASONIC_SENSOR_MOUNTS.items():
        swx = cart_x + (sx * cos_t - sy * sin_t)
        swy = cart_y + (sx * sin_t + sy * cos_t)
        beam_world = th + math.radians(beam_deg)

        best_d_m: Optional[float] = None
        for ox, oy, rad_m in low_obstacles_world:
            vx = ox - swx
            vy = oy - swy
            center_dist = math.hypot(vx, vy)
            surf_dist = max(0.01, center_dist - rad_m)
            if surf_dist > max_echo_range_m:
                continue
            bearing_diff = abs((math.degrees(math.atan2(vy, vx) - beam_world) + 180.0) % 360.0 - 180.0)
            angular_half_width = math.degrees(math.atan2(rad_m, max(0.05, center_dist)))
            if bearing_diff <= 14.0 + angular_half_width:
                if best_d_m is None or surf_dist < best_d_m:
                    best_d_m = surf_dist

        readings[ch] = round(best_d_m * 100.0, 1) if best_d_m is not None else 250.0
    return readings


def _make_controller(**kwargs) -> NavigationController:
    planner = PathPlanner(0.0, 0.0, 0.0)
    detector = ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0)
    tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
    defaults = dict(
        enable_ultrasonic_avoidance=config.ULTRASONIC_AVOIDANCE_ENABLED,
        ultrasonic_avoid_dist_cm=config.ULTRASONIC_AVOID_DIST_CM,
        ultrasonic_virtual_obstacle_ttl_s=config.ULTRASONIC_VIRTUAL_OBSTACLE_TTL_SEC,
        enable_ultrasonic_reverse_escape=config.ULTRASONIC_REVERSE_ESCAPE_ENABLED,
        ultrasonic_reverse_clear_cm=config.ULTRASONIC_REVERSE_CLEAR_CM,
        ultrasonic_max_reverse_m=config.ULTRASONIC_MAX_REVERSE_M,
        auto_resume_on_total_trap=config.AUTO_RESUME_ON_TOTAL_TRAP,
    )
    defaults.update(kwargs)
    return NavigationController(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        **defaults,
    )


class TestUltrasonicSmartRecovery(unittest.TestCase):
    """Comprehensive offline verification of 3-Zone Ultrasonic + LiDAR Smart Recovery."""

    def test_01_zone2_left_ultrasonic_obstacle_curves_right_and_reaches_destination(self):
        """
        Low obstacle at (0.64, +0.11), radius 0.06 m — completely invisible to LiDAR,
        detected at ~32 cm by left-front ultrasonic `F`. Cart curves right around it
        without stopping and reaches immutable destination (2.0, 0.0).
        """
        nav = _make_controller()
        target_x, target_y = 2.0, 0.0
        nav.reset_target(target_x, target_y, now=10.0)

        low_box = [(0.74, 0.11, 0.05)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.15
        seen_cmds: List[str] = []
        reached = False

        for step in range(1, 115):
            t_now = 10.0 + step * dt
            scan = _make_clear_360_room_scan(cx, cy, cth)
            us = _simulate_front_ultrasonic(cx, cy, cth, low_box)
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=100.0 + step * dt,
            )
            seen_cmds.append(cmd)
            self.assertEqual(diag["original_target_x"], target_x)
            self.assertEqual(diag["original_target_y"], target_y)

            if step == 1:
                self.assertEqual(cmd, "TURN_RIGHT")
                self.assertEqual(act, "OBSTACLE_AVOIDING")
                self.assertGreater(diag["virtual_obstacle_count"], 0)

            if cmd == "REACHED":
                reached = True
                break

            # Advance differential-drive kinematics faithfully
            rad = math.radians(cth)
            if cmd == "MOVE_FORWARD":
                cx += 0.18 * dt * math.cos(rad)
                cy += 0.18 * dt * math.sin(rad)
            elif cmd == "MOVE_BACKWARD":
                cx -= 0.14 * dt * math.cos(rad)
                cy -= 0.14 * dt * math.sin(rad)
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

        self.assertTrue(reached, f"Failed to reach target around low ultrasonic box; final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertNotIn("STOP", seen_cmds, "Zone 2 early ultrasonic bypass should curve smoothly without stopping!")

    def test_02_zone2_right_ultrasonic_obstacle_selects_turn_left(self):
        nav = _make_controller()
        nav.reset_target(2.0, 0.0, now=10.0)
        scan = _make_clear_360_room_scan(0.0, 0.0, 0.0)
        us_right = {"F": 250.0, "B": 250.0, "L": 29.0, "R": 26.0, "is_fresh": True, "age_s": 0.03}

        cmd, act, diag = nav.compute_step(
            scan=scan,
            us_data=us_right,
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.1,
        )
        self.assertEqual(cmd, "TURN_LEFT")
        self.assertEqual(act, "OBSTACLE_AVOIDING")
        self.assertIsNotNone(diag["temporary_bypass_waypoint"])
        self.assertGreater(diag["temporary_bypass_waypoint"][1], 0.05)

    def test_03_zone3_sub10cm_obstacle_reverses_safely_within_50cm_then_bypasses_to_goal(self):
        """
        Obstacle suddenly detected at 7.5 cm (< 10 cm!) on left-front ultrasonic `F`,
        completely invisible to 2D LiDAR (e.g. a shoe or flat box).
        Verifies:
        - Step 1: Immediate `STOP` (`OBSTACLE_BLOCKED`) brake-settle (zero rejected turns while <=20cm).
        - Step 2..k: Validated `MOVE_BACKWARD` (`ULTRASONIC_REVERSING`) until >=35cm clearance,
          strictly <= 0.50 m max reverse distance.
        - Step k+1..end: Even if ultrasonic switches to `250.0 cm NO_ECHO` once backed up,
          virtual obstacle memory prevents driving straight back into the shoe; cart curves
          around via `TURN_RIGHT` and reaches `(2.0, 0.0)`!
        """
        nav = _make_controller()
        target_x, target_y = 2.0, 0.0
        nav.reset_target(target_x, target_y, now=10.0)

        # Low shoe right in front of left-front bumper at x=0.415, y=0.10 (7.5 cm ahead of F!)
        shoe_world = [(0.415, 0.10, 0.03)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.12
        min_x_seen = 0.0
        seen_actions: List[str] = []
        reached = False

        for step in range(1, 165):
            t_now = 10.0 + step * dt
            scan = _make_clear_360_room_scan(cx, cy, cth)
            # Simulate realistic angled shoe that returns NO_ECHO once > 36 cm away!
            us = _simulate_front_ultrasonic(cx, cy, cth, shoe_world, max_echo_range_m=0.36)
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False

            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=target_x,
                target_y=target_y,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=100.0 + step * dt,
            )
            seen_actions.append(act)

            # Must NEVER issue forward or turning commands while front ultrasonic <= 20 cm!
            min_us_cm = diag["ultrasonic_min_valid_cm"]
            if min_us_cm is not None and min_us_cm <= 20.0:
                self.assertIn(cmd, ("STOP", "MOVE_BACKWARD"))

            if step == 1:
                self.assertEqual(cmd, "STOP")
                self.assertEqual(act, "OBSTACLE_BLOCKED")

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
                min_x_seen = min(min_x_seen, cx)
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

        self.assertIn("ULTRASONIC_REVERSING", seen_actions)
        self.assertIn("OBSTACLE_AVOIDING", seen_actions)
        self.assertGreaterEqual(min_x_seen, -0.505, f"Reversed beyond 50cm limit: min_x={min_x_seen:.3f}m")
        self.assertLess(min_x_seen, -0.15, "Expected meaningful reverse clearance before turning")
        self.assertTrue(reached, f"Failed to reach destination after <10cm reverse escape; final=({cx:.2f},{cy:.2f},{cth:.1f})")

    def test_04_hard_50cm_maximum_reverse_distance_cap_enforced(self):
        """If an obstacle moves toward the cart keeping F=8cm, reverse stops strictly at 0.50 m."""
        nav = _make_controller(ultrasonic_max_reverse_m=0.50)
        nav.reset_target(2.0, 0.0, now=10.0)
        us_8cm = {"F": 8.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        cx = 0.0
        saw_reverse = False
        stopped_at_cap = False
        for step in range(1, 35):
            t_now = 10.0 + step * 0.15
            nav.tracker.x = cx
            nav.tracker.last_update_was_duplicate = False
            scan = _make_clear_360_room_scan(cx, 0.0, 0.0)
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us_8cm,
                target_x=2.0,
                target_y=0.0,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=100.0 + step * 0.15,
            )
            if cmd == "MOVE_BACKWARD":
                saw_reverse = True
                cx -= 0.04
            elif saw_reverse and abs(cx) >= 0.50:
                self.assertEqual(cmd, "STOP")
                stopped_at_cap = True
                break

        self.assertTrue(saw_reverse)
        self.assertTrue(stopped_at_cap)
        self.assertLessEqual(abs(cx), 0.53)

    def test_05_rear_obstacle_and_rear_blind_gap_block_reverse_fail_closed(self):
        nav = _make_controller()
        nav.reset_target(2.0, 0.0, now=10.0)
        us_8cm = {"F": 8.0, "B": 8.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        # Case A: Person standing 0.25 m behind rear bumper -> MUST NOT reverse!
        scan_rear_blocked = _make_clear_360_room_scan(0.0, 0.0, 0.0, extra_world_obstacles=[(-0.33, 0.0)])
        nav.compute_step(scan=scan_rear_blocked, us_data=us_8cm, target_x=2.0, target_y=0.0, now=10.1, scan_sequence=1, scan_timestamp_monotonic=100.1)
        cmd_a, act_a, _ = nav.compute_step(
            scan=scan_rear_blocked, us_data=us_8cm, target_x=2.0, target_y=0.0, now=10.4, scan_sequence=2, scan_timestamp_monotonic=100.4
        )
        self.assertEqual(cmd_a, "STOP")
        self.assertEqual(act_a, "PAUSED_AWAITING_CLEARANCE")

        # Case B: Rear LiDAR has a 20-deg blind gap [170..190 deg] -> MUST NOT reverse into unknown space!
        nav2 = _make_controller()
        nav2.reset_target(2.0, 0.0, now=20.0)
        scan_rear_gap = _make_clear_360_room_scan(0.0, 0.0, 0.0, skip_sector_deg=(170.0, 190.0))
        nav2.compute_step(scan=scan_rear_gap, us_data=us_8cm, target_x=2.0, target_y=0.0, now=20.1, scan_sequence=1, scan_timestamp_monotonic=200.1)
        cmd_b, act_b, _ = nav2.compute_step(
            scan=scan_rear_gap, us_data=us_8cm, target_x=2.0, target_y=0.0, now=20.4, scan_sequence=2, scan_timestamp_monotonic=200.4
        )
        self.assertEqual(cmd_b, "STOP")
        self.assertNotEqual(cmd_b, "MOVE_BACKWARD")

    def test_06_four_way_trap_pauses_without_permanent_fault_and_auto_resumes_when_cleared(self):
        """
        When surrounded on all 4 sides (person in front at 10cm, person behind at -0.32m,
        narrow shelves on left/right) for 10 seconds (> 8s fault limit), cart safely pauses
        (`PAUSED_AWAITING_CLEARANCE`, `mission_aborted=False`) and automatically resumes
        forward the moment the front person walks away!
        """
        nav = _make_controller(max_obstacle_block_duration_s=4.0, auto_resume_on_total_trap=True)
        nav.reset_target(1.8, 0.0, now=10.0)

        trapped_scan = _make_clear_360_room_scan(
            0.0,
            0.0,
            0.0,
            extra_world_obstacles=[(-0.32, 0.0), (0.55, 0.32), (0.55, -0.32)],
        )
        us_person_front = {"F": 10.0, "B": 250.0, "L": 10.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        # Trapped for 6.0 s (> 4.0 s limit!) -> must NOT permanently abort!
        for step in range(1, 26):
            t_now = 10.0 + step * 0.25
            cmd, act, diag = nav.compute_step(
                scan=trapped_scan,
                us_data=us_person_front,
                target_x=1.8,
                target_y=0.0,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=100.0 + step * 0.25,
            )
            self.assertEqual(cmd, "STOP")
            self.assertFalse(diag["mission_aborted"])

        # Person walks away (ultrasonic clears to NO_ECHO 250 cm) -> after stationary decay, auto-resumes MOVE_FORWARD!
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        resumed_forward = False
        for extra in range(1, 15):
            t_now = 16.5 + extra * 0.3
            cmd_r, act_r, diag_r = nav.compute_step(
                scan=trapped_scan,
                us_data=us_clear,
                target_x=1.8,
                target_y=0.0,
                now=t_now,
                scan_sequence=30 + extra,
                scan_timestamp_monotonic=106.5 + extra * 0.3,
            )
            if cmd_r == "MOVE_FORWARD":
                resumed_forward = True
                self.assertEqual(act_r, "DRIVING_FORWARD")
                break
        self.assertTrue(resumed_forward, "Cart failed to auto-resume after 4-way trap cleared!")

    def test_07_active_turn_refuses_to_curve_into_ultrasonic_corner_obstacle(self):
        nav = _make_controller()
        nav.reset_target(2.0, 0.0, now=10.0)
        nav.tracker.theta = 35.0  # Would normally command TURN_RIGHT to align toward (2.0, 0.0)

        scan = _make_clear_360_room_scan(0.0, 0.0, 35.0)
        # Right-corner ultrasonic sees a low obstacle at 28 cm in the right turn path!
        us_right_obs = {"F": 250.0, "B": 250.0, "L": 28.0, "R": 25.0, "is_fresh": True, "age_s": 0.03}

        cmd, act, _ = nav.compute_step(
            scan=scan,
            us_data=us_right_obs,
            target_x=2.0,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.1,
        )
        self.assertNotEqual(cmd, "TURN_RIGHT", "Must not turn right into a right-front ultrasonic obstacle!")
        self.assertIn(cmd, ("MOVE_FORWARD", "TURN_LEFT"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
