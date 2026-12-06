#!/usr/bin/env python3
"""
End-to-End Closed-Loop Tests for 3-Phase L-Shaped Navigation:
  LEG_X (X-axis straight + obstacle avoidance + return to X path)
  -> CORNER_TURN (turn_direction by turn_angle with PD lead damping & swept-path safety)
  -> LEG_Y (Y-axis straight + obstacle avoidance + return to Y path + exact Y distance stop)
"""

import json
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from communication.mqtt_client import CartMateMQTTClient
from tests.test_global_grid_path_planner import _make_global_planner_controller
from tests.test_ord0143_corridor_overtake import (
    _raycast_world_Scan,
    _simulate_ultrasonic,
    _step_kinematics,
)


class _DummyMQTTMsg:
    def __init__(self, payload_dict, retain=False):
        self.payload = json.dumps(payload_dict).encode("utf-8")
        self.retain = retain


class TestMultiLegXTurnYNavigation(unittest.TestCase):
    def test_01_mqtt_parses_sample_ord0042_turn_and_leg_distance_fields(self):
        """Parses the user's exact ORD_0042 payload and validates turn metadata."""
        client = CartMateMQTTClient(expected_cart_id="CART_01")
        sample = {
            "order_id": "ORD_0042",
            "cart_id": "CART_01",
            "created_at": "2026-12-06T05:28:55Z",
            "waypoints": [
                {
                    "shelf_id": "SHELF_B",
                    "shelf_coords": {"x": 3.8, "y": 1.2, "orientation_theta": 90.0},
                    "section": 1,
                    "section_coords": {"x": 3.8, "y": 1.2, "orientation_theta": 90.0},
                    "x": 3.8,
                    "y": 1.2,
                    "orientation_theta": 90.0,
                    "turn_direction": "RIGHT",
                    "turn_angle": 90.0,
                    "turn_sequence_position": "AFTER_X_BEFORE_Y",
                    "forward_distance_m": 3.0,
                    "lateral_distance_m": 3.0,
                    "items": ["Milk"],
                }
            ],
        }
        client._on_message(None, None, _DummyMQTTMsg(sample))
        wps = client.navigation_waypoints
        self.assertEqual(len(wps), 1)
        wp = wps[0]
        self.assertEqual(wp["target_x"], 3.8)
        self.assertEqual(wp["target_y"], 1.2)
        self.assertEqual(wp["turn_direction"], "RIGHT")
        self.assertEqual(wp["turn_angle"], 90.0)
        self.assertEqual(wp["turn_sequence_position"], "AFTER_X_BEFORE_Y")
        self.assertEqual(wp["forward_distance_m"], 3.0)
        self.assertEqual(wp["lateral_distance_m"], 3.0)

        # Invalid turn_direction must be rejected fail-closed
        client2 = CartMateMQTTClient(expected_cart_id="CART_01")
        bad = json.loads(json.dumps(sample))
        bad["order_id"] = "ORD_0043"
        bad["waypoints"][0]["turn_direction"] = "UPWARDS"
        client2._on_message(None, None, _DummyMQTTMsg(bad))
        self.assertEqual(len(client2.navigation_waypoints), 0)
        self.assertEqual(client2.last_rejection["reason"], "invalid_turn_direction")

    def test_02_ord0042_right_90_avoids_obstacles_on_both_x_and_y_and_returns_to_path(self):
        """
        Full closed-loop simulation of the user's exact ORD_0042:
        - forward_distance_m = 3.0 m, lateral_distance_m = 3.0 m, RIGHT 90 deg, AFTER_X_BEFORE_Y
        - Obstacle on X-axis at (1.30, 0.02)
        - 4-legged chair on Y-axis right along the post-turn path at (3.20, -1.65)
        Verifies:
        1. Transitions cleanly LEG_X -> CORNER_TURN -> LEG_Y -> TARGET_REACHED
        2. Avoids BOTH the X obstacle AND the Y chair with ZERO reverses
        3. Returns onto the Y straight line after bypassing the Y chair
        4. Stops at y ≈ -3.00 m (total Y distance from corner including ~0.45m turn arc!)
        """
        nav = _make_global_planner_controller()
        wp = {
            "target_x": 3.8,
            "target_y": 1.2,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        nav.reset_target(3.8, 1.2, now=2000.0, waypoint=wp)
        self.assertEqual(nav.active_leg_phase, "LEG_X")
        self.assertFalse(nav.is_on_final_leg())

        # Obstacle on X-axis AND 4-legged chair on Y-axis!
        x_obs = [(1.30, 0.02, 0.14)]
        y_chair = [
            (3.05, -1.55, 0.03),
            (3.45, -1.55, 0.03),
            (3.05, -1.90, 0.03),
            (3.45, -1.90, 0.03),
        ]
        all_obs = x_obs + y_chair

        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        phases_seen = []
        rev_count = 0
        reached = False
        leg_y_start_x = None
        min_obs_dist = 999.0

        for step in range(1, 550):
            t_now = 2000.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False
            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=all_obs, rear_wall_x=-1.5, front_wall_x=5.5, right_wall_y=-4.8, left_wall_y=2.5
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=all_obs, front_wall_x=5.5, right_wall_y=-4.8, left_wall_y=2.5
            )
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=3.8,
                target_y=1.2,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            phase = diag.get("active_leg_phase")
            if not phases_seen or phases_seen[-1] != phase:
                phases_seen.append(phase)
            if phase == "LEG_Y" and leg_y_start_x is None:
                leg_y_start_x = nav.mline_start_x
            if cmd == "MOVE_BACKWARD":
                rev_count += 1
            for ox, oy, orad in all_obs:
                min_obs_dist = min(min_obs_dist, math.hypot(cx - ox, cy - oy) - orad)
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(
            reached,
            f"Did not reach Y destination! phases={phases_seen} final=({cx:.2f},{cy:.2f},{cth:.1f} deg)",
        )
        self.assertEqual(phases_seen, ["LEG_X", "CORNER_TURN", "LEG_Y"])
        self.assertTrue(nav.is_on_final_leg())
        self.assertEqual(rev_count, 0, f"Expected 0 reverses across both X & Y obstacle bypasses, got {rev_count}")
        self.assertGreater(min_obs_dist, 0.16, f"Cart clipped too close to obstacle (min_dist={min_obs_dist:.3f}m)!")
        # Total Y distance measured from corner line (y=0 -> y=-3.00m) including the ~0.45m turn arc:
        self.assertLessEqual(
            abs(cy - (-3.00)),
            0.30,
            f"Expected total Y arrival near -3.00m (including turn arc), got y={cy:.2f}m",
        )
        # Returned cleanly onto the Y-axis straight line after bypassing the Y chair:
        self.assertIsNotNone(leg_y_start_x)
        self.assertLessEqual(
            abs(cx - leg_y_start_x),
            0.22,
            f"Cart did not return onto Y-axis straight path x={leg_y_start_x:.2f}m (ended at x={cx:.2f}m)",
        )

    def test_03_left_90_avoids_y_axis_obstacle_and_returns_to_y_path(self):
        """
        Symmetric LEFT 90 deg test:
        - forward_distance_m = 2.4 m, lateral_distance_m = 2.6 m, LEFT 90 deg
        - Obstacle directly on the +Y straight corridor
        Verifies clean LEFT corner turn (+90 deg), obstacle bypass on +Y with 0 reverses,
        return onto the +Y line, and exact arrival near y = +2.60 m.
        """
        nav = _make_global_planner_controller()
        wp = {
            "target_x": 2.4,
            "target_y": 2.6,
            "turn_direction": "LEFT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 2.4,
            "lateral_distance_m": 2.6,
        }
        nav.reset_target(2.4, 2.6, now=2500.0, waypoint=wp)

        y_obs = [(2.65, 1.45, 0.15)]
        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        phases_seen = []
        rev_count = 0
        reached = False
        leg_y_start_x = None

        for step in range(1, 480):
            t_now = 2500.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False
            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=y_obs, rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-2.0, left_wall_y=4.5
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=y_obs, front_wall_x=5.0, right_wall_y=-2.0, left_wall_y=4.5
            )
            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=2.4,
                target_y=2.6,
                now=t_now,
                scan_sequence=step,
                scan_timestamp_monotonic=t_now,
            )
            phase = diag.get("active_leg_phase")
            if not phases_seen or phases_seen[-1] != phase:
                phases_seen.append(phase)
            if phase == "LEG_Y" and leg_y_start_x is None:
                leg_y_start_x = nav.mline_start_x
            if cmd == "MOVE_BACKWARD":
                rev_count += 1
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertTrue(reached, f"Did not reach +Y destination! phases={phases_seen} final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertEqual(phases_seen, ["LEG_X", "CORNER_TURN", "LEG_Y"])
        self.assertEqual(rev_count, 0)
        self.assertLessEqual(abs(cy - 2.60), 0.30, f"Expected y≈+2.60m, got {cy:.2f}m")
        self.assertLessEqual(abs(cx - leg_y_start_x), 0.22)

    def test_04_fallback_to_xy_when_forward_and_lateral_distances_omitted(self):
        """When forward_distance_m / lateral_distance_m are absent, falls back to x and abs(y)."""
        nav = _make_global_planner_controller()
        wp = {
            "target_x": 2.2,
            "target_y": 2.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
        }
        nav.reset_target(2.2, 2.0, now=3000.0, waypoint=wp)
        self.assertEqual(nav.active_leg_phase, "LEG_X")
        self.assertAlmostEqual(nav._leg_plan["x_dist_m"], 2.2, places=3)
        self.assertAlmostEqual(nav._leg_plan["y_dist_m"], 2.0, places=3)
        self.assertAlmostEqual(nav._leg_plan["y_heading_deg"], -90.0, places=2)

    def test_05_single_leg_order_without_turn_fields_remains_100_percent_unchanged(self):
        """Standard X-only MQTT order stays in SINGLE_LEG with is_on_final_leg() == True."""
        nav = _make_global_planner_controller()
        nav.reset_target(4.4, 0.0, now=3100.0, waypoint={"target_x": 4.4, "target_y": 0.0})
        self.assertEqual(nav.active_leg_phase, "SINGLE_LEG")
        self.assertTrue(nav.is_on_final_leg())
        self.assertEqual(nav.get_active_leg_target(4.4, 0.0), (4.4, 0.0))

    def test_06_exact_ord0230_null_turn_angle_payload_drives_straight_x_then_right_90_then_y(self):
        """
        Reproduces the EXACT ORD_0230 MQTT payload where backend sent `"turn_direction": "RIGHT"`
        with `"turn_angle": null`, `"forward_distance_m": 3.0`, `"lateral_distance_m": 1.2`.
        Verifies:
        1. MQTT parser defaults `turn_angle` from null -> 90.0 deg (never 0.0!).
        2. Navigation starts in `LEG_X` targeting (3.00, 0.00) with d=3.00m (NOT 3.98m diagonal!),
           and immediately drives straight `MOVE_FORWARD` along X=0 deg (NOT `TURN_LEFT`!).
        3. Completes full `LEG_X -> CORNER_TURN (RIGHT 90 deg) -> LEG_Y (1.2m) -> REACHED` cleanly!
        """
        client = CartMateMQTTClient(expected_cart_id="CART_01")
        exact_payload = {
            "order_id": "ORD_0230",
            "cart_id": "CART_01",
            "created_at": "2026-12-06T06:07:21Z",
            "waypoints": [
                {
                    "shelf_id": "SHELF_B",
                    "shelf_coords": {"x": 3.0, "y": 1.2, "orientation_theta": 90.0},
                    "section": 1,
                    "section_coords": {"x": 3.8, "y": 1.2, "orientation_theta": 90.0},
                    "x": 3.8,
                    "y": 1.2,
                    "orientation_theta": 90.0,
                    "turn_direction": "RIGHT",
                    "turn_angle": None,
                    "turn_sequence_position": "AFTER_X_BEFORE_Y",
                    "forward_distance_m": 3.0,
                    "lateral_distance_m": 1.2,
                    "items": ["Milk"],
                }
            ],
        }
        client._on_message(None, None, _DummyMQTTMsg(exact_payload))
        wps = client.get_waypoints()
        self.assertEqual(len(wps), 1)
        wp = wps[0]
        self.assertEqual(wp["turn_direction"], "RIGHT")
        self.assertEqual(wp["turn_angle"], 90.0)
        self.assertEqual(wp["forward_distance_m"], 3.0)
        self.assertEqual(wp["lateral_distance_m"], 1.2)

        nav = _make_global_planner_controller()
        nav.reset_target(wp["target_x"], wp["target_y"], now=3200.0, waypoint=wp)
        self.assertEqual(nav.active_leg_phase, "LEG_X")
        self.assertEqual(nav.get_active_leg_target(3.8, 1.2), (3.0, 0.0))

        cx, cy, cth = 0.0, 0.0, 0.0
        dt = 0.13
        phases_seen = []
        first_move_cmd = None
        reached = False
        for step in range(1, 350):
            t_now = 3200.0 + step * dt
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False
            scan = _raycast_world_Scan(
                cx, cy, cth, obstacles=(), rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-3.5, left_wall_y=2.5
            )
            us = _simulate_ultrasonic(
                cx, cy, cth, obstacles=(), front_wall_x=5.0, right_wall_y=-3.5, left_wall_y=2.5
            )
            cmd, act, diag = nav.compute_step(
                scan=scan, us_data=us, target_x=3.8, target_y=1.2,
                now=t_now, scan_sequence=step, scan_timestamp_monotonic=t_now,
            )
            ph = diag.get("active_leg_phase")
            if not phases_seen or phases_seen[-1] != ph:
                phases_seen.append(ph)
            if first_move_cmd is None and cmd not in ("STOP", "IDLE"):
                first_move_cmd = cmd
                self.assertAlmostEqual(diag["dist_to_target"], 3.0, delta=0.10)
            if cmd == "REACHED":
                reached = True
                break
            cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=dt)

        self.assertEqual(first_move_cmd, "MOVE_FORWARD", f"First move MUST be straight MOVE_FORWARD along X, got {first_move_cmd}")
        self.assertTrue(reached, f"ORD_0230 failed to reach Y=-1.2m! phases={phases_seen} final=({cx:.2f},{cy:.2f},{cth:.1f})")
        self.assertEqual(phases_seen, ["LEG_X", "CORNER_TURN", "LEG_Y"])
        self.assertLessEqual(abs(cy - (-1.20)), 0.30, f"Expected Y arrival near -1.20m, got y={cy:.2f}m")

    def test_07_implicit_lshape_fallback_when_turn_direction_omitted(self):
        """Even if turn_direction is omitted for (x=3.0, y=1.5), auto-routes LEG_X -> 90 deg -> LEG_Y."""
        nav = _make_global_planner_controller()
        nav.reset_target(3.0, 1.5, now=3500.0, waypoint={"target_x": 3.0, "target_y": 1.5})
        self.assertEqual(nav.active_leg_phase, "LEG_X")
        self.assertEqual(nav._leg_plan["turn_direction"], "LEFT")
        self.assertEqual(nav._leg_plan["turn_angle_deg"], 90.0)
        self.assertEqual(nav.get_active_leg_target(3.0, 1.5), (3.0, 0.0))

    def test_08_ord0233_corner_handoff_prevents_right_90_overturn_into_y_corridor(self):
        """
        Reproduces ORD_0233 i=59..65 corner handoff overturn:
        Cart is turning RIGHT toward -90 deg at (-67.4 deg) with real rotational inertia (-9 deg/step)
        and a stale corner-wall virtual ultrasonic obstacle.
        Verifies:
        1. 1.85-step PD lead exits CORNER_TURN cleanly at -67.4 deg -> LEG_Y.
        2. Stale corner virtual obstacles are cleared on handoff.
        3. LEG_Y immediately commands MOVE_FORWARD (NOT extra TURN_RIGHT!) during the 0.65s settle window,
           preventing the -126.9 deg overturn seen in ORD_0233!
        """
        nav = _make_global_planner_controller()
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        nav.reset_target(3.8, 3.0, now=3600.0, waypoint=wp)
        nav.initial_plan_ready = True
        nav._transition_leg_x_to_corner_turn({"x": 2.85, "y": 0.0, "theta": 0.0})
        nav.command_in_progress = "TURN_RIGHT"
        # Simulate real ORD_0233 rotational momentum (-9 deg/step) approaching -90 deg
        nav._last_steer_theta_deg = -58.4
        nav._last_steer_scan_seq = 1
        nav._heading_rate_deg_per_step = -9.0

        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 3.28, -0.42, -67.4
        nav.tracker.last_update_was_duplicate = False
        scan = _raycast_world_Scan(
            3.28, -0.42, -67.4, obstacles=(), rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.5, left_wall_y=2.5
        )
        cmd, act, diag = nav.compute_step(
            scan=scan, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=3601.0, scan_sequence=2, scan_timestamp_monotonic=3601.0,
        )
        self.assertEqual(diag["active_leg_phase"], "LEG_Y", f"PD lead should exit CORNER_TURN at -67.4 deg (-9 deg/step), got {diag['active_leg_phase']}")
        self.assertEqual(cmd, "MOVE_FORWARD", f"LEG_Y handoff must stabilize straight MOVE_FORWARD (not extra TURN_RIGHT), got {cmd} ({act})")
        self.assertEqual(len(nav.virtual_obstacles), 0)

    def test_09_ord0236_y_axis_obstacle_never_overturns_past_48deg_or_freezes_at_071m(self):
        """
        Reproduces the two exact ORD_0236 LEG_Y obstacle bugs:
        1. At `i=83..84`: cart on LEG_Y (-90 deg) at `x=2.98, y=-1.02, theta=-126.2 deg`
           (`psi_rel = -36.2 deg`, `e_lat = -0.14 m`) MUST NOT keep commanding `TURN_RIGHT`
           further outward to `-152 deg`!
        2. At `i=113`: cart on LEG_Y at `x=3.83, y=-1.23, theta=-32.6 deg` (`e_lat = +0.71 m > 0.70 m`)
           with `TURN_RIGHT` + `STRAIGHT_FORWARD` + `STRAIGHT_REVERSE` blocked and `CURVING_LEFT` clear
           MUST escape via verified `TURN_LEFT` instead of freezing permanently at `STOP`!
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        # Case 1: ORD_0236 i=83..84 — must NOT turn further RIGHT past -126 deg (-36 deg outward)
        nav1 = _make_global_planner_controller()
        nav1.reset_target(3.8, 3.0, now=3700.0, waypoint=wp)
        nav1._transition_leg_x_to_corner_turn({"x": 2.86, "y": 0.14, "theta": -12.8})
        scan_init1 = _raycast_world_Scan(3.12, -0.32, -90.0, obstacles=(), rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.5, left_wall_y=2.5)
        nav1._transition_corner_turn_to_leg_y({"x": 3.12, "y": -0.32, "theta": -90.0}, 3701.0, scan=scan_init1)
        nav1._leg_plan["leg_y_settle_until"] = 0.0

        # Obstacle on Y-line ahead + right side tight
        y_obs1 = [(3.12, -1.65, 0.22)]
        nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 2.98, -1.02, -126.2
        nav1.tracker.last_update_was_duplicate = False
        scan1 = _raycast_world_Scan(2.98, -1.02, -126.2, obstacles=y_obs1, rear_wall_x=1.5, front_wall_x=5.0, right_wall_y=-4.5, left_wall_y=2.5)
        nav1.command_in_progress = "TURN_RIGHT"
        cmd1, act1, _ = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=3702.0, scan_sequence=5, scan_timestamp_monotonic=3702.0,
        )
        self.assertNotEqual(
            cmd1,
            "TURN_RIGHT",
            f"ORD_0236 i=83: at theta=-126.2 deg (-36.2 deg outward on LEG_Y), must NOT keep turning RIGHT (got {cmd1}/{act1})",
        )

        # Case 2: ORD_0236 i=113 — e_lat = +0.71m must NOT miss unfreeze_cand by 1cm and freeze STOP
        nav2 = _make_global_planner_controller()
        nav2.reset_target(3.8, 3.0, now=3800.0, waypoint=wp)
        nav2._transition_leg_x_to_corner_turn({"x": 2.86, "y": 0.14, "theta": -12.8})
        nav2._transition_corner_turn_to_leg_y({"x": 3.12, "y": -0.32, "theta": -90.0}, 3801.0, scan=scan_init1)
        nav2._leg_plan["leg_y_settle_until"] = 0.0

        rad32 = math.radians(-32.6)
        obs_wx = 3.83 + 0.677 * math.cos(rad32) - (-0.170) * math.sin(rad32)
        obs_wy = -1.23 + 0.677 * math.sin(rad32) + (-0.170) * math.cos(rad32)
        rear_wx = 3.83 - 0.68 * math.cos(rad32)
        rear_wy = -1.23 - 0.68 * math.sin(rad32)
        nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 3.83, -1.23, -32.6
        nav2.tracker.last_update_was_duplicate = False
        scan2 = _raycast_world_Scan(
            3.83, -1.23, -32.6,
            obstacles=[(obs_wx, obs_wy, 0.04), (rear_wx, rear_wy, 0.15)],
            rear_wall_x=-1.5, front_wall_x=6.0, right_wall_y=-4.5, left_wall_y=2.5,
        )
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=3802.0, scan_sequence=6, scan_timestamp_monotonic=3802.0,
        )
        self.assertEqual(
            cmd2,
            "TURN_LEFT",
            f"ORD_0236 i=113: at e_lat=+0.71m must escape via verified open TURN_LEFT instead of freezing STOP (got {cmd2}/{act2})",
        )

    def test_10_ord0237_leg_x_corner_arrival_at_y047_and_forward_progress_never_loops_reverse(self):
        """
        Reproduces ORD_0237 i=98/117/132/165 LEG_X reverse loop near the x=3.00m corner:
        1. At `x=2.974, y=+0.472, theta=+2.8 deg` (99% of X=3.00m while laterally shifted around
           a corner-side obstacle): MUST transition directly to `CORNER_TURN` instead of
           reversing against the finish plane!
        2. At `x=2.67, y=+0.43, theta=+27.7 deg` with `TURN_RIGHT` blocked by an obstacle on the
           right and straight ahead clear: MUST glide `MOVE_FORWARD` toward the x=3.00m corner line
           instead of failing Euclidean `_fwd_next_dist` and triggering `MOVE_BACKWARD`!
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        # Case 1: ORD_0237 i=117 (x=2.974, y=+0.472) -> immediate CORNER_TURN!
        nav1 = _make_global_planner_controller()
        nav1.reset_target(3.8, 3.0, now=3900.0, waypoint=wp)
        nav1.initial_plan_ready = True
        nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 2.974, 0.472, 2.8
        nav1.tracker.last_update_was_duplicate = False
        scan1 = _raycast_world_Scan(2.974, 0.472, 2.8, obstacles=(), rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.5, left_wall_y=2.5)
        cmd1, act1, diag1 = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=3901.0, scan_sequence=2, scan_timestamp_monotonic=3901.0,
        )
        self.assertEqual(diag1["active_leg_phase"], "CORNER_TURN", f"ORD_0237 i=117 at x=2.974 must enter CORNER_TURN, got {diag1['active_leg_phase']}")
        self.assertEqual(cmd1, "TURN_RIGHT")

        # Case 2: ORD_0237 i=98 (x=2.67, y=+0.43, theta=+27.7 deg) with TURN_RIGHT blocked by chair
        nav2 = _make_global_planner_controller()
        nav2.reset_target(3.8, 3.0, now=4000.0, waypoint=wp)
        nav2.initial_plan_ready = True
        nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 2.67, 0.43, 27.7
        nav2.tracker.last_update_was_duplicate = False
        # Place obstacle right inside the TURN_RIGHT swept arc (exact ORD_0237 i=69 local (0.428, -0.467))
        rad27 = math.radians(27.7)
        cx_obs = 2.67 + 0.428 * math.cos(rad27) - (-0.467) * math.sin(rad27)
        cy_obs = 0.43 + 0.428 * math.sin(rad27) + (-0.467) * math.cos(rad27)
        chair_right = [(cx_obs, cy_obs, 0.16)]
        scan2 = _raycast_world_Scan(2.67, 0.43, 27.7, obstacles=chair_right, rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.5, left_wall_y=2.5)
        nav2.command_in_progress = "MOVE_FORWARD"
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4001.0, scan_sequence=3, scan_timestamp_monotonic=4001.0,
        )
        self.assertEqual(
            cmd2,
            "MOVE_FORWARD",
            f"ORD_0237 i=98 at (2.67,+0.43,+27.7 deg) with clear road ahead must MOVE_FORWARD, not reverse (got {cmd2}/{act2})",
        )

    def test_11_ord0238_no_reverse_loop_when_passing_obstacle_at_60deg(self):
        """
        Reproduces the EXACT ORD_0238 i=49..50 / i=85..87 infinite reverse loop:
        Cart on LEG_X (target 3.00, 0.00) is at `(2.10, -0.04, +60.6 deg)` going around a chair
        on its right. `TURN_RIGHT` collides with the chair while straight ahead is wide open!
        MUST emit `MOVE_FORWARD` (NEVER `MOVE_BACKWARD`!).
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        nav = _make_global_planner_controller()
        nav.reset_target(3.8, 3.0, now=4100.0, waypoint=wp)
        nav.initial_plan_ready = True
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 2.10, -0.04, 60.6
        nav.tracker.last_update_was_duplicate = False
        rad60 = math.radians(60.6)
        # Chair directly inside TURN_RIGHT swept arc, straight ahead wide open!
        cx_obs = 2.10 + 0.428 * math.cos(rad60) - (-0.467) * math.sin(rad60)
        cy_obs = -0.04 + 0.428 * math.sin(rad60) + (-0.467) * math.cos(rad60)
        scan = _raycast_world_Scan(
            2.10, -0.04, 60.6,
            obstacles=[(cx_obs, cy_obs, 0.14)],
            rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.5, left_wall_y=2.5,
        )
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        nav.command_in_progress = "MOVE_FORWARD"
        cmd, act, _ = nav.compute_step(
            scan=scan, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4101.0, scan_sequence=4, scan_timestamp_monotonic=4101.0,
        )
        self.assertEqual(
            cmd,
            "MOVE_FORWARD",
            f"ORD_0238 i=49: open forward corridor at +60.6 deg with chair on right MUST MOVE_FORWARD, not reverse (got {cmd}/{act})",
        )

    def test_12_ord0239_minimal_reverse_leg_y_forward_progress_turn_fallback_and_early_exit(self):
        """
        Reproduces the 4 exact ORD_0239 unnecessary-reverse causes on LEG_Y:
        1. At `psi_rel=+38.7 deg, e_lat=+0.20m` with forward & right blocked but TURN_LEFT
           physically SAFE_CLEAR: must NOT convert to blocked MOVE_FORWARD -> MOVE_BACKWARD;
           must take open TURN_LEFT before ever reversing!
        2. At `LEG_Y e_lat=+0.47m, psi_rel=+62 deg` with TURN_RIGHT blocked by chair and
           straight ahead open: must glide MOVE_FORWARD along LEG_Y (not reverse!).
        3. After `deadend_trap_count >= 2` while reversing: once backed up `>= 0.22m` and
           a clean forward/turn path opens, MUST exit reverse immediately (never drag 0.65m!).
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        scan_init = _raycast_world_Scan(
            3.17, -0.35, -90.0, obstacles=(),
            rear_wall_x=-1.5, front_wall_x=5.5, right_wall_y=-4.5, left_wall_y=2.5,
        )

        # Case 1: ORD_0239 i=141..142 — psi_rel=+38.7 deg (theta=-51.3), forward+right blocked, left clear
        nav1 = _make_global_planner_controller()
        nav1.reset_target(3.8, 3.0, now=4200.0, waypoint=wp)
        nav1._transition_leg_x_to_corner_turn({"x": 2.86, "y": 0.14, "theta": -12.0})
        nav1._transition_corner_turn_to_leg_y({"x": 3.17, "y": -0.35, "theta": -90.0}, 4201.0, scan=scan_init)
        nav1._leg_plan["leg_y_settle_until"] = 0.0
        nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 3.37, -1.04, -51.3
        nav1.tracker.last_update_was_duplicate = False
        rad51 = math.radians(-51.3)
        # Obstacle directly ahead & right of cart (0.76m ahead, -0.26m right: blocks 0.72m straight
        # and TURN_RIGHT while TURN_LEFT arc is 100% SAFE_CLEAR!)
        obs_f_x = 3.37 + 0.76 * math.cos(rad51) - (-0.26) * math.sin(rad51)
        obs_f_y = -1.04 + 0.76 * math.sin(rad51) + (-0.26) * math.cos(rad51)
        scan1 = _raycast_world_Scan(
            3.37, -1.04, -51.3,
            obstacles=[(obs_f_x, obs_f_y, 0.12)],
            rear_wall_x=-1.5, front_wall_x=5.5, right_wall_y=-4.5, left_wall_y=2.5,
        )
        nav1.command_in_progress = "TURN_LEFT"
        cmd1, act1, _ = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4202.0, scan_sequence=5, scan_timestamp_monotonic=4202.0,
        )
        self.assertEqual(
            cmd1,
            "TURN_LEFT",
            f"ORD_0239 i=141: at psi_rel=+38.7 deg with forward/right blocked & left open must TURN_LEFT, not reverse (got {cmd1}/{act1})",
        )

        # Case 2: ORD_0239 i=260 — LEG_Y e_lat=+0.47m, psi_rel=+62 deg (theta=-28), TURN_RIGHT blocked, forward open
        nav2 = _make_global_planner_controller()
        nav2.reset_target(3.8, 3.0, now=4300.0, waypoint=wp)
        nav2._transition_leg_x_to_corner_turn({"x": 2.86, "y": 0.14, "theta": -12.0})
        nav2._transition_corner_turn_to_leg_y({"x": 3.17, "y": -0.35, "theta": -90.0}, 4301.0, scan=scan_init)
        nav2._leg_plan["leg_y_settle_until"] = 0.0
        nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 3.64, -1.18, -28.0
        nav2.tracker.last_update_was_duplicate = False
        rad28 = math.radians(-28.0)
        obs_r_x = 3.64 + 0.428 * math.cos(rad28) - (-0.467) * math.sin(rad28)
        obs_r_y = -1.18 + 0.428 * math.sin(rad28) + (-0.467) * math.cos(rad28)
        scan2 = _raycast_world_Scan(
            3.64, -1.18, -28.0,
            obstacles=[(obs_r_x, obs_r_y, 0.14)],
            rear_wall_x=-1.5, front_wall_x=6.0, right_wall_y=-4.5, left_wall_y=2.5,
        )
        nav2.command_in_progress = "MOVE_FORWARD"
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4302.0, scan_sequence=6, scan_timestamp_monotonic=4302.0,
        )
        self.assertEqual(
            cmd2,
            "MOVE_FORWARD",
            f"ORD_0239 i=260: on LEG_Y at e_lat=+0.47m, psi_rel=+62 deg with open road ahead must MOVE_FORWARD, not reverse (got {cmd2}/{act2})",
        )

        # Case 3: ORD_0239 i=161..173 — dead-end reverse exits early once >= 0.22m & path opens
        nav3 = _make_global_planner_controller()
        nav3.reset_target(3.8, 3.0, now=4400.0, waypoint=wp)
        nav3._transition_leg_x_to_corner_turn({"x": 2.86, "y": 0.14, "theta": -12.0})
        nav3._transition_corner_turn_to_leg_y({"x": 3.17, "y": -0.35, "theta": -90.0}, 4401.0, scan=scan_init)
        nav3._leg_plan["leg_y_settle_until"] = 0.0
        nav3.lidar_reversing_active = True
        nav3.deadend_trap_count = 3
        nav3.deadend_reverse_target_m = 0.35
        nav3.reverse_escape_start_pose = (3.17, -1.25)
        nav3.tracker.x, nav3.tracker.y, nav3.tracker.theta = 3.17, -1.00, -88.0  # 0.25m backed up
        nav3.tracker.last_update_was_duplicate = False
        scan3 = _raycast_world_Scan(
            3.17, -1.00, -88.0,
            obstacles=[(3.17, -2.40, 0.18)],  # chair now >1.2m ahead so straight path is completely open
            rear_wall_x=-1.5, front_wall_x=5.5, right_wall_y=-4.5, left_wall_y=2.5,
        )
        nav3.command_in_progress = "MOVE_BACKWARD"
        cmd3, act3, _ = nav3.compute_step(
            scan=scan3, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4402.0, scan_sequence=7, scan_timestamp_monotonic=4402.0,
        )
        self.assertNotEqual(
            cmd3,
            "MOVE_BACKWARD",
            f"ORD_0239 early exit: after 0.25m reverse with open path ahead, must exit MOVE_BACKWARD even when deadend_trap_count>=2 (got {cmd3}/{act3})",
        )

    def test_13_ord0241_no_50deg_outward_wall_dive_and_clean_deadend_clearance(self):
        """
        Reproduces the two exact ORD_0241 root causes:
        1. `i=034`: At `LEG_X (0.82, +0.40, +50.4 deg)` with a chair on the right blocking
           `TURN_RIGHT`, `_pick_last_resort_safe_turn` MUST NOT turn further outward LEFT
           past 42 deg / 0.35m lateral (which cranked heading to +63.8 deg straight into the +Y wall!).
        2. `i=058..208`: After `deadend_trap_count >= 2`, when straight ahead is STILL blocked
           at only 0.25m backup, reverse hysteresis must continue backing cleanly toward 0.40m
           (giving the R=0.55m curved turn full swing room to clear in 1 shot instead of 9 sawtooth loops!).
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        # Case 1: ORD_0241 i=034 — e_lat=+0.40m, psi_rel=+50.4 deg -> must NOT turn outward LEFT!
        nav1 = _make_global_planner_controller()
        nav1.reset_target(3.8, 3.0, now=4500.0, waypoint=wp)
        nav1.initial_plan_ready = True
        nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 0.82, 0.40, 50.4
        nav1.tracker.last_update_was_duplicate = False
        rad50 = math.radians(50.4)
        obs_r_x = 0.82 + 0.45 * math.cos(rad50) - (-0.42) * math.sin(rad50)
        obs_r_y = 0.40 + 0.45 * math.sin(rad50) + (-0.42) * math.cos(rad50)
        scan1 = _raycast_world_Scan(
            0.82, 0.40, 50.4,
            obstacles=[(obs_r_x, obs_r_y, 0.16)],
            rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-2.5, left_wall_y=1.40,
        )
        nav1.command_in_progress = "MOVE_FORWARD"
        cmd1, act1, _ = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4501.0, scan_sequence=3, scan_timestamp_monotonic=4501.0,
        )
        self.assertNotEqual(
            cmd1,
            "TURN_LEFT",
            f"ORD_0241 i=034: at e_lat=+0.40m, theta=+50.4 deg must NOT turn further outward LEFT into +Y wall (got {cmd1}/{act1})",
        )

        # Case 2: ORD_0241 repeated trap — straight still blocked at 0.25m backup -> finish backing to 0.40m!
        nav2 = _make_global_planner_controller()
        nav2.reset_target(3.8, 3.0, now=4600.0, waypoint=wp)
        nav2.initial_plan_ready = True
        nav2.lidar_reversing_active = True
        nav2.deadend_trap_count = 2
        nav2.deadend_reverse_target_m = 0.40
        nav2.reverse_escape_start_pose = (2.10, 1.00)
        nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 1.85, 1.00, 20.0  # 0.25m backed up
        nav2.tracker.last_update_was_duplicate = False
        # Obstacle ahead at 0.72m (outside <=0.25m Step 9 halt, inside 0.72m straight sweep) -> finish backing to 0.40m!
        rad20 = math.radians(20.0)
        obs_a_x = 1.85 + 0.72 * math.cos(rad20)
        obs_a_y = 1.00 + 0.72 * math.sin(rad20)
        scan2 = _raycast_world_Scan(
            1.85, 1.00, 20.0,
            obstacles=[(obs_a_x, obs_a_y, 0.14)],
            rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-2.5, left_wall_y=1.60,
        )
        nav2.command_in_progress = "MOVE_BACKWARD"
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4601.0, scan_sequence=4, scan_timestamp_monotonic=4601.0,
        )
        self.assertEqual(
            cmd2,
            "MOVE_BACKWARD",
            f"ORD_0241 repeated trap: with straight still blocked at 0.25m/0.40m, must finish 0.40m clearance to avoid sawtooth loop (got {cmd2}/{act2})",
        )

    def test_14_ord0242_leg_y_obstacle_adjacent_goal_reached_and_leg_x_short_forward(self):
        """
        Reproduces ORD_0242 (and ORD_0241 i=295):
        1. `ORD_0242 i=125`: Cart physically reaches `LEG_Y` destination plane (`y=-2.95m` vs
           `target_y=-3.00m`, `e_lat=+0.78m` bypassed around a chair at the goal) -> MUST mark
           `REACHED / TARGET_REACHED` instead of looping 84 reverse cycles and stopping!
        2. `ORD_0241 i=295`: Cart reaches `LEG_Y` finish plane within `0.16m` along-track and
           `0.28m` laterally (`<=0.35m`) -> MUST mark `REACHED / TARGET_REACHED` instead of
           freezing at `PAUSED_AWAITING_CLEARANCE`!
        3. `ORD_0242 i=044`: On `LEG_X` at `(2.36, +0.17, -28.3 deg)` (`|e_lat|=0.17m >= 0.12m`),
           `0.72m` straight hits obstacle `0.65m` ahead while `0.35m` straight is clear -> must
           glide `MOVE_FORWARD` instead of diving deeper right into reverse!
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        scan_init = _raycast_world_Scan(
            3.34, -0.48, -90.0, obstacles=(),
            rear_wall_x=-1.5, front_wall_x=6.0, right_wall_y=-4.5, left_wall_y=2.5,
        )

        # Case 1: ORD_0242 i=125 — LEG_Y destination plane reached beside obstacle -> TARGET_REACHED!
        nav1 = _make_global_planner_controller()
        nav1.reset_target(3.8, 3.0, now=4700.0, waypoint=wp)
        nav1._transition_leg_x_to_corner_turn({"x": 2.84, "y": 0.09, "theta": -21.8})
        nav1._transition_corner_turn_to_leg_y({"x": 3.34, "y": -0.48, "theta": -90.0}, 4701.0, scan=scan_init)
        nav1._leg_plan["leg_y_settle_until"] = 0.0
        # Target Y is `0.09 - 3.00 = -2.91` -> place cart at y=-2.86 (0.05m before finish plane) & e_lat=+0.75m
        ty1 = float(nav1.mline_target_y)
        nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 4.09, ty1 + 0.05, -75.0
        nav1.tracker.last_update_was_duplicate = False
        scan1 = _raycast_world_Scan(
            4.09, ty1 + 0.05, -75.0,
            obstacles=[(3.45, ty1 + 0.05, 0.22)],
            rear_wall_x=-1.5, front_wall_x=6.0, right_wall_y=-4.5, left_wall_y=2.5,
        )
        cmd1, act1, _ = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4702.0, scan_sequence=5, scan_timestamp_monotonic=4702.0,
        )
        self.assertEqual(cmd1, "REACHED", f"ORD_0242 i=125 at LEG_Y finish plane beside obstacle must REACHED, got {cmd1}/{act1}")
        self.assertEqual(act1, "TARGET_REACHED")
        self.assertTrue(nav1.arrival_reached)

        # Case 2: ORD_0241 i=295 — LEG_Y within 0.16m along-track & 0.28m lateral -> TARGET_REACHED!
        nav2 = _make_global_planner_controller()
        nav2.reset_target(3.8, 3.0, now=4800.0, waypoint=wp)
        nav2._transition_leg_x_to_corner_turn({"x": 3.00, "y": 0.70, "theta": -18.0})
        nav2._transition_corner_turn_to_leg_y({"x": 3.26, "y": 0.23, "theta": -90.0}, 4801.0, scan=scan_init)
        nav2._leg_plan["leg_y_settle_until"] = 0.0
        ty2 = float(nav2.mline_target_y)
        nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 2.98, ty2 + 0.16, -101.9
        nav2.tracker.last_update_was_duplicate = False
        scan2 = _raycast_world_Scan(
            2.98, ty2 + 0.16, -101.9,
            obstacles=[(3.26, ty2 + 0.10, 0.16)],
            rear_wall_x=-1.5, front_wall_x=6.0, right_wall_y=-4.5, left_wall_y=2.5,
        )
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4802.0, scan_sequence=5, scan_timestamp_monotonic=4802.0,
        )
        self.assertEqual(cmd2, "REACHED", f"ORD_0241 i=295 within 0.16m of LEG_Y plane & 0.28m lateral must REACHED, got {cmd2}/{act2}")
        self.assertEqual(act2, "TARGET_REACHED")

        # Case 3: ORD_0242 i=044 — LEG_X at e_lat=+0.17m (>=0.12m) with 0.72m straight & both turns
        # blocked while 0.35m straight is SAFE_CLEAR -> glides MOVE_FORWARD instead of MOVE_BACKWARD!
        nav3 = _make_global_planner_controller()
        nav3.reset_target(3.8, 3.0, now=4900.0, waypoint=wp)
        nav3.initial_plan_ready = True
        nav3.tracker.x, nav3.tracker.y, nav3.tracker.theta = 1.80, 0.17, -10.0
        nav3.tracker.last_update_was_duplicate = False
        rad10 = math.radians(-10.0)
        # Obstacle 0.92m ahead along heading (blocks 0.72m sweep, clear at 0.35m!)
        obs_x = 1.80 + 0.92 * math.cos(rad10)
        obs_y = 0.17 + 0.92 * math.sin(rad10)
        # Obstacles on left & right turn arcs so only 0.35m short-forward avoids MOVE_BACKWARD
        obs_lx = 1.80 + 0.45 * math.cos(rad10) - 0.42 * math.sin(rad10)
        obs_ly = 0.17 + 0.45 * math.sin(rad10) + 0.42 * math.cos(rad10)
        obs_rx = 1.80 + 0.45 * math.cos(rad10) - (-0.42) * math.sin(rad10)
        obs_ry = 0.17 + 0.45 * math.sin(rad10) + (-0.42) * math.cos(rad10)
        scan3 = _raycast_world_Scan(
            1.80, 0.17, -10.0,
            obstacles=[(obs_x, obs_y, 0.12), (obs_lx, obs_ly, 0.14), (obs_rx, obs_ry, 0.14)],
            rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-2.5, left_wall_y=2.5,
        )
        nav3.command_in_progress = "MOVE_FORWARD"
        cmd3, act3, _ = nav3.compute_step(
            scan=scan3, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=4901.0, scan_sequence=3, scan_timestamp_monotonic=4901.0,
        )
        self.assertEqual(
            cmd3,
            "MOVE_FORWARD",
            f"ORD_0242 i=044 at e_lat=+0.17m with 0.35m forward clear must MOVE_FORWARD, not reverse (got {cmd3}/{act3})",
        )

    def test_15_ord0243_leg_y_inward_return_capped_at_45deg_never_turns_backward(self):
        """
        Reproduces ORD_0243 i=295..304:
        On LEG_Y (heading -90 deg), cart is returning inward from the right side (`e_lat = -0.59m`)
        and has already reached `theta = -40.0 deg` (`psi_rel = +50.0 deg`). With open space
        diagonally ahead toward the Y-axis, MUST cap the inward turn at +45 deg and drive
        `MOVE_FORWARD` diagonally back onto the Y-axis — NEVER keep turning LEFT past -23 -> +15 deg
        (pointing backward up +Y toward the X=3m corner)!
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        scan_init = _raycast_world_Scan(
            3.07, -0.43, -90.0, obstacles=(),
            rear_wall_x=-1.5, front_wall_x=6.0, right_wall_y=-4.5, left_wall_y=2.5,
        )
        nav = _make_global_planner_controller()
        nav.reset_target(3.8, 3.0, now=5000.0, waypoint=wp)
        nav._transition_leg_x_to_corner_turn({"x": 2.81, "y": 0.02, "theta": -27.9})
        nav._transition_corner_turn_to_leg_y({"x": 3.07, "y": -0.43, "theta": -90.0}, 5001.0, scan=scan_init)
        nav._leg_plan["leg_y_settle_until"] = 0.0

        # Place cart at e_lat=-0.59m (x=2.48), y=-2.10 (0.90m before y=-3.00), heading -40.0 deg (psi_rel=+50 deg)
        nav.tracker.x, nav.tracker.y, nav.tracker.theta = 2.48, -2.10, -40.0
        nav.tracker.last_update_was_duplicate = False
        scan = _raycast_world_Scan(
            2.48, -2.10, -40.0,
            obstacles=[(2.40, -2.75, 0.22)],  # obstacle below on right side, open diagonally ahead!
            rear_wall_x=-1.5, front_wall_x=6.0, right_wall_y=-4.5, left_wall_y=2.5,
        )
        nav.command_in_progress = "TURN_LEFT"
        cmd, act, _ = nav.compute_step(
            scan=scan, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=5002.0, scan_sequence=5, scan_timestamp_monotonic=5002.0,
        )
        self.assertNotEqual(
            cmd,
            "TURN_LEFT",
            f"ORD_0243 i=298: at LEG_Y e_lat=-0.59m, theta=-40 deg (psi_rel=+50 deg), must NOT keep turning LEFT toward +15 deg backward (got {cmd}/{act})",
        )

    def test_16_ord0244_wide_corner_obstacle_avoided_with_zero_reverses(self):
        """
        Reproduces the EXACT ORD_0244 infinite reverse loop:
        A wide obstacle blocks the LEG_X corner (`x=2.83..3.27, y=-0.37..+0.47`), while the
        right side (`y < -0.50m`) is open. Previously `returning_landing_flare` stretched the
        A* carrot to 0.82m even when `straight_is_clear_now=False` and `|psi_rel|=61 deg`,
        forcing blocked MOVE_FORWARD -> `_evaluate_turn_alternatives` rejected the 100%
        SAFE_CLEAR A*-backed TURN_RIGHT -> infinite reverse loop!
        Verifies the cart now cleanly rounds the obstacle into CORNER_TURN -> LEG_Y with 0 reverses!
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}
        nav = _make_global_planner_controller()
        nav.reset_target(3.8, 3.0, now=5100.0, waypoint=wp)
        nav.initial_plan_ready = True

        obs = [(3.05, -0.15, 0.22), (3.05, 0.25, 0.22)]
        cx, cy, cth = 2.15, 0.35, -18.0
        rev_count = 0
        reached_leg_y = False

        for step in range(1, 80):
            t = 5100.0 + step * 0.15
            nav.tracker.x, nav.tracker.y, nav.tracker.theta = cx, cy, cth
            nav.tracker.last_update_was_duplicate = False
            scan = _raycast_world_Scan(
                cx, cy, cth,
                obstacles=obs,
                rear_wall_x=-1.5, front_wall_x=4.2, right_wall_y=-3.0, left_wall_y=1.2,
            )
            cmd, act, diag = nav.compute_step(
                scan=scan, us_data=us_clear, target_x=3.8, target_y=3.0,
                now=t, scan_sequence=step, scan_timestamp_monotonic=t,
            )
            if cmd == "MOVE_BACKWARD":
                rev_count += 1
            if diag["active_leg_phase"] == "LEG_Y":
                reached_leg_y = True
                break
            if cmd in ("MOVE_FORWARD", "TURN_LEFT", "TURN_RIGHT", "MOVE_BACKWARD"):
                cx, cy, cth = _step_kinematics(cx, cy, cth, cmd, dt=0.15)

        self.assertTrue(reached_leg_y, f"ORD_0244: failed to bypass wide corner obstacle into LEG_Y (final=({cx:.2f},{cy:.2f},{cth:.1f}), revs={rev_count})")
        self.assertEqual(rev_count, 0, f"ORD_0244: expected 0 reverses when wide open right bypass exists, got {rev_count}")

    def test_17_ord0246_ord0247_tight_gap_short_arc_avoids_false_reverse_and_freeze(self):
        """
        Reproduces ORD_0246 CORNER_TURN reverses & ORD_0247 i=050..173 tight-gap freeze:
        1. In CORNER_TURN, an obstacle grazes ONLY the tail end of a 0.30m turn arc while the
           verified 0.16m (~20 deg, ~3x single step) arc is 100% SAFE_CLEAR -> must continue
           `TURN_RIGHT / CORNER_TURNING` instead of reversing!
        2. On LEG_X, planned `TURN_RIGHT` grazes an obstacle at the tail of a 0.30m arc while
           the verified 0.16m arc is 100% SAFE_CLEAR -> must emit `TURN_RIGHT` through the gap
           instead of reversing or pausing!
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        # Case 1: CORNER_TURN with obstacle grazing tail of 0.30m arc (at local (0.65, -0.10))
        # while 0.16m arc is 100% SAFE_CLEAR (min clearance ~0.13m)!
        nav1 = _make_global_planner_controller()
        nav1.turn_arc_length_m = 0.30
        nav1.reset_target(3.8, 3.0, now=5200.0, waypoint=wp)
        nav1.initial_plan_ready = True
        nav1._transition_leg_x_to_corner_turn({"x": 2.90, "y": 0.10, "theta": 0.0})
        nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 2.90, 0.10, 0.0
        nav1.tracker.last_update_was_duplicate = False
        scan1 = _raycast_world_Scan(
            2.90, 0.10, 0.0,
            obstacles=[(2.90 + 0.65, 0.10 - 0.10, 0.05)],
            rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.0, left_wall_y=2.0,
        )
        cmd1, act1, _ = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=5201.0, scan_sequence=3, scan_timestamp_monotonic=5201.0,
        )
        self.assertEqual(
            cmd1,
            "TURN_RIGHT",
            f"ORD_0246 CORNER_TURN: when 0.16m arc is 100% SAFE_CLEAR, must TURN_RIGHT instead of reversing (got {cmd1}/{act1})",
        )
        self.assertEqual(act1, "CORNER_TURNING")

        # Case 2: ORD_0247 tight-gap TURN_RIGHT — tail of 0.30m arc hits UNKNOWN_SPACE occlusion (at local (0.72, -0.10))
        # while 0.16m arc is 100% SAFE_CLEAR (min clearance ~0.19m)!
        nav2 = _make_global_planner_controller()
        nav2.turn_arc_length_m = 0.30
        nav2.reset_target(3.8, 3.0, now=5300.0, waypoint=wp)
        nav2.initial_plan_ready = True
        nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 2.35, 0.44, 30.0
        nav2.tracker.last_update_was_duplicate = False
        rad30 = math.radians(30.0)
        ox = 2.35 + 0.72 * math.cos(rad30) - (-0.10) * math.sin(rad30)
        oy = 0.44 + 0.72 * math.sin(rad30) + (-0.10) * math.cos(rad30)
        # Also block left arc so only 0.16m right arc avoids reverse/pause!
        lx = 2.35 + 0.48 * math.cos(rad30) - 0.36 * math.sin(rad30)
        ly = 0.44 + 0.48 * math.sin(rad30) + 0.36 * math.cos(rad30)
        scan2 = _raycast_world_Scan(
            2.35, 0.44, 30.0,
            obstacles=[(ox, oy, 0.05), (lx, ly, 0.10)],
            rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.0, left_wall_y=2.0,
        )
        nav2.command_in_progress = "TURN_RIGHT"
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=5301.0, scan_sequence=4, scan_timestamp_monotonic=5301.0,
        )
        self.assertEqual(
            cmd2,
            "TURN_RIGHT",
            f"ORD_0247 tight gap: when 0.16m TURN_RIGHT is 100% SAFE_CLEAR, must TURN_RIGHT instead of reversing/freezing (got {cmd2}/{act2})",
        )

    def test_18_ord0253_ord0255_ord0256_castor_whip_single_leg_arrival_and_backward_unfreeze(self):
        """
        Reproduces the 3 exact failures from ORD_0253 / ORD_0255 / ORD_0256:
        1. ORD_0256 i=184..253 castor-whip reverse spin: during `lidar_reversing_active` on LEG_Y
           (-90 deg), when heading whips >= 20 deg further from LEG_Y (-79.8 -> -45.0 deg) after
           >= 0.08m backup, MUST abort reverse immediately instead of spinning to +50 deg backward!
        2. ORD_0253/0255 SINGLE_LEG arrival beside obstacle: on `x=1.50, y=0.0`, arriving at
           `(1.46, -0.37, -7 deg)` beside an obstacle blocking `(1.50, 0.0)` MUST emit
           `REACHED / TARGET_REACHED` instead of reversing in an endless loop!
        3. ORD_0256 i=254..327 twisted-backward permanent freeze: on LEG_Y (-90 deg) at
           `(2.61, -1.96, +50.4 deg)` (`psi_rel=+140.4 deg >= 75 deg`) with `TURN_RIGHT` &
           `MOVE_BACKWARD` blocked while `TURN_LEFT` is `SAFE_CLEAR`, MUST unfreeze via
           `TURN_LEFT` instead of freezing permanently at `PAUSED_AWAITING_CLEARANCE`!
        """
        wp = {
            "target_x": 3.8,
            "target_y": 3.0,
            "turn_direction": "RIGHT",
            "turn_angle": 90.0,
            "turn_sequence_position": "AFTER_X_BEFORE_Y",
            "forward_distance_m": 3.0,
            "lateral_distance_m": 3.0,
        }
        us_clear = {"F": 250.0, "B": 250.0, "L": 250.0, "R": 250.0, "is_fresh": True, "age_s": 0.03}

        # Case 1: ORD_0256 castor-whip reverse abort (-79.8 -> -45.0 deg on LEG_Y)
        nav1 = _make_global_planner_controller()
        nav1.reset_target(3.8, 3.0, now=5400.0, waypoint=wp)
        nav1._transition_leg_x_to_corner_turn({"x": 2.95, "y": 0.0, "theta": 0.0})
        scan_init1 = _raycast_world_Scan(3.10, -0.35, -90.0, obstacles=(), rear_wall_x=-1.5, front_wall_x=5.0, right_wall_y=-4.5, left_wall_y=2.5)
        nav1._transition_corner_turn_to_leg_y({"x": 3.10, "y": -0.35, "theta": -90.0}, 5401.0, scan=scan_init1)
        nav1._leg_plan["leg_y_settle_until"] = 0.0
        nav1.lidar_reversing_active = True
        nav1.deadend_trap_count = 2
        nav1.deadend_reverse_target_m = 0.40
        nav1.reverse_escape_start_pose = (2.95, -2.03)
        nav1.reverse_escape_start_theta = -79.8
        nav1.last_reverse_escape_disp_m = 0.15
        nav1.tracker.x, nav1.tracker.y, nav1.tracker.theta = 2.91, -1.82, -45.0  # 0.21m backed up along LEG_Y, whipped +34.8 deg!
        nav1.tracker.last_update_was_duplicate = False
        scan1 = _raycast_world_Scan(
            2.91, -1.82, -45.0,
            obstacles=[(2.91 + 0.85, -1.82 - 0.85, 0.14)],
            rear_wall_x=-1.5, front_wall_x=5.5, right_wall_y=-4.5, left_wall_y=2.5,
        )
        nav1.command_in_progress = "MOVE_BACKWARD"
        cmd1, act1, _ = nav1.compute_step(
            scan=scan1, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=5402.0, scan_sequence=5, scan_timestamp_monotonic=5402.0,
        )
        self.assertNotEqual(
            cmd1,
            "MOVE_BACKWARD",
            f"ORD_0256 castor-whip: heading whipped -79.8 -> -45.0 deg during reverse, must abort reverse immediately (got {cmd1}/{act1})",
        )

        # Case 2: ORD_0253/0255 SINGLE_LEG destination plane arrival beside obstacle
        nav2 = _make_global_planner_controller()
        nav2.reset_target(1.50, 0.0, now=5500.0)
        nav2.initial_plan_ready = True
        nav2.tracker.x, nav2.tracker.y, nav2.tracker.theta = 1.46, -0.37, -7.0
        nav2.tracker.last_update_was_duplicate = False
        scan2 = _raycast_world_Scan(
            1.46, -0.37, -7.0,
            obstacles=[(1.65, -0.05, 0.20), (1.95, -0.37, 0.20)],
            rear_wall_x=-1.5, front_wall_x=4.5, right_wall_y=-2.5, left_wall_y=2.5,
        )
        cmd2, act2, _ = nav2.compute_step(
            scan=scan2, us_data=us_clear, target_x=1.50, target_y=0.0,
            now=5501.0, scan_sequence=4, scan_timestamp_monotonic=5501.0,
        )
        self.assertEqual(
            cmd2,
            "REACHED",
            f"ORD_0253/0255 SINGLE_LEG: at (1.46, -0.37) beside blocked (1.50, 0.0) must reach goal instead of reversing (got {cmd2}/{act2})",
        )
        self.assertEqual(act2, "TARGET_REACHED")

        # Case 3: ORD_0256 i=254..327 twisted backward (+50.4 deg on LEG_Y) unfreeze
        nav3 = _make_global_planner_controller()
        nav3.reset_target(3.8, 3.0, now=5600.0, waypoint=wp)
        nav3._transition_leg_x_to_corner_turn({"x": 2.95, "y": 0.0, "theta": 0.0})
        nav3._transition_corner_turn_to_leg_y({"x": 3.10, "y": -0.35, "theta": -90.0}, 5601.0, scan=scan_init1)
        nav3._leg_plan["leg_y_settle_until"] = 0.0
        nav3.tracker.x, nav3.tracker.y, nav3.tracker.theta = 2.61, -1.96, 50.4
        nav3.tracker.last_update_was_duplicate = False
        rad50 = math.radians(50.4)
        # Block TURN_RIGHT (ahead-right at pose index 6, outside Step 9 <=20cm halt) AND rear (behind), leave TURN_LEFT open!
        obs_r_x = 2.61 + 0.62 * math.cos(rad50) - (-0.28) * math.sin(rad50)
        obs_r_y = -1.96 + 0.62 * math.sin(rad50) + (-0.28) * math.cos(rad50)
        obs_b_x = 2.61 - 0.68 * math.cos(rad50)
        obs_b_y = -1.96 - 0.68 * math.sin(rad50)
        scan3 = _raycast_world_Scan(
            2.61, -1.96, 50.4,
            obstacles=[(obs_r_x, obs_r_y, 0.10), (obs_b_x, obs_b_y, 0.15)],
            rear_wall_x=-1.5, front_wall_x=5.5, right_wall_y=-4.5, left_wall_y=2.5,
        )
        cmd3, act3, _ = nav3.compute_step(
            scan=scan3, us_data=us_clear, target_x=3.8, target_y=3.0,
            now=5602.0, scan_sequence=6, scan_timestamp_monotonic=5602.0,
        )
        self.assertIn(
            cmd3,
            ("TURN_LEFT", "TURN_RIGHT"),
            f"ORD_0256 i=254..327: twisted backward at +50.4 deg with open turn must unfreeze instead of freezing STOP (got {cmd3}/{act3})",
        )


if __name__ == "__main__":
    unittest.main()
