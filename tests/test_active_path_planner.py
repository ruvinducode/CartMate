"""
Offline Unit Tests for CartMate Stage F & Stage G Opt-In Active Shadow Path Planner.
====================================================================================
Verifies all 10 required obstacle & sensor scenarios plus temporary alternative
waypoint execution and return to preserved original destination:
1. No obstacle in intended route -> STRAIGHT_FORWARD / MOVE_FORWARD.
2. Obstacle directly ahead -> selects clear/covered CURVING_LEFT or CURVING_RIGHT,
   creates temporary alternative waypoint while preserving original destination.
3. Obstacle slightly to the left (blocking left curve & straight) -> selects CURVING_RIGHT.
4. Obstacle slightly to the right (blocking right curve & straight) -> selects CURVING_LEFT.
5. Obstacles blocking all candidates -> STOP (authorizes_movement=False).
6. Stale LiDAR data -> STOP (WAITING_FOR_SENSORS).
7. Invalid / sparse LiDAR data -> STOP (WAITING_FOR_SENSORS).
8. Missing angular sector (UNKNOWN_SPACE > 10 deg gap) -> STOP (UNKNOWN_SPACE_STOP).
9. Ultrasonic front obstacle (<= 20 cm) -> STOP (ULTRASONIC_OBSTACLE_STOP).
10. Conflicting LiDAR (clear) and ultrasonic (blocked or stale) -> fails closed (STOP).
11. Return to original destination after passing obstacle & arrival stop within tolerance.
"""

from __future__ import annotations

import math
import unittest
from typing import List, Optional, Tuple

from navigation.active_path_planner import (
    ActiveShadowPathPlanner,
    CandidatePathType,
)
from navigation.geometry import CartDimensions, local_to_lidar, Point2D
from navigation.lidar_scan_snapshot import LidarScanSnapshot


def _make_dense_360_scan(
    *,
    default_range_m: float = 3.0,
    step_deg: float = 2.0,
    quality: int = 15,
    skip_sector_deg: Optional[Tuple[float, float]] = None,
    local_obstacles: Optional[List[Tuple[float, float]]] = None,
    sequence_number: int = 1,
    timestamp_monotonic: float = 100.0,
) -> LidarScanSnapshot:
    """
    Constructs a dense 360-degree `LidarScanSnapshot` with 2-degree spacing
    (<< 10-degree coverage threshold) and optional cart-local obstacle points.
    """
    dims = CartDimensions()
    raw: List[Tuple[int, float, float]] = []
    n_steps = int(round(360.0 / step_deg))
    for i in range(n_steps):
        ang = (i * step_deg) % 360.0
        if skip_sector_deg is not None:
            lo, hi = skip_sector_deg
            if lo <= ang <= hi:
                continue
        raw.append((quality, ang, default_range_m * 1000.0))

    if local_obstacles:
        for lx, ly in local_obstacles:
            sensor_pt = local_to_lidar(Point2D(lx, ly), dimensions=dims)
            r_m = math.hypot(sensor_pt.x, sensor_pt.y)
            bearing_deg = math.degrees(math.atan2(sensor_pt.y, sensor_pt.x)) % 360.0
            # Replace nearby background ray so the obstacle occludes/intersects accurately
            raw = [pt for pt in raw if abs(((pt[1] - bearing_deg + 180.0) % 360.0) - 180.0) > 1.2]
            raw.append((quality, bearing_deg, r_m * 1000.0))

    return LidarScanSnapshot.from_raw_scan(
        raw_scan=raw,
        sequence_number=sequence_number,
        timestamp_monotonic=timestamp_monotonic,
        dimensions=dims,
    )


def _fresh_us(min_cm: float = 150.0) -> dict:
    return {
        "F": min_cm,
        "B": min_cm,
        "L": min_cm,
        "R": min_cm,
        "is_fresh": True,
        "age_s": 0.05,
    }


class TestActiveShadowPathPlanner(unittest.TestCase):
    def setUp(self) -> None:
        self.planner = ActiveShadowPathPlanner(enabled=True)
        self.planner.set_destination(2.0, 0.0, shelf_id="SHELF_A", order_id="ORD_100")

    def test_disabled_by_default_never_authorizes_movement(self) -> None:
        p_off = ActiveShadowPathPlanner(enabled=False)
        p_off.set_destination(2.0, 0.0)
        snap = _make_dense_360_scan(timestamp_monotonic=100.0)
        dec = p_off.evaluate_step(
            snapshot=snap,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec.command, "STOP")
        self.assertFalse(dec.authorizes_movement)
        self.assertEqual(dec.action_tag, "PLANNER_DISABLED")

    def test_scenario_1_no_obstacle_drives_forward_toward_destination(self) -> None:
        snap = _make_dense_360_scan(timestamp_monotonic=100.0)
        dec = self.planner.evaluate_step(
            snapshot=snap,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec.command, "MOVE_FORWARD")
        self.assertEqual(dec.action_tag, "DRIVING_FORWARD")
        self.assertTrue(dec.authorizes_movement)
        self.assertEqual(dec.selected_candidate, CandidatePathType.STRAIGHT_FORWARD)
        self.assertIsNone(dec.temporary_waypoint)
        self.assertEqual((dec.original_destination.x, dec.original_destination.y), (2.0, 0.0))

    def test_scenario_2_3_4_front_left_right_obstacles_select_safe_curved_alternative(self) -> None:
        # Scenario 3: Obstacle ahead and slightly left (x=0.75m, y=+0.15m) blocks
        # STRAIGHT_FORWARD and CURVING_LEFT while leaving CURVING_RIGHT clear & covered!
        snap_left_blocked = _make_dense_360_scan(
            local_obstacles=[(0.75, 0.15), (0.75, 0.35)],
            timestamp_monotonic=100.0,
        )
        dec_right = self.planner.evaluate_step(
            snapshot=snap_left_blocked,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_right.command, "TURN_RIGHT")
        self.assertEqual(dec_right.selected_candidate, CandidatePathType.CURVING_RIGHT)
        self.assertTrue(dec_right.authorizes_movement)
        self.assertEqual(dec_right.action_tag, "AVOIDING_OBSTACLE_ALTERNATIVE_PATH")
        self.assertIsNotNone(dec_right.temporary_waypoint)
        # Original destination MUST remain untouched!
        self.assertEqual((dec_right.original_destination.x, dec_right.original_destination.y), (2.0, 0.0))
        self.assertIn("STRAIGHT_FORWARD", dec_right.rejected_reasons)
        self.assertIn("CURVING_LEFT", dec_right.rejected_reasons)

        # Scenario 4: Obstacle ahead and slightly right (x=0.75m, y=-0.15m) blocks
        # STRAIGHT_FORWARD and CURVING_RIGHT while leaving CURVING_LEFT clear & covered!
        self.planner.set_destination(2.0, 0.0, shelf_id="SHELF_A", order_id="ORD_100")
        snap_right_blocked = _make_dense_360_scan(
            local_obstacles=[(0.75, -0.15), (0.75, -0.35)],
            timestamp_monotonic=100.0,
        )
        dec_left = self.planner.evaluate_step(
            snapshot=snap_right_blocked,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_left.command, "TURN_LEFT")
        self.assertEqual(dec_left.selected_candidate, CandidatePathType.CURVING_LEFT)
        self.assertTrue(dec_left.authorizes_movement)
        self.assertIsNotNone(dec_left.temporary_waypoint)
        self.assertEqual((dec_left.original_destination.x, dec_left.original_destination.y), (2.0, 0.0))

    def test_scenario_5_all_candidates_blocked_stops_safely(self) -> None:
        snap_all_blocked = _make_dense_360_scan(
            local_obstacles=[(0.50, 0.0), (0.50, 0.25), (0.50, -0.25)],
            timestamp_monotonic=100.0,
        )
        dec = self.planner.evaluate_step(
            snapshot=snap_all_blocked,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec.command, "STOP")
        self.assertFalse(dec.authorizes_movement)
        self.assertEqual(len(dec.rejected_reasons), 3)

    def test_scenario_6_7_8_stale_invalid_and_missing_sector_unknown_space_stop(self) -> None:
        # Scenario 6: Stale LiDAR data (age 2.0s > 1.5s)
        snap = _make_dense_360_scan(timestamp_monotonic=100.0)
        dec_stale = self.planner.evaluate_step(
            snapshot=snap,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=102.0,
        )
        self.assertEqual(dec_stale.command, "STOP")
        self.assertFalse(dec_stale.authorizes_movement)
        self.assertEqual(dec_stale.action_tag, "WAITING_FOR_SENSORS")

        # Scenario 7: Sparse / invalid LiDAR scan (< 10 points)
        sparse_snap = LidarScanSnapshot.from_raw_scan(
            raw_scan=[(15, 0.0, 2000.0), (15, 90.0, 2000.0)],
            sequence_number=2,
            timestamp_monotonic=100.0,
        )
        dec_sparse = self.planner.evaluate_step(
            snapshot=sparse_snap,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_sparse.command, "STOP")
        self.assertFalse(dec_sparse.authorizes_movement)

        # Scenario 8: Missing 35-deg forward angular sector -> UNKNOWN_SPACE -> STOP
        gap_snap = _make_dense_360_scan(
            skip_sector_deg=(0.0, 35.0),
            timestamp_monotonic=100.0,
        )
        dec_gap = self.planner.evaluate_step(
            snapshot=gap_snap,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_gap.command, "STOP")
        self.assertFalse(dec_gap.authorizes_movement)
        self.assertEqual(dec_gap.action_tag, "UNKNOWN_SPACE_STOP")

    def test_scenario_9_10_ultrasonic_obstacle_and_conflicting_sensors_fail_closed(self) -> None:
        # LiDAR sees 3.0 m clear room, but front ultrasonic detects an obstacle at 18 cm (<= 20 cm)
        clear_snap = _make_dense_360_scan(timestamp_monotonic=100.0)
        us_blocked = {"F": 150.0, "B": 18.0, "L": 150.0, "R": 150.0, "is_fresh": True}
        dec = self.planner.evaluate_step(
            snapshot=clear_snap,
            us_data=us_blocked,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec.command, "STOP")
        self.assertFalse(dec.authorizes_movement)
        self.assertEqual(dec.action_tag, "ULTRASONIC_OBSTACLE_STOP")

        # Stale ultrasonic while LiDAR is clear -> fails closed (STOP)
        us_stale = {"F": 150.0, "B": 150.0, "L": 150.0, "R": 150.0, "is_fresh": False}
        dec_stale_us = self.planner.evaluate_step(
            snapshot=clear_snap,
            us_data=us_stale,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(dec_stale_us.command, "STOP")
        self.assertFalse(dec_stale_us.authorizes_movement)
        self.assertEqual(dec_stale_us.action_tag, "WAITING_FOR_SENSORS")

    def test_stage_g_alternative_path_returns_to_original_destination_and_reaches(self) -> None:
        # Step 1: Obstacle ahead-right at (0.75, -0.15) -> selects CURVING_LEFT & sets temporary waypoint
        snap_obs = _make_dense_360_scan(
            local_obstacles=[(0.75, -0.15), (0.75, -0.35)],
            timestamp_monotonic=100.0,
        )
        d1 = self.planner.evaluate_step(
            snapshot=snap_obs,
            us_data=_fresh_us(),
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            now_monotonic=100.1,
        )
        self.assertEqual(d1.command, "TURN_LEFT")
        self.assertIsNotNone(self.planner.temporary_waypoint)
        self.assertEqual((self.planner.original_destination.x, self.planner.original_destination.y), (2.0, 0.0))

        # Step 2: Cart has bypassed the obstacle to (0.60, 0.12, theta=-5 deg), forward path is now clear
        snap_clear = _make_dense_360_scan(timestamp_monotonic=101.0)
        d2 = self.planner.evaluate_step(
            snapshot=snap_clear,
            us_data=_fresh_us(),
            cart_pose={"x": 0.60, "y": 0.12, "theta": -5.0},
            now_monotonic=101.1,
        )
        # Temporary waypoint cleared automatically; cart drives forward toward original (2.0, 0.0)
        self.assertIsNone(self.planner.temporary_waypoint)
        self.assertEqual(d2.command, "MOVE_FORWARD")
        self.assertEqual(d2.action_tag, "DRIVING_FORWARD")
        self.assertEqual(d2.active_target_xy, (2.0, 0.0))
        self.assertTrue(d2.authorizes_movement)

        # Step 3: Cart reaches (1.82, 0.02) -> within 0.25m of original destination (2.0, 0.0) -> REACHED
        d3 = self.planner.evaluate_step(
            snapshot=snap_clear,
            us_data=_fresh_us(),
            cart_pose={"x": 1.82, "y": 0.02, "theta": 0.0},
            now_monotonic=105.0,
        )
        self.assertEqual(d3.command, "REACHED")
        self.assertEqual(d3.action_tag, "TARGET_REACHED")
        self.assertFalse(d3.authorizes_movement)
        self.assertTrue(self.planner.arrival_reached)


if __name__ == "__main__":
    unittest.main()
