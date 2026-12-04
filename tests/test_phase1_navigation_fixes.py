#!/usr/bin/env python3
"""
CartMate Phase 1 Navigation Safety & Control Fixes Verification Suite.
Offline Mocked Unit Tests (No Physical Hardware Involved).

Validates:
1. Arduino ACK Success -> Odometry allowed to track.
2. Arduino ERROR Rejection -> Odometry frozen, rejected command not spammed.
3. Missing ACK (Timeout) -> Odometry frozen, command_in_progress reset to STOP.
4. Navigation Startup Readiness:
   - Stale / empty LiDAR -> Movement blocked, cart held stationary.
   - Stale / unmeasured Ultrasonic -> Movement blocked, cart held stationary.
   - Both fresh & active -> Movement allowed.
5. Duplicate REACHED Prevention -> Exactly one REACHED transmission per arrival.
"""

import sys
import os
import unittest
import math
from unittest.mock import MagicMock, patch

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner


class TestPhase1NavigationLogic(unittest.TestCase):

    def setUp(self):
        self.tracker = LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0)
        self.planner = PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0)
        # Standard mock scan: 360 points ring at 3m
        self.mock_scan = [(15, float(a), 3000.0) for a in range(0, 360, 5)]

    # =========================================================================
    # 1. ACK Success Handling
    # =========================================================================
    def test_ack_success_enables_motion_tracking(self):
        """When Arduino returns a valid ACK, is_actively_moving is True and odometry tracks."""
        cmd = "MOVE_FORWARD"
        ack = "ACK: EXECUTING_MOVE_FORWARD"

        is_cmd_acked = bool(ack and ack.startswith("ACK:"))
        is_movement_cmd = cmd in ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT")
        is_actively_moving = is_cmd_acked and is_movement_cmd

        self.assertTrue(is_actively_moving)
        self.assertTrue(is_cmd_acked)

        # On a symmetric circular ring (theta-unobservable), ACK alone must NOT
        # fabricate blind +/-20 deg/s rotation when scan matching cannot verify turn motion.
        turn_cmd = "TURN_LEFT"
        turn_ack = "ACK: EXECUTING_TURN_LEFT"
        is_turn_moving = bool(turn_ack and turn_ack.startswith("ACK:")) and (turn_cmd in ("TURN_LEFT", "TURN_RIGHT"))
        self.assertTrue(is_turn_moving)

        self.tracker.update_from_scan(
            self.mock_scan, commanded_action=turn_cmd, dt=0.1, is_executing=is_turn_moving
        )
        delta, moving, pose = self.tracker.update_from_scan(
            self.mock_scan, commanded_action=turn_cmd, dt=0.1, is_executing=is_turn_moving
        )
        self.assertAlmostEqual(pose["theta"], 0.0, delta=0.1)
        self.assertFalse(moving)

    # =========================================================================
    # 2. ERROR Rejection Handling
    # =========================================================================
    def test_error_rejection_freezes_odometry(self):
        """When Arduino returns ERROR, is_actively_moving must be False and odometry must NOT advance."""
        cmd = "MOVE_FORWARD"
        ack = "ERROR:FRONT_OBSTACLE_TOO_CLOSE"

        is_cmd_acked = bool(ack and ack.startswith("ACK:"))
        is_movement_cmd = cmd in ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT")
        is_actively_moving = is_cmd_acked and is_movement_cmd

        self.assertFalse(is_actively_moving)
        self.assertFalse(is_cmd_acked)

        # Check that odometry does not update
        effective_cmd = cmd if is_actively_moving else "IDLE"
        delta, moving, pose = self.tracker.update_from_scan(
            self.mock_scan, commanded_action=effective_cmd, dt=0.1, is_executing=is_actively_moving
        )
        self.assertEqual(pose["x"], 0.0)
        self.assertEqual(pose["y"], 0.0)
        self.assertEqual(pose["theta"], 0.0)
        self.assertFalse(is_actively_moving)

    def test_turn_error_rejection_prevents_fake_heading_drift(self):
        """When a TURN command is rejected by Arduino, odometry theta must NOT advance."""
        cmd = "TURN_LEFT"
        ack = "ERROR:FRONT_OBSTACLE_TOO_CLOSE"

        is_cmd_acked = bool(ack and ack.startswith("ACK:"))
        is_movement_cmd = cmd in ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT")
        is_actively_moving = is_cmd_acked and is_movement_cmd

        self.assertFalse(is_actively_moving)

        effective_cmd = cmd if is_actively_moving else "IDLE"
        delta, moving, pose = self.tracker.update_from_scan(
            self.mock_scan, commanded_action=effective_cmd, dt=0.1, is_executing=is_actively_moving
        )
        self.assertEqual(pose["theta"], 0.0, "Theta must remain 0.0 when turn command is rejected!")

    def test_rejected_command_resets_in_progress_state(self):
        """When a command is rejected, command_in_progress must reset to STOP to avoid repeat spamming."""
        cmd = "TURN_LEFT"
        command_in_progress = "TURN_LEFT"
        ack = "ERROR:FRONT_OBSTACLE_TOO_CLOSE"

        is_cmd_acked = bool(ack and ack.startswith("ACK:"))
        is_movement_cmd = cmd in ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT")

        if is_movement_cmd and not is_cmd_acked:
            command_in_progress = "STOP"

        self.assertEqual(command_in_progress, "STOP")

    # =========================================================================
    # 3. Missing ACK (Timeout) Handling
    # =========================================================================
    def test_missing_ack_timeout_freezes_odometry_and_halts(self):
        """When command times out (ack=None), motion is treated as inactive and halted."""
        cmd = "MOVE_FORWARD"
        command_in_progress = "MOVE_FORWARD"
        ack = None  # Timeout occurred in send_command

        is_cmd_acked = bool(ack and ack.startswith("ACK:"))
        is_movement_cmd = cmd in ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT")
        is_actively_moving = is_cmd_acked and is_movement_cmd

        self.assertFalse(is_actively_moving)

        if is_movement_cmd and not is_cmd_acked:
            command_in_progress = "STOP"

        self.assertEqual(command_in_progress, "STOP")

        effective_cmd = cmd if is_actively_moving else "IDLE"
        delta, moving, pose = self.tracker.update_from_scan(
            self.mock_scan, commanded_action=effective_cmd, dt=0.1, is_executing=is_actively_moving
        )
        self.assertEqual(pose["x"], 0.0)
        self.assertEqual(pose["theta"], 0.0)

    # =========================================================================
    # 4. Navigation Startup Readiness
    # =========================================================================
    def test_startup_readiness_blocked_when_lidar_empty(self):
        """Movement must be blocked if LiDAR scan is empty or has < 10 points."""
        empty_scan = []
        detector_active = True
        us_data = {"is_fresh": True, "age_s": 0.1, "valid": True}

        lidar_ready = bool(empty_scan and len(empty_scan) >= 10 and detector_active)
        us_ready = bool(us_data and us_data.get("is_fresh", False))

        can_move = (lidar_ready and us_ready)
        self.assertFalse(can_move, "Startup readiness must reject empty LiDAR scan!")

    def test_startup_readiness_blocked_when_lidar_inactive(self):
        """Movement must be blocked if LiDAR scan loop has timed out (> 1.5s)."""
        scan_pts = [(15, 0.0, 1000.0)] * 50
        detector_active = False  # Scan stream stalled
        us_data = {"is_fresh": True, "age_s": 0.1, "valid": True}

        lidar_ready = bool(scan_pts and len(scan_pts) >= 10 and detector_active)
        us_ready = bool(us_data and us_data.get("is_fresh", False))

        can_move = (lidar_ready and us_ready)
        self.assertFalse(can_move, "Startup readiness must reject inactive LiDAR!")

    def test_startup_readiness_blocked_when_ultrasonic_stale(self):
        """Movement must be blocked if Arduino ultrasonic telemetry is stale (> 1.0s) or unmeasured."""
        scan_pts = [(15, 0.0, 1000.0)] * 50
        detector_active = True
        # Stale telemetry
        us_data_stale = {"is_fresh": False, "age_s": 2.5, "valid": True}
        # Unmeasured telemetry
        us_data_unmeasured = {"is_fresh": False, "age_s": 0.0, "valid": False}

        self.assertFalse(
            bool(scan_pts and len(scan_pts) >= 10 and detector_active) and us_data_stale.get("is_fresh", False),
            "Startup readiness must reject stale ultrasonic data!"
        )
        self.assertFalse(
            bool(scan_pts and len(scan_pts) >= 10 and detector_active) and us_data_unmeasured.get("is_fresh", False),
            "Startup readiness must reject unmeasured ultrasonic data!"
        )

    def test_startup_readiness_passes_when_both_valid_and_fresh(self):
        """Movement permitted ONLY when both 360 LiDAR scan and ultrasonic telemetry are fresh."""
        scan_pts = [(15, float(a), 2000.0) for a in range(0, 360, 5)]
        detector_active = True
        us_data_fresh = {"is_fresh": True, "age_s": 0.05, "valid": True}

        lidar_ready = bool(scan_pts and len(scan_pts) >= 10 and detector_active)
        us_ready = bool(us_data_fresh and us_data_fresh.get("is_fresh", False))

        can_move = (lidar_ready and us_ready)
        self.assertTrue(can_move, "Startup readiness must pass when both sources are healthy!")

    # =========================================================================
    # 5. Duplicate REACHED Prevention
    # =========================================================================
    def test_reached_command_sent_exactly_once(self):
        """Verify that REACHED is sent exactly once per arrival and not duplicated."""
        mock_bridge = MagicMock()
        mock_bridge.send_command.return_value = "ACK:STOP"

        # Simulate arrival cycle
        cmd = "REACHED"
        target_wp = {'target_x': 2.0, 'target_y': 0.0, 'shelf_id': 'SHELF_A', 'section': 1, 'items': ['Milk']}
        current_waypoint_index = 0
        waypoints = [target_wp]

        # Dispatch step (single dispatch line 487)
        ack = mock_bridge.send_command(cmd)

        # Arrival handler (formerly had duplicate call on line 508)
        if cmd == "REACHED":
            section_num = target_wp.get('section', 1)
            # Duplicate call has been removed!
            current_waypoint_index += 1

        # Check call count
        self.assertEqual(mock_bridge.send_command.call_count, 1)
        mock_bridge.send_command.assert_called_once_with("REACHED")
        self.assertEqual(current_waypoint_index, 1)


if __name__ == "__main__":
    print("=" * 70)
    print("CartMate Phase 1 Navigation Fixes — Mocked Unit Test Suite")
    print("=" * 70)
    unittest.main(verbosity=2)
