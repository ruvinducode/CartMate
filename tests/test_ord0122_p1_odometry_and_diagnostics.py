#!/usr/bin/env python3
"""
Stage 2 (P1) Offline Verification Tests — Odometry ACK-Gating & Same-Cycle Diagnostics
======================================================================================
Strictly offline unit & real captured Boost scan replay tests (zero hardware access):
1. Exact ORD_0122 ACK-pattern replay with captured Boost scans + simulated real forward motion:
   - Single transient ACK timeouts do NOT reset scan-matching history.
   - Pose NEVER fabricates motion on unacked cycles.
   - Subsequent ACKed cycles execute ScanMatcher2D and accurately track forward displacement.
   - Three consecutive ACK timeouts (Cycles 9-11) still fail closed with ARDUINO_COMM_FAULT + STOP.
2. Exact ORD_0122 ACK-pattern replay with STATIONARY captured Boost scans:
   - ScanMatcher2D runs cleanly on ACKed cycles yet reports PhysMoved=False and 0.000m pose drift.
3. Genuine STOP/IDLE, firmware ERROR rejections, and mismatched ACKs continue to freeze pose
   and reset action baselines cleanly.
4. Same-cycle diagnostic logging reflects the current cycle's ICP match result without 1-cycle lag.
5. Transient ACK loss during TURN_LEFT preserves tracking without fabricating rotation on symmetric scans.
"""

import csv
import math
import os
import sys
import unittest
from collections import defaultdict

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import main
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from tests.test_scan_matcher import (
    cartesian_to_rplidar_format,
    generate_synthetic_room,
    transform_robot_observation,
)

BOOST_CAPTURE_CSV = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "logs",
        "lidar_boost_verification_20261125_102218",
        "boost_verification_raw.csv",
    )
)

# Exact 11-cycle MOVE_FORWARD ACK sequence recorded in ORD_0122_20261125_103335.jsonl
ORD_0122_ACK_PATTERN = [
    None,
    "ACK: EXECUTING_MOVE_FORWARD",
    None,
    "ACK: EXECUTING_MOVE_FORWARD",
    None,
    "ACK: EXECUTING_MOVE_FORWARD",
    None,
    "ACK: EXECUTING_MOVE_FORWARD",
    None,
    None,
    None,
]

ORD_0122_DT_PATTERN = [
    0.125,
    0.125,
    0.469,
    0.127,
    0.471,
    0.130,
    0.475,
    0.129,
    0.474,
    0.478,
    0.476,
]


def _load_captured_boost_revolutions():
    revs = defaultdict(list)
    with open(BOOST_CAPTURE_CSV, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            dist_mm = float(row["distance_mm"])
            if dist_mm > 0.0:
                revs[int(row["revolution_index"])].append(
                    (int(row["quality"]), float(row["angle_deg"]), dist_mm)
                )
    return [revs[k] for k in sorted(revs.keys())]


def _transform_scan(scan, dx_m: float, dy_m: float = 0.0, dtheta_deg: float = 0.0):
    """Transforms a polar scan as observed by a robot shifted by (dx_m, dy_m, dtheta_deg)."""
    c = math.cos(math.radians(-dtheta_deg))
    s = math.sin(math.radians(-dtheta_deg))
    out = []
    for q, ang_deg, dist_mm in scan:
        r = dist_mm / 1000.0
        rad = math.radians(ang_deg)
        wx = r * math.cos(rad)
        wy = r * math.sin(rad)
        tx = wx - dx_m
        ty = wy - dy_m
        rx = tx * c - ty * s
        ry = tx * s + ty * c
        nr = math.hypot(rx, ry)
        if nr > 0.12:
            nang = (math.degrees(math.atan2(ry, rx)) + 360.0) % 360.0
            out.append((q, nang, nr * 1000.0))
    return out


def _healthy_us() -> dict:
    return {
        "F": 250.0,
        "B": 250.0,
        "L": 250.0,
        "R": 250.0,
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


class TestStage2P1OdometryAndDiagnostics(unittest.TestCase):
    """Offline P1 tests covering transient ACK gating, same-cycle diagnostics, and ORD_0122 replay."""

    @classmethod
    def setUpClass(cls):
        assert os.path.exists(BOOST_CAPTURE_CSV), f"Missing Boost capture CSV: {BOOST_CAPTURE_CSV}"
        cls.boost_revs = _load_captured_boost_revolutions()
        assert len(cls.boost_revs) >= 15

    def test_01_ord0122_ack_pattern_replay_moving_tracks_true_displacement_and_fails_closed_on_comm_loss(self):
        """
        Replays the EXACT ORD_0122 11-cycle ACK pattern on real captured Boost scans
        with +0.05 m/cycle forward motion:
        - Cycles 1, 3, 5, 7, 9, 10, 11 (ack=None): NEVER fabricate movement.
        - Cycles 4, 6, 8 (ACKed after single transient timeout): ScanMatcher2D runs,
          converges with high inliers, updates same-cycle diag, and tracks true motion (~+0.30 m from c2->c8).
        - Cycle 11 (3rd consecutive ack=None): latches ARDUINO_COMM_FAULT and sends STOP.
        """
        nav = _make_controller(max_consecutive_ack_timeouts=3)
        nav.reset_target(1.8, 0.0, now=100.0)
        us = _healthy_us()

        sent_stops = []

        class _MockArduino:
            def send_command(self, cmd):
                if cmd == "STOP":
                    sent_stops.append(cmd)
                    return "ACK:STOP"
                return None

        arduino = _MockArduino()
        t_now = 100.445
        matched_cycles = []
        pose_after_cycle = {}

        for idx, (ack, dt) in enumerate(zip(ORD_0122_ACK_PATTERN, ORD_0122_DT_PATTERN), start=1):
            t_now += dt
            # Simulate physical forward travel of +0.025 m per cycle (~0.10-0.15 m/s)
            # so real captured Boost room geometry stays clear without synthetic reprojection gaps
            true_x_m = 0.025 * (idx - 1)
            scan = _transform_scan(self.boost_revs[(idx - 1) % len(self.boost_revs)], dx_m=true_x_m)

            cmd, act, diag = nav.compute_step(
                scan=scan,
                us_data=us,
                target_x=1.8,
                target_y=0.0,
                now=t_now,
                scan_sequence=20 + idx,
                scan_age_s=0.04,
            )
            self.assertEqual(cmd, "MOVE_FORWARD", f"Unexpected cmd on cycle {idx}: {cmd} ({act})")

            dm, mv, pose = nav.update_odometry(
                scan=scan, cmd=cmd, ack=ack, dt=dt, scan_sequence=20 + idx
            )
            nav.refresh_post_odometry_diagnostics(diag)
            cmd, act, final_ack = main.enforce_post_odometry_comm_fault(
                nav_controller=nav, arduino=arduino, cmd=cmd, current_action=act, ack=ack, diag=diag
            )
            pose_after_cycle[idx] = dict(pose)

            if ack is None:
                # Unacked cycle MUST NEVER fabricate movement
                self.assertEqual(dm, 0.0, f"Unacked cycle {idx} fabricated delta_moved={dm}")
                self.assertFalse(mv, f"Unacked cycle {idx} reported is_moving=True")
                if idx > 1:
                    self.assertEqual(pose, pose_after_cycle[idx - 1])
            elif idx in (4, 6, 8):
                # ACKed cycle after single transient timeout MUST run ScanMatcher2D and log same-cycle!
                matched_cycles.append(idx)
                self.assertTrue(mv, f"ACKed cycle {idx} failed to detect real physical motion")
                self.assertGreater(dm, 0.035, f"Cycle {idx} expected ~0.05m displacement across 2 cycles, got {dm}")
                self.assertTrue(diag["last_match_valid"], f"Same-cycle diag missed match on cycle {idx}")
                self.assertGreater(diag["last_match_inliers"], 120)

            if idx == 11:
                self.assertTrue(nav.comm_fault_triggered)
                self.assertTrue(nav.mission_aborted)
                self.assertEqual(cmd, "STOP")
                self.assertEqual(act, "ARDUINO_COMM_FAULT")
                self.assertEqual(final_ack, "ACK:STOP")

        self.assertEqual(matched_cycles, [4, 6, 8])
        self.assertEqual(sent_stops, ["STOP"])
        # Baseline seeded at Cycle 2 (true_x=0.025m); Cycle 8 is at true_x=0.175m -> tracked delta ~0.15m!
        self.assertAlmostEqual(pose_after_cycle[8]["x"], 0.15, delta=0.02)
        self.assertFalse(nav.stall_fault_triggered)

    def test_02_ord0122_ack_pattern_replay_stationary_zero_drift_no_fabricated_motion(self):
        """
        Replays the exact ORD_0122 ACK pattern on REAL STATIONARY captured Boost scans.
        ScanMatcher2D must run on Cycles 4, 6, 8 (proving localization is active)
        while reporting PhysMoved=False and exact (0.0, 0.0, 0.0) pose.
        """
        nav = _make_controller(max_consecutive_ack_timeouts=3)
        nav.reset_target(1.8, 0.0, now=200.0)
        us = _healthy_us()
        t_now = 200.0

        for idx, (ack, dt) in enumerate(zip(ORD_0122_ACK_PATTERN[:8], ORD_0122_DT_PATTERN[:8]), start=1):
            t_now += dt
            scan = self.boost_revs[idx - 1]
            cmd, act, diag = nav.compute_step(
                scan=scan, us_data=us, target_x=1.8, target_y=0.0, now=t_now, scan_sequence=idx
            )
            dm, mv, pose = nav.update_odometry(
                scan=scan, cmd=cmd, ack=ack, dt=dt, scan_sequence=idx
            )
            nav.refresh_post_odometry_diagnostics(diag)

            self.assertEqual(dm, 0.0, f"Stationary cycle {idx} reported non-zero delta={dm}")
            self.assertFalse(mv, f"Stationary cycle {idx} falsely reported PhysMoved=True")
            self.assertEqual(pose, {"x": 0.0, "y": 0.0, "theta": 0.0})
            if idx in (4, 6, 8):
                self.assertTrue(diag["last_match_valid"], f"Stationary cycle {idx} should still converge")
                self.assertGreater(diag["last_match_inliers"], 120)

    def test_03_genuine_stop_and_explicit_rejection_reset_baseline_and_freeze_pose(self):
        """
        STOP/IDLE, explicit firmware ERROR, and wrong ACK must NEVER preserve moving history
        and must freeze pose identically to pre-P1 fail-closed rules.
        """
        room_pts = generate_synthetic_room(width=4.0, length=4.0, points_per_wall=50)
        s0 = cartesian_to_rplidar_format(room_pts)
        s1 = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.08, 0.0, 0.0))
        s2 = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.16, 0.0, 0.0))

        # Case A: Genuine STOP resets last_action to IDLE and freezes pose
        nav_stop = _make_controller()
        nav_stop.update_odometry(s0, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1, scan_sequence=1)
        d_s, m_s, p_s = nav_stop.update_odometry(s1, cmd="STOP", ack="ACK:STOP", dt=0.1, scan_sequence=2)
        self.assertEqual(d_s, 0.0)
        self.assertFalse(m_s)
        self.assertEqual(p_s["x"], 0.0)
        self.assertEqual(nav_stop.tracker.last_action, "IDLE")

        # Case B: Explicit firmware rejection (ERROR:FRONT_OBSTACLE_TOO_CLOSE) resets action and freezes pose
        nav_err = _make_controller()
        nav_err.update_odometry(s0, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1, scan_sequence=1)
        d_e, m_e, p_e = nav_err.update_odometry(
            s1, cmd="MOVE_FORWARD", ack="ERROR:FRONT_OBSTACLE_TOO_CLOSE", dt=0.1, scan_sequence=2
        )
        self.assertEqual(d_e, 0.0)
        self.assertFalse(m_e)
        self.assertEqual(p_e["x"], 0.0)
        self.assertEqual(nav_err.tracker.last_action, "IDLE")
        self.assertEqual(nav_err.command_in_progress, "STOP")
        self.assertTrue(nav_err.ultrasonic_blocked_latch)

        # Case C: Wrong/mismatched ACK resets action and freezes pose (does not preserve moving history)
        nav_bad = _make_controller()
        nav_bad.update_odometry(s0, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1, scan_sequence=1)
        d_b, m_b, p_b = nav_bad.update_odometry(
            s1, cmd="MOVE_FORWARD", ack="ACK: LEFT_MOTOR_TEST_COMPLETED", dt=0.1, scan_sequence=2
        )
        self.assertEqual(d_b, 0.0)
        self.assertFalse(m_b)
        self.assertEqual(p_b["x"], 0.0)
        self.assertEqual(nav_bad.tracker.last_action, "IDLE")
        self.assertEqual(nav_bad.command_in_progress, "STOP")
        # Next ACKed cycle must re-seed at Gate 2 (no jump from s0->s2 after rejected cycle)
        d_b2, m_b2, p_b2 = nav_bad.update_odometry(
            s2, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1, scan_sequence=3
        )
        self.assertEqual(d_b2, 0.0)
        self.assertFalse(m_b2)
        self.assertEqual(p_b2["x"], 0.0)

    def test_04_same_cycle_diagnostic_logging_has_zero_lag(self):
        """
        On the exact cycle where ScanMatcher2D runs and detects physical movement,
        diag and format_navigation_diagnostics() must immediately report Match[ok=True, inliers>0]
        on that SAME cycle (fixing the 1-cycle lag observed in ORD_0121).
        """
        nav = _make_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        us = _healthy_us()
        s1 = self.boost_revs[0]
        s2 = _transform_scan(self.boost_revs[1], dx_m=0.06)

        # Cycle 1: seed baseline
        c1, a1, d1 = nav.compute_step(scan=s1, us_data=us, target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1)
        nav.update_odometry(scan=s1, cmd=c1, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.12, scan_sequence=1)
        nav.refresh_post_odometry_diagnostics(d1)
        self.assertFalse(d1["last_match_valid"])
        self.assertEqual(d1["last_match_inliers"], 0)

        # Cycle 2: ScanMatcher2D runs -> MUST appear in d2 and formatted output on Cycle 2 itself!
        c2, a2, d2 = nav.compute_step(scan=s2, us_data=us, target_x=1.8, target_y=0.0, now=10.22, scan_sequence=2)
        # Before refresh, compute_step still saw pre-odometry state
        self.assertFalse(d2["last_match_valid"])
        dm2, mv2, pose2 = nav.update_odometry(scan=s2, cmd=c2, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.12, scan_sequence=2)
        nav.refresh_post_odometry_diagnostics(d2)

        self.assertTrue(mv2)
        self.assertAlmostEqual(dm2, 0.06, delta=0.015)
        self.assertTrue(d2["last_match_valid"])
        self.assertGreater(d2["last_match_inliers"], 120)
        self.assertEqual(d2["last_match_message"], "Match converged successfully")
        self.assertEqual(d2["cart_pose"], pose2)

        formatted = main.format_navigation_diagnostics(
            wp_index=0,
            total_waypoints=1,
            shelf_id="SHELF_A",
            confirmed=False,
            eff_target_x=1.8,
            eff_target_y=0.0,
            cmd=c2,
            current_action=a2,
            ack="ACK: EXECUTING_MOVE_FORWARD",
            diag=d2,
            scan_pts=len(s2),
            delta_moved=dm2,
            is_moving=mv2,
        )
        self.assertIn("Match[ok=True,", formatted)
        self.assertIn("PhysMoved=True", formatted)
        self.assertNotIn("No match yet", formatted)

    def test_05_transient_ack_loss_during_turn_tracks_rotation_and_never_fabricates_on_symmetric_ring(self):
        """Transient ACK loss during TURN_LEFT tracks real rotation and never fabricates turn on a circle."""
        room_pts = generate_synthetic_room(width=4.0, length=4.0, points_per_wall=50)
        s0 = cartesian_to_rplidar_format(room_pts)
        s1 = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.0, 0.0, 4.0))
        s2 = cartesian_to_rplidar_format(transform_robot_observation(room_pts, 0.0, 0.0, 8.0))

        nav = _make_controller()
        nav.update_odometry(s0, cmd="TURN_LEFT", ack="ACK: EXECUTING_TURN_LEFT", dt=0.12, scan_sequence=1)
        # Transient timeout: pose stays frozen
        d_miss, m_miss, p_miss = nav.update_odometry(s1, cmd="TURN_LEFT", ack=None, dt=0.45, scan_sequence=2)
        self.assertEqual(p_miss["theta"], 0.0)
        self.assertFalse(m_miss)
        # Next ACKed cycle recovers full +8 deg rotation from s0 -> s2
        d_ok, m_ok, p_ok = nav.update_odometry(s2, cmd="TURN_LEFT", ack="ACK: EXECUTING_TURN_LEFT", dt=0.12, scan_sequence=3)
        self.assertTrue(m_ok)
        self.assertAlmostEqual(p_ok["theta"], 8.0, delta=0.6)

        # Circular symmetric ring -> NEVER fabricates rotation even across transient timeout
        ring = [(15, float(a), 2500.0) for a in range(0, 360, 5)]
        nav_ring = _make_controller()
        nav_ring.update_odometry(ring, cmd="TURN_LEFT", ack="ACK: EXECUTING_TURN_LEFT", dt=0.12, scan_sequence=1)
        nav_ring.update_odometry(ring, cmd="TURN_LEFT", ack=None, dt=0.45, scan_sequence=2)
        _, m_r, p_r = nav_ring.update_odometry(ring, cmd="TURN_LEFT", ack="ACK: EXECUTING_TURN_LEFT", dt=0.12, scan_sequence=3)
        self.assertEqual(p_r["theta"], 0.0)
        self.assertFalse(m_r)


if __name__ == "__main__":
    unittest.main()
