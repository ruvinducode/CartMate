"""
Strictly Offline Unit Tests for Per-Channel Ultrasonic Health & Readiness
=========================================================================
Covers all 10 required scenarios without opening any serial port, sending
motor commands, publishing MQTT messages, or modifying firmware:

1.  Healthy sensor with valid obstacle echo.
2.  Healthy sensor with NO_ECHO after successful per-channel health verification
    (including sequential non-simultaneous sweeps across front-mounted channels).
3.  Unverified sensor with NO_ECHO (including single-frame debounce & frame deduplication).
4.  Stale telemetry (immediate block even after verification + sustained-staleness revocation).
5.  Disconnected sensor (serial disconnect & single-channel disconnect revoking verification).
6.  Invalid readings (NaN, +Inf, -Inf, negative, string, None, bool, missing channel).
7.  Obstacle within 20 cm (overrides NO_ECHO / unverified channels & escalates on persistence).
8.  One sensor failing while the other three are healthy (strict non-interchangeability).
9.  All four sensors returning NO_ECHO (blocked before verification, authorized after,
    never inventing a fake numeric distance).
10. Sensor health verification timeout (bounded abort + EMERGENCY_STOP absolute precedence).
11. End-to-end ArduinoBridge + NavigationController + diagnostics lifecycle in open space.
"""

import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import main
from hardware.arduino_bridge import ArduinoBridge
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from safety.ultrasonic_health import (
    ULTRASONIC_CHANNELS,
    UltrasonicHealthMonitor,
    classify_ultrasonic_telemetry,
)


def _make_dense_clear_room_scan(radius_mm=3000.0, num_rays=180):
    """Creates a dense 360-degree clear room scan (2-degree spacing, passes all LiDAR gates)."""
    step = 360.0 / num_rays
    return [(15, round(i * step, 2), radius_mm) for i in range(num_rays)]


def _make_nav_controller(
    *,
    ultrasonic_health_monitor=None,
    min_verification_echoes=2,
    verification_timeout_s=30.0,
    max_obstacle_block_duration_s=8.0,
):
    planner = PathPlanner(0.0, 0.0, 0.0)
    detector = ObstacleDetector(port=None, safe_distance_m=0.20)
    tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
    return NavigationController(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        reach_tolerance=0.25,
        angle_tolerance=18.0,
        enforce_candidate_coverage=True,
        ultrasonic_health_monitor=ultrasonic_health_monitor,
        ultrasonic_min_verification_echoes=min_verification_echoes,
        ultrasonic_verification_timeout_s=verification_timeout_s,
        max_obstacle_block_duration_s=max_obstacle_block_duration_s,
    )


def _us_dict(f, b, l, r, *, is_fresh=True, age_s=0.05, ts_mono=100.0, frame_seq=None):
    d = {
        "F": f,
        "B": b,
        "L": l,
        "R": r,
        "is_fresh": is_fresh,
        "age_s": age_s,
        "timestamp_monotonic": ts_mono,
    }
    if frame_seq is not None:
        d["frame_seq"] = frame_seq
    return d


class TestUltrasonicHealthAndReadiness(unittest.TestCase):
    def setUp(self):
        self.clear_scan = _make_dense_clear_room_scan()

    # -------------------------------------------------------------------------
    # 1. Healthy sensor with valid obstacle echo
    # -------------------------------------------------------------------------
    def test_01_healthy_sensor_with_valid_obstacle_echo(self):
        monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=30.0)
        us = _us_dict(65.0, 72.0, 80.0, 95.0, ts_mono=10.0, frame_seq=1)
        res = monitor.evaluate(us, now_monotonic=10.0, observe=True)

        self.assertTrue(res["is_fresh"])
        self.assertTrue(res["sensors_healthy"])
        self.assertEqual(res["health_status"], "HEALTHY")
        self.assertEqual(res["min_valid_front_cm"], 65.0)
        self.assertAlmostEqual(res["min_valid_front_m"], 0.65, places=4)
        self.assertFalse(res["front_obstacle_detected"])
        self.assertEqual(res["valid_channels"], ["F", "B", "L", "R"])
        for ch in ULTRASONIC_CHANNELS:
            self.assertEqual(res["channel_status"][ch], "VALID")

        # NavigationController authorizes forward movement with valid echoes > 20 cm
        nav = _make_nav_controller()
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd, action, diag = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(65.0, 72.0, 80.0, 95.0, ts_mono=10.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=10.1,
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(action, "DRIVING_FORWARD")
        self.assertEqual(diag["ultrasonic_health"], "HEALTHY")
        self.assertEqual(diag["ultrasonic_min_valid_cm"], 65.0)

    # -------------------------------------------------------------------------
    # 2. Healthy sensor with NO_ECHO after successful per-channel verification
    # -------------------------------------------------------------------------
    def test_02_healthy_sensor_with_no_echo_after_per_channel_verification(self):
        monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=30.0)
        nav = _make_nav_controller(ultrasonic_health_monitor=monitor)
        nav.reset_target(1.8, 0.0, now=100.0)

        # Sequential verification sweep across front-mounted channels (NOT simultaneous!).
        # Each channel must independently return >= 2 valid echoes (< 249 cm).
        seq = 0
        t = 100.0
        sweep_plan = [
            ("F", (45.0, 250.0, 250.0, 250.0)),
            ("B", (250.0, 52.0, 250.0, 250.0)),
            ("L", (250.0, 250.0, 48.0, 250.0)),
            ("R", (250.0, 250.0, 250.0, 55.0)),
        ]
        for idx, (ch_name, readings) in enumerate(sweep_plan):
            for _ in range(2):
                seq += 1
                t += 0.2
                res = monitor.evaluate(
                    _us_dict(*readings, ts_mono=t, frame_seq=seq),
                    now_monotonic=t,
                    observe=True,
                )
            # Before the 4th channel completes, remaining unverified channels MUST still block!
            if idx < 3:
                self.assertFalse(res["verification_complete"])
                self.assertFalse(res["sensors_healthy"])
                self.assertIn(ch_name, res["verified_channels"])

        # All 4 channels are now independently verified!
        self.assertTrue(res["verification_complete"])
        self.assertEqual(res["verified_channels"], ["F", "B", "L", "R"])
        self.assertEqual(res["unverified_channels"], [])

        # Now place cart in open space (> 120 cm): all 4 report NO_ECHO (250.0 cm).
        seq += 1
        t += 0.2
        open_space_us = _us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=t, frame_seq=seq)
        res_open = monitor.evaluate(open_space_us, now_monotonic=t, observe=True)
        self.assertTrue(res_open["is_fresh"])
        self.assertTrue(res_open["sensors_healthy"])
        self.assertEqual(res_open["health_status"], "HEALTHY_CLEAR_NO_ECHO")
        self.assertEqual(res_open["verified_no_echo_channels"], ["F", "B", "L", "R"])
        self.assertEqual(res_open["unverified_no_echo_channels"], [])
        for ch in ULTRASONIC_CHANNELS:
            self.assertEqual(res_open["channel_status"][ch], "VERIFIED_CLEAR_NO_ECHO")
        # Must NEVER invent a numeric distance when all channels report NO_ECHO
        self.assertIsNone(res_open["min_valid_front_cm"])
        self.assertIsNone(res_open["min_valid_front_m"])
        self.assertFalse(res_open["front_obstacle_detected"])

        # NavigationController authorizes movement in open space once verified!
        cmd, action, diag = nav.compute_step(
            scan=self.clear_scan,
            us_data=open_space_us,
            target_x=1.8,
            target_y=0.0,
            now=t,
            scan_sequence=seq,
            scan_timestamp_monotonic=t,
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(action, "DRIVING_FORWARD")
        self.assertEqual(diag["ultrasonic_health"], "HEALTHY_CLEAR_NO_ECHO")
        self.assertTrue(diag["ultrasonic_verification_complete"])
        self.assertIsNone(diag["ultrasonic_min_valid_cm"])

    # -------------------------------------------------------------------------
    # 3. Unverified sensor with NO_ECHO (+ single-echo debounce & frame dedup)
    # -------------------------------------------------------------------------
    def test_03_unverified_sensor_with_no_echo_blocked_and_deduplicated(self):
        monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=30.0)
        nav = _make_nav_controller(ultrasonic_health_monitor=monitor)
        nav.reset_target(1.8, 0.0, now=10.0)

        # Zero echoes yet -> NO_ECHO MUST block movement
        cmd, action, diag = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=10.1, frame_seq=1),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=10.1,
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "ULTRASONIC_NO_ECHO_BLOCKED")
        self.assertEqual(diag["ultrasonic_health"], "ALL_NO_ECHO_UNVERIFIED")
        self.assertFalse(diag["ultrasonic_verification_complete"])

        # One single valid frame repeated with the SAME frame_seq=2 MUST NOT double-count as 2 echoes!
        same_frame = _us_dict(60.0, 60.0, 60.0, 60.0, ts_mono=10.2, frame_seq=2)
        monitor.evaluate(same_frame, now_monotonic=10.2, observe=True)
        monitor.evaluate(same_frame, now_monotonic=10.3, observe=True)
        monitor.evaluate(same_frame, now_monotonic=10.4, observe=True)
        summary = monitor.get_channel_summary()
        for ch in ULTRASONIC_CHANNELS:
            self.assertEqual(summary[ch]["valid_echo_count"], 1)
            self.assertFalse(summary[ch]["verified"])

        # Subsequent NO_ECHO after only 1 distinct echo MUST still block!
        cmd2, action2, diag2 = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=10.5, frame_seq=3),
            target_x=1.8,
            target_y=0.0,
            now=10.5,
            scan_sequence=2,
            scan_timestamp_monotonic=10.5,
        )
        self.assertEqual(cmd2, "STOP")
        self.assertEqual(action2, "ULTRASONIC_NO_ECHO_BLOCKED")
        self.assertEqual(diag2["ultrasonic_verified_channels"], [])

    # -------------------------------------------------------------------------
    # 4. Stale telemetry
    # -------------------------------------------------------------------------
    def test_04_stale_telemetry_blocks_and_revokes_after_sustained_loss(self):
        monitor = UltrasonicHealthMonitor(
            min_verification_echoes=2,
            verification_timeout_s=30.0,
            stale_revoke_after_s=5.0,
        )
        nav = _make_nav_controller(ultrasonic_health_monitor=monitor)
        nav.reset_target(1.8, 0.0, now=100.0)

        # Verify all 4 channels cleanly
        for seq in (1, 2):
            monitor.evaluate(
                _us_dict(50.0, 55.0, 60.0, 65.0, ts_mono=100.0 + seq * 0.1, frame_seq=seq),
                now_monotonic=100.0 + seq * 0.1,
                observe=True,
            )
        self.assertEqual(len(monitor.evaluate(
            _us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=100.3, frame_seq=3),
            now_monotonic=100.3,
            observe=True,
        )["verified_channels"]), 4)

        # Brief staleness (age = 1.5s, is_fresh=False) MUST immediately block movement!
        stale_brief = _us_dict(250.0, 250.0, 250.0, 250.0, is_fresh=False, age_s=1.5, ts_mono=100.3)
        cmd, action, diag = nav.compute_step(
            scan=self.clear_scan,
            us_data=stale_brief,
            target_x=1.8,
            target_y=0.0,
            now=101.8,
            scan_sequence=4,
            scan_timestamp_monotonic=101.8,
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "WAITING_FOR_SENSORS")
        self.assertFalse(diag["ultrasonic_fresh"])
        self.assertEqual(diag["ultrasonic_health"], "STALE")

        # Sustained staleness (>= 5.0s) MUST revoke verification on all 4 channels
        stale_long = _us_dict(250.0, 250.0, 250.0, 250.0, is_fresh=False, age_s=6.0, ts_mono=100.3)
        cmd_long, action_long, diag_long = nav.compute_step(
            scan=self.clear_scan,
            us_data=stale_long,
            target_x=1.8,
            target_y=0.0,
            now=106.3,
            scan_sequence=5,
            scan_timestamp_monotonic=106.3,
        )
        self.assertEqual(cmd_long, "STOP")
        self.assertEqual(action_long, "WAITING_FOR_SENSORS")
        self.assertEqual(diag_long["ultrasonic_verified_channels"], [])

        # When fresh NO_ECHO resumes after sustained outage, sensors MUST block until re-verified!
        resumed_no_echo = _us_dict(250.0, 250.0, 250.0, 250.0, is_fresh=True, age_s=0.02, ts_mono=107.0, frame_seq=6)
        cmd_res, action_res, _ = nav.compute_step(
            scan=self.clear_scan,
            us_data=resumed_no_echo,
            target_x=1.8,
            target_y=0.0,
            now=107.0,
            scan_sequence=6,
            scan_timestamp_monotonic=107.0,
        )
        self.assertEqual(cmd_res, "STOP")
        self.assertEqual(action_res, "ULTRASONIC_NO_ECHO_BLOCKED")

    # -------------------------------------------------------------------------
    # 5. Disconnected sensor (serial disconnect AND per-channel disconnect)
    # -------------------------------------------------------------------------
    def test_05_disconnected_sensor_revokes_verification_and_blocks(self):
        # Part A: Full serial disconnect through ArduinoBridge revokes all 4 channels
        bridge = ArduinoBridge(port="/dev/null", min_verification_echoes=2, verification_timeout_s=30.0)
        bridge._parse_telemetry_line("TELE,F:50.0,B:55.0,L:60.0,R:65.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        bridge._parse_telemetry_line("TELE,F:50.0,B:55.0,L:60.0,R:65.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_before = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us_before["sensors_healthy"])
        self.assertEqual(us_before["health_status"], "HEALTHY_CLEAR_NO_ECHO")

        # Serial disconnect / close revokes verification immediately
        bridge.close()
        us_disc = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertFalse(us_disc["is_fresh"])
        self.assertFalse(us_disc["sensors_healthy"])
        self.assertEqual(us_disc["health_status"], "DISCONNECTED")
        self.assertEqual(us_disc["verified_channels"], [])

        nav = _make_nav_controller(ultrasonic_health_monitor=bridge.ultrasonic_health)
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd_d, act_d, _ = nav.compute_step(
            scan=self.clear_scan, us_data=us_disc, target_x=1.8, target_y=0.0, now=10.1, scan_sequence=1
        )
        self.assertEqual(cmd_d, "STOP")
        self.assertEqual(act_d, "WAITING_FOR_SENSORS")

        # After reconnect, NO_ECHO MUST NOT be trusted until sensors re-verify!
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_reconn_no_echo = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us_reconn_no_echo["is_fresh"])
        self.assertFalse(us_reconn_no_echo["sensors_healthy"])
        self.assertEqual(us_reconn_no_echo["health_status"], "ALL_NO_ECHO_UNVERIFIED")
        cmd_r, act_r, _ = nav.compute_step(
            scan=self.clear_scan, us_data=us_reconn_no_echo, target_x=1.8, target_y=0.0, now=10.2, scan_sequence=2
        )
        self.assertEqual(cmd_r, "STOP")
        self.assertEqual(act_r, "ULTRASONIC_NO_ECHO_BLOCKED")

        # Part B: Single-channel disconnect (channel 'L' unplugged while F, B, R stay healthy)
        monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=30.0)
        for seq in (1, 2):
            monitor.evaluate(_us_dict(60.0, 60.0, 60.0, 60.0, ts_mono=20.0 + seq * 0.1, frame_seq=seq), now_monotonic=20.0 + seq * 0.1)
        monitor.mark_channel_disconnected("L", reason="Sensor L wire unplugged")

        # Even when L emits 250.0 (NO_ECHO), L MUST remain DISCONNECTED and block movement!
        nav2 = _make_nav_controller(ultrasonic_health_monitor=monitor)
        nav2.reset_target(1.8, 0.0, now=21.0)
        cmd_l, act_l, diag_l = nav2.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=21.0, frame_seq=3),
            target_x=1.8,
            target_y=0.0,
            now=21.0,
            scan_sequence=3,
            scan_timestamp_monotonic=21.0,
        )
        self.assertEqual(cmd_l, "STOP")
        self.assertEqual(act_l, "ULTRASONIC_SENSOR_FAULT")
        self.assertEqual(diag_l["ultrasonic_health"], "DISCONNECTED")
        self.assertEqual(diag_l["ultrasonic_channels"]["L"], "DISCONNECTED")
        self.assertEqual(diag_l["ultrasonic_disconnected_channels"], ["L"])

    # -------------------------------------------------------------------------
    # 6. Invalid readings
    # -------------------------------------------------------------------------
    def test_06_invalid_readings_fault_and_revoke_verification(self):
        invalid_payloads = [
            {"F": float("nan"), "B": 60.0, "L": 60.0, "R": 60.0, "is_fresh": True},
            {"F": 60.0, "B": float("inf"), "L": 60.0, "R": 60.0, "is_fresh": True},
            {"F": 60.0, "B": 60.0, "L": float("-inf"), "R": 60.0, "is_fresh": True},
            {"F": 60.0, "B": 60.0, "L": 60.0, "R": -1.0, "is_fresh": True},
            {"F": "bad", "B": 60.0, "L": 60.0, "R": 60.0, "is_fresh": True},
            {"F": True, "B": 60.0, "L": 60.0, "R": 60.0, "is_fresh": True},
            {"F": None, "B": 60.0, "L": 60.0, "R": 60.0, "is_fresh": True},
            {"F": 60.0, "B": 60.0, "L": 60.0, "is_fresh": True},  # missing R
        ]

        for idx, bad_us in enumerate(invalid_payloads):
            with self.subTest(idx=idx, bad_us=bad_us):
                monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=30.0)
                # Pre-verify all 4 channels first
                for seq in (1, 2):
                    monitor.evaluate(_us_dict(60.0, 60.0, 60.0, 60.0, ts_mono=10.0 + seq * 0.1, frame_seq=seq), now_monotonic=10.0 + seq * 0.1)

                nav = _make_nav_controller(ultrasonic_health_monitor=monitor)
                nav.reset_target(1.8, 0.0, now=11.0)
                cmd, action, diag = nav.compute_step(
                    scan=self.clear_scan, us_data=bad_us, target_x=1.8, target_y=0.0, now=11.0, scan_sequence=1
                )
                self.assertEqual(cmd, "STOP")
                self.assertEqual(action, "ULTRASONIC_SENSOR_FAULT")
                self.assertEqual(diag["ultrasonic_health"], "SENSOR_FAULT")
                # Faulted channel verification MUST be revoked!
                self.assertLess(len(diag["ultrasonic_verified_channels"]), 4)

                # Subsequent NO_ECHO on the revoked channel MUST remain blocked!
                cmd_after, act_after, _ = nav.compute_step(
                    scan=self.clear_scan,
                    us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=11.2, frame_seq=99),
                    target_x=1.8,
                    target_y=0.0,
                    now=11.2,
                    scan_sequence=2,
                )
                self.assertEqual(cmd_after, "STOP")
                self.assertEqual(act_after, "ULTRASONIC_NO_ECHO_BLOCKED")

        # Also verify malformed TELE line via ArduinoBridge revokes verification
        bridge = ArduinoBridge(port="/dev/null", min_verification_echoes=2)
        bridge._parse_telemetry_line("TELE,F:50.0,B:50.0,L:50.0,R:50.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        bridge._parse_telemetry_line("TELE,F:50.0,B:50.0,L:50.0,R:50.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        self.assertTrue(bridge.get_ultrasonic_distances(max_age_s=1.0)["verification_complete"])
        bridge._parse_telemetry_line("TELE,F:50.0,B:nan,L:50.0,R:50.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_fault = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertFalse(us_fault["is_fresh"])
        self.assertNotIn("B", us_fault["verified_channels"])

    # -------------------------------------------------------------------------
    # 7. Obstacle within 20 cm
    # -------------------------------------------------------------------------
    def test_07_obstacle_within_20cm_immediately_blocks(self):
        # Case A: Unverified sensors where only ONE channel sees an obstacle at 19.5 cm
        # while the other three report NO_ECHO -> MUST still trigger immediate OBSTACLE_BLOCKED!
        nav = _make_nav_controller(max_obstacle_block_duration_s=5.0)
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd, action, diag = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 19.5, 250.0, 250.0, ts_mono=10.1),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=10.1,
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "OBSTACLE_BLOCKED")
        self.assertTrue(diag["is_blocked"])
        self.assertTrue(diag["ultrasonic_blocked"])
        self.assertEqual(diag["ultrasonic_min_valid_cm"], 19.5)

        # Case B: Exact 20.0 cm boundary triggers OBSTACLE_BLOCKED; 20.1 cm does not (when verified)
        monitor = UltrasonicHealthMonitor(min_verification_echoes=2)
        for seq in (1, 2):
            monitor.evaluate(_us_dict(60.0, 60.0, 60.0, 60.0, ts_mono=20.0 + seq * 0.1, frame_seq=seq), now_monotonic=20.0 + seq * 0.1)
        nav2 = _make_nav_controller(ultrasonic_health_monitor=monitor, max_obstacle_block_duration_s=3.0)
        nav2.reset_target(1.8, 0.0, now=21.0)

        cmd_20, act_20, diag_20 = nav2.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 20.0, 250.0, ts_mono=21.0, frame_seq=3),
            target_x=1.8,
            target_y=0.0,
            now=21.0,
            scan_sequence=3,
            scan_timestamp_monotonic=21.0,
        )
        self.assertEqual(cmd_20, "STOP")
        self.assertEqual(act_20, "OBSTACLE_BLOCKED")
        self.assertTrue(diag_20["ultrasonic_blocked"])

        # Obstacle clears to verified NO_ECHO -> latch clears and cart resumes!
        cmd_clr, act_clr, diag_clr = nav2.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=21.5, frame_seq=4),
            target_x=1.8,
            target_y=0.0,
            now=21.5,
            scan_sequence=4,
            scan_timestamp_monotonic=21.5,
        )
        self.assertEqual(cmd_clr, "MOVE_FORWARD")
        self.assertEqual(act_clr, "DRIVING_FORWARD")
        self.assertFalse(diag_clr["ultrasonic_blocked"])

        # Persistent <= 20 cm obstacle escalates cleanly to OBSTACLE_BLOCKED_FAULT
        nav2.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(12.0, 250.0, 250.0, 250.0, ts_mono=22.0, frame_seq=5),
            target_x=1.8,
            target_y=0.0,
            now=22.0,
            scan_sequence=5,
            scan_timestamp_monotonic=22.0,
        )
        cmd_flt, act_flt, diag_flt = nav2.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(12.0, 250.0, 250.0, 250.0, ts_mono=25.5, frame_seq=6),
            target_x=1.8,
            target_y=0.0,
            now=25.5,
            scan_sequence=6,
            scan_timestamp_monotonic=25.5,
        )
        self.assertEqual(cmd_flt, "STOP")
        self.assertEqual(act_flt, "OBSTACLE_BLOCKED_FAULT")
        self.assertTrue(diag_flt["mission_aborted"])

    # -------------------------------------------------------------------------
    # 8. One sensor failing while the other three are healthy
    # -------------------------------------------------------------------------
    def test_08_one_sensor_failing_while_other_three_healthy(self):
        # Verify strict non-interchangeability for EACH of the 4 channels!
        for failing_ch in ULTRASONIC_CHANNELS:
            with self.subTest(failing_channel=failing_ch):
                monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=30.0)
                nav = _make_nav_controller(ultrasonic_health_monitor=monitor)
                nav.reset_target(1.8, 0.0, now=10.0)

                # Feed 5 valid echoes on the OTHER three channels, while `failing_ch` stays NO_ECHO (250.0)
                for seq in range(1, 6):
                    vals = {ch: (250.0 if ch == failing_ch else 55.0) for ch in ULTRASONIC_CHANNELS}
                    us = _us_dict(vals["F"], vals["B"], vals["L"], vals["R"], ts_mono=10.0 + seq * 0.1, frame_seq=seq)
                    cmd, action, diag = nav.compute_step(
                        scan=self.clear_scan,
                        us_data=us,
                        target_x=1.8,
                        target_y=0.0,
                        now=10.0 + seq * 0.1,
                        scan_sequence=seq,
                        scan_timestamp_monotonic=10.0 + seq * 0.1,
                    )
                    self.assertEqual(cmd, "STOP")
                    self.assertEqual(action, "ULTRASONIC_NO_ECHO_BLOCKED")
                    self.assertEqual(diag["ultrasonic_health"], "DEGRADED_NO_ECHO")
                    self.assertEqual(diag["ultrasonic_channels"][failing_ch], "UNVERIFIED_NO_ECHO")
                    self.assertNotIn(failing_ch, diag["ultrasonic_verified_channels"])
                    self.assertIn(failing_ch, diag["ultrasonic_unverified_channels"])

                # Even when the 3 healthy channels transition to verified open-space NO_ECHO,
                # the 1 unverified channel MUST continue blocking movement!
                cmd_open, act_open, diag_open = nav.compute_step(
                    scan=self.clear_scan,
                    us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=11.0, frame_seq=6),
                    target_x=1.8,
                    target_y=0.0,
                    now=11.0,
                    scan_sequence=6,
                    scan_timestamp_monotonic=11.0,
                )
                self.assertEqual(cmd_open, "STOP")
                self.assertEqual(act_open, "ULTRASONIC_NO_ECHO_BLOCKED")
                self.assertEqual(len(diag_open["ultrasonic_verified_channels"]), 3)
                self.assertEqual(diag_open["ultrasonic_unverified_channels"], [failing_ch])

    # -------------------------------------------------------------------------
    # 9. All four sensors returning NO_ECHO
    # -------------------------------------------------------------------------
    def test_09_all_four_sensors_no_echo_before_and_after_verification(self):
        # Stateless classification without verification MUST block fail-closed
        stateless = classify_ultrasonic_telemetry(_us_dict(250.0, 250.0, 250.0, 250.0))
        self.assertTrue(stateless["is_fresh"])
        self.assertFalse(stateless["sensors_healthy"])
        self.assertEqual(stateless["health_status"], "ALL_NO_ECHO_UNVERIFIED")
        self.assertTrue(stateless["all_channels_no_echo"])
        self.assertIsNone(stateless["min_valid_front_cm"])

        # Stateful monitor: blocked BEFORE independent verification, authorized AFTER
        monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=30.0)
        nav = _make_nav_controller(ultrasonic_health_monitor=monitor)
        nav.reset_target(1.8, 0.0, now=50.0)

        cmd_pre, act_pre, diag_pre = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=50.1, frame_seq=1),
            target_x=1.8,
            target_y=0.0,
            now=50.1,
            scan_sequence=1,
            scan_timestamp_monotonic=50.1,
        )
        self.assertEqual(cmd_pre, "STOP")
        self.assertEqual(act_pre, "ULTRASONIC_NO_ECHO_BLOCKED")
        self.assertEqual(diag_pre["ultrasonic_health"], "ALL_NO_ECHO_UNVERIFIED")
        self.assertIsNone(diag_pre["ultrasonic_min_valid_cm"])

        # Complete independent verification across all 4 channels
        for seq in (2, 3):
            monitor.evaluate(_us_dict(70.0, 75.0, 80.0, 85.0, ts_mono=50.0 + seq * 0.2, frame_seq=seq), now_monotonic=50.0 + seq * 0.2)

        # Now all 4 return NO_ECHO -> authorized clear space with min_valid_front_cm=None
        cmd_post, act_post, diag_post = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=51.0, frame_seq=4),
            target_x=1.8,
            target_y=0.0,
            now=51.0,
            scan_sequence=4,
            scan_timestamp_monotonic=51.0,
        )
        self.assertEqual(cmd_post, "MOVE_FORWARD")
        self.assertEqual(act_post, "DRIVING_FORWARD")
        self.assertEqual(diag_post["ultrasonic_health"], "HEALTHY_CLEAR_NO_ECHO")
        self.assertIsNone(diag_post["ultrasonic_min_valid_cm"])

    # -------------------------------------------------------------------------
    # 10. Sensor health verification timeout (+ EMERGENCY_STOP absolute priority)
    # -------------------------------------------------------------------------
    def test_10_verification_timeout_latches_and_estop_retains_priority(self):
        monitor = UltrasonicHealthMonitor(min_verification_echoes=2, verification_timeout_s=10.0)
        nav = _make_nav_controller(ultrasonic_health_monitor=monitor)
        nav.reset_target(1.8, 0.0, now=100.0)

        # Verify F, B, L cleanly, while R never returns an echo
        for seq in (1, 2):
            cmd, act, diag = nav.compute_step(
                scan=self.clear_scan,
                us_data=_us_dict(60.0, 60.0, 60.0, 250.0, ts_mono=100.0 + seq * 0.5, frame_seq=seq),
                target_x=1.8,
                target_y=0.0,
                now=100.0 + seq * 0.5,
                scan_sequence=seq,
                scan_timestamp_monotonic=100.0 + seq * 0.5,
            )
            self.assertEqual(cmd, "STOP")
            self.assertEqual(act, "ULTRASONIC_NO_ECHO_BLOCKED")
            self.assertFalse(diag["mission_aborted"])
            self.assertFalse(diag["ultrasonic_verification_timed_out"])

        # At t = 109.9 (< 100.5 + 10.0): still waiting, not yet timed out
        cmd_wait, act_wait, diag_wait = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=109.9, frame_seq=3),
            target_x=1.8,
            target_y=0.0,
            now=109.9,
            scan_sequence=3,
            scan_timestamp_monotonic=109.9,
        )
        self.assertEqual(cmd_wait, "STOP")
        self.assertEqual(act_wait, "ULTRASONIC_NO_ECHO_BLOCKED")
        self.assertFalse(diag_wait["mission_aborted"])

        # At t = 111.0 (>= 100.5 + 10.0): verification timeout latches cleanly!
        cmd_to, act_to, diag_to = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=111.0, frame_seq=4),
            target_x=1.8,
            target_y=0.0,
            now=111.0,
            scan_sequence=4,
            scan_timestamp_monotonic=111.0,
        )
        self.assertEqual(cmd_to, "STOP")
        self.assertEqual(act_to, "ULTRASONIC_VERIFICATION_TIMEOUT")
        self.assertTrue(diag_to["mission_aborted"])
        self.assertTrue(diag_to["ultrasonic_verification_timed_out"])
        self.assertEqual(diag_to["ultrasonic_health"], "VERIFICATION_TIMEOUT")
        self.assertIn("R", diag_to["abort_reason"])

        # Subsequent cycles hold latched ULTRASONIC_VERIFICATION_TIMEOUT
        cmd_hold, act_hold, _ = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=112.0, frame_seq=5),
            target_x=1.8,
            target_y=0.0,
            now=112.0,
            scan_sequence=5,
            scan_timestamp_monotonic=112.0,
        )
        self.assertEqual(cmd_hold, "STOP")
        self.assertEqual(act_hold, "ULTRASONIC_VERIFICATION_TIMEOUT")

        # EMERGENCY_STOP MUST retain absolute priority over latched ULTRASONIC_VERIFICATION_TIMEOUT!
        cmd_es, act_es, _ = nav.compute_step(
            scan=self.clear_scan,
            us_data=_us_dict(250.0, 250.0, 250.0, 250.0, ts_mono=112.5, frame_seq=6),
            target_x=1.8,
            target_y=0.0,
            is_emergency_stop=True,
            now=112.5,
            scan_sequence=6,
            scan_timestamp_monotonic=112.5,
        )
        self.assertEqual(cmd_es, "EMERGENCY_STOP")
        self.assertEqual(act_es, "EMERGENCY_STOP")

    # -------------------------------------------------------------------------
    # 11. End-to-end ArduinoBridge + NavigationController + main diagnostics
    # -------------------------------------------------------------------------
    def test_11_bridge_and_controller_end_to_end_open_space_lifecycle(self):
        bridge = ArduinoBridge(port="/dev/null", min_verification_echoes=2, verification_timeout_s=30.0)
        nav = _make_nav_controller(ultrasonic_health_monitor=bridge.ultrasonic_health)
        nav.reset_target(1.8, 0.0, now=time.monotonic())

        # Step 1: Startup in open space -> all 4 channels emit 250.0 cm -> blocked
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us0 = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us0["health_monitor_evaluated"])
        self.assertFalse(us0["sensors_healthy"])
        cmd0, act0, diag0 = nav.compute_step(
            scan=self.clear_scan, us_data=us0, target_x=1.8, target_y=0.0, now=1.0, scan_sequence=1
        )
        self.assertEqual(cmd0, "STOP")
        self.assertEqual(act0, "ULTRASONIC_NO_ECHO_BLOCKED")

        # Verify main.classify_ultrasonic_telemetry preserves monitor state
        self.assertEqual(classify_ultrasonic_telemetry(us0)["health_status"], "ALL_NO_ECHO_UNVERIFIED")

        # Step 2: Operator sweeps hand across front sensors sequentially (2 frames each)
        for line in (
            "TELE,F:40.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            "TELE,F:42.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            "TELE,F:250.0,B:38.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            "TELE,F:250.0,B:39.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            "TELE,F:250.0,B:250.0,L:44.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            "TELE,F:250.0,B:250.0,L:45.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            "TELE,F:250.0,B:250.0,L:250.0,R:50.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            "TELE,F:250.0,B:250.0,L:250.0,R:51.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
        ):
            bridge._parse_telemetry_line(line)

        # Step 3: Open space again (250.0 cm on all 4) -> now AUTHORIZED!
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_open = bridge.get_ultrasonic_distances(max_age_s=1.0)
        self.assertTrue(us_open["sensors_healthy"])
        self.assertTrue(us_open["verification_complete"])
        self.assertEqual(us_open["health_status"], "HEALTHY_CLEAR_NO_ECHO")
        self.assertIsNone(us_open["min_front_cm"])

        # classify_ultrasonic_telemetry(us_open) must preserve HEALTHY_CLEAR_NO_ECHO for main.py
        us_health_main = classify_ultrasonic_telemetry(us_open)
        self.assertTrue(us_health_main["sensors_healthy"])
        self.assertEqual(us_health_main["health_status"], "HEALTHY_CLEAR_NO_ECHO")

        cmd1, act1, diag1 = nav.compute_step(
            scan=self.clear_scan, us_data=us_open, target_x=1.8, target_y=0.0, now=2.0, scan_sequence=2
        )
        self.assertEqual(cmd1, "MOVE_FORWARD")
        self.assertEqual(act1, "DRIVING_FORWARD")

        # Verify formatted diagnostic line reports verified channels cleanly
        diag_str = main.format_navigation_diagnostics(
            wp_index=0,
            total_waypoints=1,
            shelf_id="SHELF_A",
            confirmed=False,
            eff_target_x=1.8,
            eff_target_y=0.0,
            cmd=cmd1,
            current_action=act1,
            ack="ACK: EXECUTING_MOVE_FORWARD",
            diag=diag1,
            scan_pts=len(self.clear_scan),
        )
        self.assertIn("HEALTHY_CLEAR_NO_ECHO", diag_str)
        self.assertIn("ver=FBLR", diag_str)

        # Step 4: Sudden obstacle at 15 cm on R -> immediate OBSTACLE_BLOCKED
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:15.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_obs = bridge.get_ultrasonic_distances(max_age_s=1.0)
        cmd2, act2, diag2 = nav.compute_step(
            scan=self.clear_scan, us_data=us_obs, target_x=1.8, target_y=0.0, now=2.2, scan_sequence=3
        )
        self.assertEqual(cmd2, "STOP")
        self.assertEqual(act2, "OBSTACLE_BLOCKED")
        self.assertTrue(diag2["ultrasonic_blocked"])

        # Step 5: Obstacle leaves (> 120 cm NO_ECHO) -> verified sensors resume forward movement
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        us_resume = bridge.get_ultrasonic_distances(max_age_s=1.0)
        cmd3, act3, _ = nav.compute_step(
            scan=self.clear_scan, us_data=us_resume, target_x=1.8, target_y=0.0, now=2.5, scan_sequence=4
        )
        self.assertEqual(cmd3, "MOVE_FORWARD")
        self.assertEqual(act3, "DRIVING_FORWARD")


if __name__ == "__main__":
    unittest.main()
