#!/usr/bin/env python3
"""
Stage 1 (P0) Offline Verification Tests — Arduino Serial Hardening & ACK Comm Fault
===================================================================================
Strictly offline unit tests (zero hardware, zero /dev/ttyACM0 or /dev/ttyUSB0 access):
1. Exclusive serial-port ownership (exclusive=True kwarg, POSIX flock contention
   rejection, TIOCEXCL enforcement, fail-closed connect() behavior).
2. Hardened serial framing & recovery without silently dropping valid ACKs
   (concatenated TELE+ACK, truncated TELE+ACK, garbage+ACK, ACK+TELE, chunked
   byte-stream reads across timeouts, dropped trailing newline flush, stale
   mismatched ACK filtering, read_timeout_s < send_command timeout).
3. Bounded consecutive ACK-timeout handling that immediately sends STOP and
   enters explicit ARDUINO_COMM_FAULT (while preserving EMERGENCY_STOP precedence
   and reset_target recovery).
"""

import fcntl
import os
import pty
import queue
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import main
from hardware.arduino_bridge import (
    ArduinoBridge,
    DEFAULT_SERIAL_READ_TIMEOUT_S,
    is_response_compatible_with_command,
    split_arduino_frames,
)
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from tests.test_basic_autonomous_navigation import make_room_scan


class _ChunkedByteSerial:
    """Strictly offline in-memory byte-stream serial fake for reader-loop tests."""

    def __init__(self, on_write=None, read_timeout_s: float = 0.05):
        self.is_open = True
        self._rx = queue.Queue()
        self._buf = bytearray()
        self._on_write = on_write
        self._read_timeout_s = read_timeout_s
        self.written = []

    def feed(self, payload: bytes):
        self._rx.put(payload)

    @property
    def in_waiting(self) -> int:
        while not self._rx.empty():
            try:
                self._buf.extend(self._rx.get_nowait())
            except queue.Empty:
                break
        return len(self._buf)

    def read(self, size: int = 1) -> bytes:
        if not self._buf:
            try:
                self._buf.extend(self._rx.get(timeout=self._read_timeout_s))
            except queue.Empty:
                return b""
        while not self._rx.empty():
            try:
                self._buf.extend(self._rx.get_nowait())
            except queue.Empty:
                break
        out = bytes(self._buf[:size])
        del self._buf[:size]
        return out

    def write(self, data: bytes) -> int:
        cmd = data.decode("utf-8", errors="ignore").strip()
        self.written.append(cmd)
        if self._on_write is not None:
            self._on_write(cmd, self)
        return len(data)

    def flush(self):
        pass

    def reset_input_buffer(self):
        self._buf.clear()

    def close(self):
        self.is_open = False


def _healthy_us(dist_cm: float = 250.0) -> dict:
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


class TestStage1P0SerialHardening(unittest.TestCase):
    """Focused offline tests for Stage 1 (P0) serial exclusivity, framing, and ACK fault."""

    # ------------------------------------------------------------------
    # 1. Exclusive serial-port ownership
    # ------------------------------------------------------------------
    def test_01_connect_passes_exclusive_true_and_short_read_timeout(self):
        self.assertLess(DEFAULT_SERIAL_READ_TIMEOUT_S, 0.35)
        captured_kwargs = {}

        class _FakeConn:
            is_open = True

            def reset_input_buffer(self):
                pass

            def read(self, n=1):
                time.sleep(0.02)
                return b""

            def close(self):
                self.is_open = False

        def _fake_serial(port, baudrate, **kwargs):
            captured_kwargs["port"] = port
            captured_kwargs["baudrate"] = baudrate
            captured_kwargs.update(kwargs)
            return _FakeConn()

        with tempfile.NamedTemporaryFile() as tf:
            bridge = ArduinoBridge(port=tf.name, baudrate=115200)
            with mock.patch("hardware.arduino_bridge.serial.Serial", side_effect=_fake_serial), \
                 mock.patch("hardware.arduino_bridge.time.sleep", return_value=None):
                ok = bridge.connect()
                try:
                    self.assertTrue(ok)
                    self.assertTrue(captured_kwargs.get("exclusive"))
                    self.assertEqual(captured_kwargs.get("timeout"), DEFAULT_SERIAL_READ_TIMEOUT_S)
                    self.assertLess(captured_kwargs.get("timeout"), 0.35)
                finally:
                    bridge.close()

    def test_02_posix_flock_contention_fails_closed_at_connect(self):
        """A second opener on an already-locked port fd must fail closed without stealing bytes."""
        with tempfile.NamedTemporaryFile() as tf:
            holder_fd = os.open(tf.name, os.O_RDWR)
            try:
                fcntl.flock(holder_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)

                class _RealFdConn:
                    def __init__(self, path):
                        self._fd = os.open(path, os.O_RDWR)
                        self.is_open = True
                        self.closed = False

                    def fileno(self):
                        return self._fd

                    def close(self):
                        if not self.closed:
                            self.closed = True
                            self.is_open = False
                            os.close(self._fd)

                created = []

                def _fake_serial(port, baudrate, **kwargs):
                    c = _RealFdConn(port)
                    created.append(c)
                    return c

                bridge = ArduinoBridge(port=tf.name, baudrate=115200)
                with mock.patch("hardware.arduino_bridge.serial.Serial", side_effect=_fake_serial), \
                     mock.patch("hardware.arduino_bridge.time.sleep", return_value=None):
                    ok = bridge.connect()

                self.assertFalse(ok, "connect() must fail closed when port is already locked")
                self.assertIsNone(bridge.serial_conn)
                self.assertFalse(bridge._exclusive_lock_active)
                self.assertTrue(created[0].closed, "Contended fd must be closed on lock failure")
                us = bridge.get_ultrasonic_distances(max_age_s=1.0)
                self.assertFalse(us["is_fresh"])
                self.assertEqual(us["health_status"], "ARDUINO_DISCONNECTED")
            finally:
                fcntl.flock(holder_fd, fcntl.LOCK_UN)
                os.close(holder_fd)

    def test_03_pty_acquires_both_flock_and_tiocexcl_and_blocks_second_bridge(self):
        """On an offline virtual PTY pair (no hardware), exclusive lock blocks a second opener."""
        master_fd, slave_fd = pty.openpty()
        slave_path = os.ttyname(slave_fd)
        try:
            class _PtyConn:
                def __init__(self, path):
                    self._fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                    self.is_open = True

                def fileno(self):
                    return self._fd

                def reset_input_buffer(self):
                    pass

                def read(self, n=1):
                    time.sleep(0.02)
                    return b""

                def write(self, data):
                    return len(data)

                def flush(self):
                    pass

                def close(self):
                    if self.is_open:
                        self.is_open = False
                        os.close(self._fd)

            b1 = ArduinoBridge(port=slave_path, baudrate=115200)
            b2 = ArduinoBridge(port=slave_path, baudrate=115200)
            with mock.patch("hardware.arduino_bridge.serial.Serial", side_effect=lambda p, *a, **k: _PtyConn(p)), \
                 mock.patch("hardware.arduino_bridge.time.sleep", return_value=None):
                ok1 = b1.connect()
                try:
                    self.assertTrue(ok1)
                    self.assertTrue(b1._exclusive_lock_active)
                    ok2 = b2.connect()
                    self.assertFalse(ok2, "Second bridge must be rejected when first holds exclusive lock")
                    self.assertEqual(b2.get_ultrasonic_distances()["health_status"], "ARDUINO_DISCONNECTED")
                finally:
                    b1.close()
        finally:
            os.close(slave_fd)
            os.close(master_fd)

    # ------------------------------------------------------------------
    # 2. Hardened serial framing & ACK recovery
    # ------------------------------------------------------------------
    def test_04_split_arduino_frames_handles_normal_and_concatenated_lines(self):
        self.assertEqual(
            split_arduino_frames("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0"),
            ["TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0"],
        )
        self.assertEqual(
            split_arduino_frames("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0ACK: EXECUTING_MOVE_FORWARD"),
            [
                "TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
                "ACK: EXECUTING_MOVE_FORWARD",
            ],
        )
        self.assertEqual(
            split_arduino_frames("TELE,F:250.0,B:ACK: EXECUTING_MOVE_FORWARD"),
            ["TELE,F:250.0,B:", "ACK: EXECUTING_MOVE_FORWARD"],
        )
        self.assertEqual(
            split_arduino_frames("ACK:STOPTELE,F:80.0,B:80.0,L:80.0,R:80.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0"),
            [
                "ACK:STOP",
                "TELE,F:80.0,B:80.0,L:80.0,R:80.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0",
            ],
        )
        self.assertEqual(
            split_arduino_frames("corrupt_prefixACK: EXECUTING_MOVE_FORWARD"),
            ["corrupt_prefix", "ACK: EXECUTING_MOVE_FORWARD"],
        )
        self.assertEqual(
            split_arduino_frames("ACK:TELEMETRY_RATE:10.0_HZ"),
            ["ACK:TELEMETRY_RATE:10.0_HZ"],
        )

    def test_05_concatenated_tele_and_ack_recovers_both_without_dropping_ack(self):
        bridge = ArduinoBridge(port="/dev/null")

        def _on_write(cmd, fake_ser):
            if cmd == "MOVE_FORWARD":
                # Dropped newline glues TELE and ACK together into one line
                fake_ser.feed(
                    b"TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0"
                    b"ACK: EXECUTING_MOVE_FORWARD\n"
                )

        fake_ser = _ChunkedByteSerial(on_write=_on_write, read_timeout_s=0.02)
        bridge.serial_conn = fake_ser
        bridge._is_running = True
        t = threading.Thread(target=bridge._serial_reader_loop, daemon=True)
        t.start()
        try:
            ack = bridge.send_command("MOVE_FORWARD", timeout=0.35)
            self.assertEqual(ack, "ACK: EXECUTING_MOVE_FORWARD")
            self.assertEqual(bridge._recovered_embedded_ack_count, 1)
            us = bridge.get_ultrasonic_distances(max_age_s=1.0)
            self.assertTrue(us["is_fresh"])
            self.assertEqual(us["health_status"], "HEALTHY")
        finally:
            bridge._is_running = False
            t.join(timeout=1.0)

    def test_06_truncated_tele_plus_valid_ack_fails_tele_closed_yet_preserves_ack(self):
        bridge = ArduinoBridge(port="/dev/null")
        bridge._parse_telemetry_line("TELE,F:250.0,B:250.0,L:250.0,R:250.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0")
        self.assertTrue(bridge.get_ultrasonic_distances()["is_fresh"])

        def _on_write(cmd, fake_ser):
            if cmd == "MOVE_FORWARD":
                fake_ser.feed(b"TELE,F:250.0,B:ACK: EXECUTING_MOVE_FORWARD\n")

        fake_ser = _ChunkedByteSerial(on_write=_on_write, read_timeout_s=0.02)
        bridge.serial_conn = fake_ser
        bridge._is_running = True
        t = threading.Thread(target=bridge._serial_reader_loop, daemon=True)
        t.start()
        try:
            ack = bridge.send_command("MOVE_FORWARD", timeout=0.35)
            self.assertEqual(ack, "ACK: EXECUTING_MOVE_FORWARD")
            # Truncated TELE prefix MUST still fail closed (no silent telemetry fabrication)
            us = bridge.get_ultrasonic_distances(max_age_s=1.0)
            self.assertFalse(us["is_fresh"])
            self.assertEqual(us["health_status"], "SENSOR_FAULT")
        finally:
            bridge._is_running = False
            t.join(timeout=1.0)

    def test_07_chunked_partial_reads_reassemble_cleanly_across_read_timeouts(self):
        bridge = ArduinoBridge(port="/dev/null")
        fake_ser = _ChunkedByteSerial(read_timeout_s=0.02)
        bridge.serial_conn = fake_ser
        bridge._is_running = True
        t = threading.Thread(target=bridge._serial_reader_loop, daemon=True)
        t.start()
        try:
            # Split one TELE frame into two chunks separated by > read_timeout_s (0.04s < 0.15s flush)
            fake_ser.feed(b"TELE,F:120.0,B:125.0,")
            time.sleep(0.04)
            fake_ser.feed(b"L:130.0,R:135.0,YAW:0.0,PITCH:0.0,ROLL:0.0,IMU:0\n")
            time.sleep(0.05)

            us = bridge.get_ultrasonic_distances(max_age_s=1.0)
            self.assertTrue(us["is_fresh"])
            self.assertEqual(bridge._malformed_frame_count, 0)
            self.assertEqual(us["F"], 120.0)
            self.assertEqual(us["R"], 135.0)
        finally:
            bridge._is_running = False
            t.join(timeout=1.0)

    def test_08_missing_trailing_newline_on_ack_recovers_via_idle_flush(self):
        bridge = ArduinoBridge(port="/dev/null")

        def _on_write(cmd, fake_ser):
            if cmd == "MOVE_FORWARD":
                # Trailing newline dropped on wire
                fake_ser.feed(b"ACK: EXECUTING_MOVE_FORWARD")

        fake_ser = _ChunkedByteSerial(on_write=_on_write, read_timeout_s=0.02)
        bridge.serial_conn = fake_ser
        bridge._is_running = True
        t = threading.Thread(target=bridge._serial_reader_loop, daemon=True)
        t.start()
        try:
            ack = bridge.send_command("MOVE_FORWARD", timeout=0.35)
            self.assertEqual(ack, "ACK: EXECUTING_MOVE_FORWARD")
        finally:
            bridge._is_running = False
            t.join(timeout=1.0)

    def test_09_stale_mismatched_ack_cannot_satisfy_stop_command(self):
        self.assertFalse(is_response_compatible_with_command("STOP", "ACK: EXECUTING_MOVE_FORWARD"))
        self.assertTrue(is_response_compatible_with_command("STOP", "ACK:STOP"))
        self.assertTrue(is_response_compatible_with_command("MOVE_FORWARD", "ERROR:FRONT_OBSTACLE_TOO_CLOSE"))

        bridge = ArduinoBridge(port="/dev/null")

        def _on_write(cmd, fake_ser):
            if cmd == "STOP":
                # Delayed ACK from earlier MOVE_FORWARD arrives first, then genuine ACK:STOP
                fake_ser.feed(b"ACK: EXECUTING_MOVE_FORWARD\nACK:STOP\n")

        fake_ser = _ChunkedByteSerial(on_write=_on_write, read_timeout_s=0.02)
        bridge.serial_conn = fake_ser
        bridge._is_running = True
        t = threading.Thread(target=bridge._serial_reader_loop, daemon=True)
        t.start()
        try:
            ack = bridge.send_command("STOP", timeout=0.35)
            self.assertEqual(ack, "ACK:STOP")
            self.assertEqual(bridge._ignored_mismatched_ack_count, 1)
        finally:
            bridge._is_running = False
            t.join(timeout=1.0)

    # ------------------------------------------------------------------
    # 3. Bounded consecutive ACK-timeout handling -> STOP + ARDUINO_COMM_FAULT
    # ------------------------------------------------------------------
    def test_10_consecutive_ack_timeouts_latch_comm_fault_and_send_stop(self):
        nav = _make_controller(max_consecutive_ack_timeouts=3)
        nav.reset_target(1.8, 0.0, now=10.0)
        us = _healthy_us(250.0)
        room = make_room_scan(cart_x=0.0, cart_y=0.0)

        sent_commands = []

        class _MockArduino:
            def send_command(self, cmd):
                sent_commands.append(cmd)
                if cmd == "STOP":
                    return "ACK:STOP"
                return None  # Simulate persistent MOVE_FORWARD ACK timeout

        arduino = _MockArduino()

        # Cycles 1 & 2: below threshold (2 < 3), no fault latched yet
        for step in (1, 2):
            cmd, act, diag = nav.compute_step(
                scan=room, us_data=us, target_x=1.8, target_y=0.0, now=10.0 + step * 0.2, scan_sequence=step
            )
            self.assertEqual(cmd, "MOVE_FORWARD")
            ack = arduino.send_command(cmd)
            nav.update_odometry(scan=room, cmd=cmd, ack=ack, dt=0.2, scan_sequence=step)
            cmd, act, ack = main.enforce_post_odometry_comm_fault(
                nav_controller=nav, arduino=arduino, cmd=cmd, current_action=act, ack=ack, diag=diag
            )
            self.assertFalse(nav.mission_aborted)
            self.assertFalse(nav.comm_fault_triggered)
            self.assertEqual(nav.consecutive_ack_timeouts, step)

        # Cycle 3: reaches limit (3 == 3) -> immediately latches ARDUINO_COMM_FAULT and sends STOP!
        cmd3, act3, diag3 = nav.compute_step(
            scan=room, us_data=us, target_x=1.8, target_y=0.0, now=10.6, scan_sequence=3
        )
        ack3 = arduino.send_command(cmd3)
        nav.update_odometry(scan=room, cmd=cmd3, ack=ack3, dt=0.2, scan_sequence=3)
        cmd3, act3, ack3 = main.enforce_post_odometry_comm_fault(
            nav_controller=nav, arduino=arduino, cmd=cmd3, current_action=act3, ack=ack3, diag=diag3
        )

        self.assertTrue(nav.comm_fault_triggered)
        self.assertTrue(nav.mission_aborted)
        self.assertEqual(nav.mission_abort_action, "ARDUINO_COMM_FAULT")
        self.assertEqual(cmd3, "STOP")
        self.assertEqual(act3, "ARDUINO_COMM_FAULT")
        self.assertEqual(ack3, "ACK:STOP")
        self.assertEqual(sent_commands, ["MOVE_FORWARD", "MOVE_FORWARD", "MOVE_FORWARD", "STOP"])
        self.assertTrue(diag3["mission_aborted"])
        self.assertEqual(diag3["mission_abort_action"], "ARDUINO_COMM_FAULT")

        # Subsequent compute_step holds STOP / ARDUINO_COMM_FAULT
        cmd4, act4, diag4 = nav.compute_step(
            scan=room, us_data=us, target_x=1.8, target_y=0.0, now=10.8, scan_sequence=4
        )
        self.assertEqual(cmd4, "STOP")
        self.assertEqual(act4, "ARDUINO_COMM_FAULT")
        self.assertEqual(diag4["stall_state"], "COMM_FAULT")

        # Emergency stop STILL overrides ARDUINO_COMM_FAULT
        cmd_e, act_e, _ = nav.compute_step(
            scan=room, us_data=us, target_x=1.8, target_y=0.0, is_emergency_stop=True, now=10.9, scan_sequence=5
        )
        self.assertEqual(cmd_e, "EMERGENCY_STOP")
        self.assertEqual(act_e, "EMERGENCY_STOP")

        # Valid ACK before reaching threshold resets consecutive timeout counter
        nav.reset_target(1.8, 0.0, now=20.0)
        self.assertFalse(nav.comm_fault_triggered)
        self.assertEqual(nav.consecutive_ack_timeouts, 0)
        nav.update_odometry(scan=room, cmd="MOVE_FORWARD", ack=None, dt=0.2, scan_sequence=10)
        nav.update_odometry(scan=room, cmd="MOVE_FORWARD", ack=None, dt=0.2, scan_sequence=11)
        self.assertEqual(nav.consecutive_ack_timeouts, 2)
        nav.update_odometry(scan=room, cmd="MOVE_FORWARD", ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.2, scan_sequence=12)
        self.assertEqual(nav.consecutive_ack_timeouts, 0)
        self.assertFalse(nav.comm_fault_triggered)


if __name__ == "__main__":
    unittest.main()
