"""
CartMate Phase 2.5.2.3 — Offline Shadow Worker Main Integration Tests
=====================================================================
Focused offline integration tests verifying opt-in ShadowEvaluationWorker
lifecycle integration into `main.py` and `config.py`.

Strictly offline: uses mocked/fake dependencies only. Never connects to
hardware, serial ports, Arduino, ESP32, or live RPLiDAR, and never executes
`main.main()` against hardware.
"""

import inspect
import io
import os
import tempfile
import threading
import time
import unittest
from typing import List, Optional
from unittest import mock

import config
import main
from hardware.arduino_bridge import ArduinoBridge
from monitoring import web_visualizer
from navigation.candidate_path_generator import CandidateTrajectoryGenerator
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner
from navigation.shadow_evaluator import (
    ShadowEvaluationStatus,
    ShadowEvaluationWorker,
)


def _make_clean_scan(num_points: int = 72, distance_mm: float = 3000.0) -> List[tuple]:
    step = 360.0 / max(1, num_points)
    return [(15, i * step, distance_mm) for i in range(num_points)]


class _FakeArduinoBridge:
    """Fake actuator bridge used strictly to verify zero shadow actuation."""

    def __init__(self) -> None:
        self.commands_sent: List[str] = []

    def send_command(self, cmd: str) -> str:
        self.commands_sent.append(cmd)
        return f"ACK:{cmd}"


class TestShadowMainIntegration(unittest.TestCase):
    """Offline integration tests for Phase 2.5.2.3 opt-in Shadow Mode in main.py."""

    # ------------------------------------------------------------------ #
    # 1. Shadow mode disabled by default                                  #
    # ------------------------------------------------------------------ #

    def test_shadow_mode_disabled_by_default(self) -> None:
        # Unless explicitly enabled in env, config.SHADOW_MODE_ENABLED defaults to False
        if "CARTMATE_SHADOW_MODE" not in os.environ:
            self.assertFalse(config.SHADOW_MODE_ENABLED)
        self.assertGreaterEqual(config.SHADOW_MIN_INTERVAL_SEC, 1.0)
        self.assertEqual(config._parse_shadow_interval_sec("invalid"), 1.0)
        self.assertEqual(config._parse_shadow_interval_sec("0.2"), 1.0)
        self.assertEqual(config._parse_shadow_interval_sec("nan"), 1.0)
        self.assertEqual(config._parse_shadow_interval_sec("inf"), 1.0)
        self.assertEqual(config._parse_shadow_interval_sec("2.5"), 2.5)

    # ------------------------------------------------------------------ #
    # 2. Disabled mode does not initialize or start the worker            #
    # ------------------------------------------------------------------ #

    def test_disabled_mode_does_not_initialize_or_start_worker(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        shutdown_event = threading.Event()
        factory_calls = [0]

        def tracking_factory(**kwargs):
            factory_calls[0] += 1
            return ShadowEvaluationWorker(**kwargs)

        worker = main.create_and_start_shadow_worker(
            obstacle_detector=detector,
            shutdown_event=shutdown_event,
            enabled=False,
            worker_factory=tracking_factory,
        )
        self.assertIsNone(worker)
        self.assertEqual(factory_calls[0], 0)

    # ------------------------------------------------------------------ #
    # 3. Enabled mode initializes and starts exactly one worker           #
    # ------------------------------------------------------------------ #

    def test_enabled_mode_initializes_and_starts_single_worker(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        shutdown_event = threading.Event()
        factory_calls = [0]

        def tracking_factory(**kwargs):
            factory_calls[0] += 1
            return ShadowEvaluationWorker(**kwargs)

        worker = main.create_and_start_shadow_worker(
            obstacle_detector=detector,
            shutdown_event=shutdown_event,
            enabled=True,
            worker_factory=tracking_factory,
        )
        try:
            self.assertIsNotNone(worker)
            self.assertEqual(factory_calls[0], 1)
            self.assertTrue(worker.is_running)
            # Single-instance guard: calling start() again does not spawn a second thread
            self.assertFalse(worker.start())
        finally:
            main.shutdown_shadow_worker(worker, timeout_s=1.0)

    # ------------------------------------------------------------------ #
    # 4 & 5. Immutable scan records supplied + duplicate sequences skipped #
    # ------------------------------------------------------------------ #

    def test_immutable_scan_records_supplied_and_duplicates_not_reevaluated(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        shutdown_event = threading.Event()

        # Spy on legacy get_latest_scan to prove shadow worker does NOT read mutable legacy list
        legacy_calls = [0]
        orig_legacy = detector.get_latest_scan

        def spy_legacy():
            legacy_calls[0] += 1
            return orig_legacy()

        detector.get_latest_scan = spy_legacy  # type: ignore[method-assign]

        worker = main.create_and_start_shadow_worker(
            obstacle_detector=detector,
            shutdown_event=shutdown_event,
            is_estop_active=lambda: False,
            enabled=True,
            min_interval_s=1.0,
        )
        try:
            self.assertIsNotNone(worker)
            # Publish one completed scan -> seq=1
            self.assertTrue(detector._publish_completed_scan(_make_clean_scan(72, 3000.0)))

            deadline = time.monotonic() + 3.0
            while worker.get_latest_result() is None and time.monotonic() < deadline:
                time.sleep(0.02)

            res = worker.get_latest_result()
            self.assertIsNotNone(res)
            self.assertEqual(res.status, ShadowEvaluationStatus.COMPLETED)
            self.assertEqual(res.sequence_number, 1)
            self.assertTrue(res.shadow_only)
            self.assertTrue(res.is_provisional)
            self.assertFalse(res.authorizes_movement)
            self.assertEqual(legacy_calls[0], 0, "Shadow worker must use get_latest_scan_record(), not get_latest_scan()")

            # Wait > 1.15s with NO new scan -> duplicate sequence must be skipped, not re-evaluated
            time.sleep(1.15)
            stats = worker.get_stats()
            self.assertEqual(stats["completed_count"], 1)
            self.assertGreaterEqual(stats["skipped_duplicate_count"], 1)
        finally:
            main.shutdown_shadow_worker(worker, timeout_s=1.0)

    # ------------------------------------------------------------------ #
    # 6 & 7. Zero effect on navigation decisions & zero actuator commands #
    # ------------------------------------------------------------------ #

    def test_shadow_evaluation_does_not_alter_navigation_or_issue_commands(self) -> None:
        # Confirm create_and_start_shadow_worker accepts no Arduino / NavigationController params
        sig = inspect.signature(main.create_and_start_shadow_worker)
        for forbidden_param in ("arduino", "arduino_bridge", "nav_controller", "path_planner"):
            self.assertNotIn(forbidden_param, sig.parameters)

        fake_arduino = _FakeArduinoBridge()
        clear_scan = _make_clean_scan(72, 3000.0)
        blocked_scan = [(15, 0.0, 150.0)] + _make_clean_scan(20, 3000.0)
        fresh_us = {"F": 200.0, "B": 200.0, "L": 200.0, "R": 200.0, "is_fresh": True}

        def run_nav_scenario(shadow_enabled: bool):
            detector = ObstacleDetector(port=None, safe_distance_m=0.20)
            planner = PathPlanner(0.0, 0.0, 0.0)
            tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
            nav = NavigationController(planner, detector, tracker)
            nav.reset_target(2.0, 0.0, now=100.0)
            shutdown_event = threading.Event()

            worker = main.create_and_start_shadow_worker(
                obstacle_detector=detector,
                shutdown_event=shutdown_event,
                is_estop_active=lambda: False,
                enabled=shadow_enabled,
            )
            try:
                detector._publish_completed_scan(clear_scan)
                cmd_clear, act_clear, _ = nav.compute_step(
                    scan=detector.get_latest_scan(),
                    us_data=fresh_us,
                    target_x=2.0,
                    target_y=0.0,
                    is_emergency_stop=False,
                    now=100.1,
                )

                detector._publish_completed_scan(blocked_scan)
                cmd_blocked, act_blocked, _ = nav.compute_step(
                    scan=detector.get_latest_scan(),
                    us_data=fresh_us,
                    target_x=2.0,
                    target_y=0.0,
                    is_emergency_stop=False,
                    now=100.2,
                )

                cmd_estop, act_estop, _ = nav.compute_step(
                    scan=detector.get_latest_scan(),
                    us_data=fresh_us,
                    target_x=2.0,
                    target_y=0.0,
                    is_emergency_stop=True,
                    now=100.3,
                )
                return (cmd_clear, act_clear), (cmd_blocked, act_blocked), (cmd_estop, act_estop)
            finally:
                main.shutdown_shadow_worker(worker, timeout_s=1.0)

        baseline = run_nav_scenario(shadow_enabled=False)
        with_shadow = run_nav_scenario(shadow_enabled=True)

        self.assertEqual(baseline, with_shadow)
        self.assertEqual(with_shadow[0][0], "MOVE_FORWARD")
        self.assertEqual(with_shadow[1][0], "STOP")
        self.assertEqual(with_shadow[2][0], "EMERGENCY_STOP")
        self.assertEqual(fake_arduino.commands_sent, [])

    # ------------------------------------------------------------------ #
    # 8. E-stop discards pending shadow results                           #
    # ------------------------------------------------------------------ #

    def test_estop_discards_pending_shadow_results(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        detector._publish_completed_scan(_make_clean_scan(72, 3000.0))
        shutdown_event = threading.Event()
        estop_flag = [False]
        interrupted_seen = threading.Event()

        class _MidEstopGenerator(CandidateTrajectoryGenerator):
            def evaluate_candidate(self, *args, **kwargs):
                res = super().evaluate_candidate(*args, **kwargs)
                estop_flag[0] = True
                return res

        def factory(**kwargs):
            return ShadowEvaluationWorker(
                generator=_MidEstopGenerator(default_margin=0.05),
                poll_interval_s=0.02,
                **kwargs,
            )

        worker = main.create_and_start_shadow_worker(
            obstacle_detector=detector,
            shutdown_event=shutdown_event,
            is_estop_active=lambda: estop_flag[0],
            enabled=True,
            worker_factory=factory,
        )
        try:
            self.assertIsNotNone(worker)
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                if worker.get_stats()["interrupted_estop_count"] >= 1:
                    interrupted_seen.set()
                    break
                time.sleep(0.02)

            self.assertTrue(interrupted_seen.is_set())
            self.assertIsNone(worker.get_latest_result())
            self.assertEqual(worker.get_stats()["completed_count"], 0)
        finally:
            main.shutdown_shadow_worker(worker, timeout_s=1.0)

    # ------------------------------------------------------------------ #
    # 9. Shutdown stops worker and closes logging resources               #
    # ------------------------------------------------------------------ #

    def test_shutdown_stops_worker_and_closes_logging_resources(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        detector._publish_completed_scan(_make_clean_scan(72, 3000.0))
        shutdown_event = threading.Event()

        with tempfile.TemporaryDirectory() as tmpdir:
            log_path = os.path.join(tmpdir, "shadow_main.jsonl")
            worker = main.create_and_start_shadow_worker(
                obstacle_detector=detector,
                shutdown_event=shutdown_event,
                is_estop_active=lambda: False,
                enabled=True,
                log_file_path=log_path,
            )
            self.assertIsNotNone(worker)
            deadline = time.monotonic() + 3.0
            while worker.get_latest_result() is None and time.monotonic() < deadline:
                time.sleep(0.02)

            main.shutdown_shadow_worker(worker, timeout_s=1.0)
            self.assertFalse(worker.is_running)
            self.assertTrue(worker.is_stopped)
            self.assertTrue(worker.get_stats()["log_closed"])
            self.assertEqual(worker.get_stats()["log_close_count"], 1)
            # External shutdown_event was not mutated by shadow worker shutdown
            self.assertFalse(shutdown_event.is_set())
            self.assertTrue(os.path.exists(log_path))

    # ------------------------------------------------------------------ #
    # 10. Partial initialization / startup failure handled safely         #
    # ------------------------------------------------------------------ #

    def test_partial_initialization_and_startup_failures_handled_safely(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        shutdown_event = threading.Event()

        # 10a. Constructor failure (e.g. invalid min_interval_s < 1.0)
        w_bad_cfg = main.create_and_start_shadow_worker(
            obstacle_detector=detector,
            shutdown_event=shutdown_event,
            enabled=True,
            min_interval_s=0.1,
        )
        self.assertIsNone(w_bad_cfg)

        # 10b. Constructor raises unexpected exception
        def failing_factory(**_kwargs):
            raise RuntimeError("simulated shadow init failure")

        w_exc = main.create_and_start_shadow_worker(
            obstacle_detector=detector,
            shutdown_event=shutdown_event,
            enabled=True,
            worker_factory=failing_factory,
        )
        self.assertIsNone(w_exc)

        # 10c. Worker created but start() returns False -> stop() cleanup called cleanly
        stop_called = [0]

        class _UnstartableWorker:
            def start(self) -> bool:
                return False

            def stop(self, timeout_s: float = 1.0) -> bool:
                stop_called[0] += 1
                return True

        w_unstarted = main.create_and_start_shadow_worker(
            obstacle_detector=detector,
            shutdown_event=shutdown_event,
            enabled=True,
            worker_factory=lambda **_kw: _UnstartableWorker(),
        )
        self.assertIsNone(w_unstarted)
        self.assertEqual(stop_called[0], 1)

    # ------------------------------------------------------------------ #
    # 11. Worker runtime/shutdown errors do not crash main navigation     #
    # ------------------------------------------------------------------ #

    def test_worker_runtime_and_shutdown_failures_do_not_crash_main_loop(self) -> None:
        class _FailingDetector:
            def get_latest_scan_record(self):
                raise RuntimeError("simulated scan record fault")

        shutdown_event = threading.Event()
        worker = main.create_and_start_shadow_worker(
            obstacle_detector=_FailingDetector(),
            shutdown_event=shutdown_event,
            is_estop_active=lambda: False,
            enabled=True,
        )
        self.assertIsNotNone(worker)
        try:
            deadline = time.monotonic() + 2.0
            while worker.get_stats()["error_count"] < 1 and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertGreaterEqual(worker.get_stats()["error_count"], 1)
            self.assertTrue(worker.is_running)
            self.assertIsNone(worker.get_latest_result())
        finally:
            main.shutdown_shadow_worker(worker, timeout_s=1.0)

        # Even if stop() itself raises, shutdown_shadow_worker contains it cleanly
        class _BrokenStopWorker:
            def stop(self, timeout_s: float = 1.0) -> bool:
                raise OSError("simulated shutdown fault")

        main.shutdown_shadow_worker(_BrokenStopWorker(), timeout_s=0.1)  # Must not raise
        main.shutdown_shadow_worker(None, timeout_s=0.1)  # Must not raise

    # ------------------------------------------------------------------ #
    # 12. Existing STOP and E-stop shutdown ordering preserved in main.py #
    # ------------------------------------------------------------------ #

    def test_main_shutdown_preserves_emergency_stop_priority_before_shadow_stop(self) -> None:
        src_shutdown = inspect.getsource(main.shutdown_main_resources)
        idx_estop_set = src_shutdown.index("emergency_stop_shutdown.set()")
        idx_estop_join = src_shutdown.index("emergency_stop_thread.join(")
        idx_term_join = src_shutdown.index("terminal_emergency_thread.join(")
        idx_arduino_estop = src_shutdown.index('arduino.send_command("EMERGENCY_STOP")')
        idx_arduino_close = src_shutdown.index("arduino.close()")
        idx_shadow_stop = src_shutdown.index("shutdown_shadow_worker(shadow_worker")

        self.assertLess(idx_estop_set, idx_estop_join)
        self.assertLess(idx_estop_join, idx_term_join)
        self.assertLess(idx_term_join, idx_arduino_estop)
        self.assertLess(idx_arduino_estop, idx_arduino_close)
        self.assertLess(idx_arduino_close, idx_shadow_stop)

    def test_shadow_config_rejects_bool_interval_and_main_lifecycle_guards(self) -> None:
        """Verifies bool interval rejection, try-guarded startup, and single finally cleanup."""
        self.assertEqual(config._parse_shadow_interval_sec(True, default=1.0), 1.0)  # type: ignore[arg-type]
        self.assertEqual(config._parse_shadow_interval_sec(False, default=1.0), 1.0)  # type: ignore[arg-type]
        self.assertEqual(config._parse_shadow_interval_sec(True, default=2.0), 2.0)  # type: ignore[arg-type]

        src = inspect.getsource(main.main)
        idx_try = src.index("try:")
        idx_arduino_conn = src.index("arduino.connect()")
        idx_start = src.index("shadow_worker = create_and_start_shadow_worker(")
        idx_while = src.index("while True:")
        idx_finally = src.index("\n    finally:\n")
        idx_cleanup = src.index("shutdown_main_resources(", idx_finally)

        self.assertLess(idx_try, idx_arduino_conn)
        self.assertLess(idx_arduino_conn, idx_start)
        self.assertLess(idx_start, idx_while)
        self.assertLess(idx_while, idx_finally)
        self.assertLess(idx_finally, idx_cleanup)


class _InMemoryFakeSerial:
    """Strictly offline in-memory serial stand-in for ArduinoBridge unit tests."""

    def __init__(self, on_write=None) -> None:
        self.is_open = True
        self.written: List[str] = []
        self._on_write = on_write

    def write(self, data: bytes) -> int:
        cmd = data.decode("utf-8").strip()
        self.written.append(cmd)
        if self._on_write is not None:
            self._on_write(cmd)
        return len(data)

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.is_open = False


class TestPhase255EStopHardening(unittest.TestCase):
    """Offline regression tests for Phase 2.5.5 E-stop hardening (D1-D4)."""

    def setUp(self) -> None:
        self._reset_global_estop_state()

    def tearDown(self) -> None:
        self._reset_global_estop_state()

    @staticmethod
    def _reset_global_estop_state() -> None:
        with web_visualizer._emergency_stop_lock:
            web_visualizer._emergency_stop_latched = False
            web_visualizer._emergency_stop_reset_requested = False

    def _make_offline_bridge(self, responder) -> tuple[ArduinoBridge, _InMemoryFakeSerial]:
        bridge = ArduinoBridge(port="/dev/null")

        def _on_write(cmd: str) -> None:
            reply = responder(cmd)
            if reply is not None:
                with bridge._response_lock:
                    bridge._pending_response = reply
                    bridge._response_event.set()

        fake_serial = _InMemoryFakeSerial(on_write=_on_write)
        bridge.serial_conn = fake_serial
        return bridge, fake_serial

    # ------------------------------------------------------------------ #
    # D1: Unexpected main.py exception cleanup preserves exception       #
    # ------------------------------------------------------------------ #

    def test_d1_unexpected_main_exception_runs_ordered_cleanup_and_preserves_error(self) -> None:
        events: List[str] = []
        captured_shutdown: List[threading.Event] = []
        shadow_holder: List[ShadowEvaluationWorker] = []

        class _MockArduino:
            def __init__(self, *args, **kwargs):
                self.commands: List[str] = []

            def connect(self) -> bool:
                return True

            def send_command(self, cmd: str) -> str:
                self.commands.append(cmd)
                events.append(f"arduino.send:{cmd}")
                return "ACK:EMERGENCY_STOP_ACTIVE" if cmd == "EMERGENCY_STOP" else "ACK:OK"

            def close(self) -> None:
                events.append("arduino.close")

        class _MockMQTT:
            def start(self) -> None:
                pass

            def get_waypoints(self):
                raise RuntimeError("simulated unexpected main loop crash")

            def stop(self) -> None:
                events.append("mqtt.stop")

        class _MockDetector:
            def __init__(self, *args, **kwargs):
                pass

            def connect(self) -> bool:
                return True

            def get_latest_scan_record(self):
                return None

            def stop(self) -> None:
                events.append("detector.stop")

        class _MockVisualizer:
            def __init__(self, *args, **kwargs):
                pass

            def start(self) -> bool:
                return True

            def stop(self) -> None:
                events.append("visualizer.stop")

        class _MockProductDetector:
            def __init__(self, *args, **kwargs):
                pass

            def close(self) -> None:
                events.append("product_detector.close")

        class _MockESP32:
            def __init__(self, *args, **kwargs):
                pass

            def connect(self) -> bool:
                return True

            def close(self) -> None:
                events.append("esp32.close")

        class _MockStdin:
            def isatty(self) -> bool:
                return False

        def _fake_estop_worker(arduino_obj, shutdown_ev):
            captured_shutdown.append(shutdown_ev)
            shutdown_ev.wait(timeout=5.0)
            events.append("estop_worker.exited")

        with tempfile.TemporaryDirectory() as tmpdir:
            log_path = os.path.join(tmpdir, "shadow_crash_test.jsonl")
            orig_create_shadow = main.create_and_start_shadow_worker

            def _fake_create_shadow(**kwargs):
                w = orig_create_shadow(
                    obstacle_detector=kwargs["obstacle_detector"],
                    shutdown_event=kwargs["shutdown_event"],
                    is_estop_active=kwargs["is_estop_active"],
                    enabled=True,
                    log_file_path=log_path,
                )
                self.assertIsNotNone(w)
                orig_stop = w.stop

                def _tracked_stop(timeout_s=1.0):
                    events.append("shadow.stop")
                    return orig_stop(timeout_s=timeout_s)

                w.stop = _tracked_stop  # type: ignore[method-assign]
                shadow_holder.append(w)
                return w

            with (
                mock.patch.object(main, "ArduinoBridge", _MockArduino),
                mock.patch.object(main, "CartMateMQTTClient", _MockMQTT),
                mock.patch.object(main, "ObstacleDetector", _MockDetector),
                mock.patch.object(main, "WebVisualizer", _MockVisualizer),
                mock.patch.object(main, "ProductDetector", _MockProductDetector),
                mock.patch.object(main, "ESP32ArmBridge", _MockESP32),
                mock.patch.object(main, "emergency_stop_worker", _fake_estop_worker),
                mock.patch.object(main, "create_and_start_shadow_worker", _fake_create_shadow),
                mock.patch.object(main.sys, "stdin", _MockStdin()),
            ):
                with self.assertRaisesRegex(RuntimeError, "simulated unexpected main loop crash"):
                    main.main()

            self.assertEqual(len(captured_shutdown), 1)
            self.assertTrue(captured_shutdown[0].is_set())

            # Verify strict safety ordering: estop worker exits -> EMERGENCY_STOP -> close -> shadow stop
            self.assertIn("estop_worker.exited", events)
            self.assertIn("arduino.send:EMERGENCY_STOP", events)
            self.assertIn("arduino.close", events)
            self.assertIn("shadow.stop", events)
            self.assertLess(events.index("estop_worker.exited"), events.index("arduino.send:EMERGENCY_STOP"))
            self.assertLess(events.index("arduino.send:EMERGENCY_STOP"), events.index("arduino.close"))
            self.assertLess(events.index("arduino.close"), events.index("shadow.stop"))

            # Shadow worker stopped exactly once with clean logger closure
            self.assertEqual(events.count("shadow.stop"), 1)
            worker = shadow_holder[0]
            self.assertFalse(worker.is_running)
            self.assertTrue(worker.is_stopped)
            self.assertTrue(worker.get_stats()["log_closed"])
            self.assertEqual(worker.get_stats()["log_close_count"], 1)

            # All other subsystems cleaned up
            for expected in ("detector.stop", "mqtt.stop", "visualizer.stop", "product_detector.close", "esp32.close"):
                self.assertIn(expected, events)

    # ------------------------------------------------------------------ #
    # D2: Early LiDAR failure restores terminal settings & joins thread   #
    # ------------------------------------------------------------------ #

    def test_d2_early_lidar_failure_stops_terminal_listener_and_restores_termios(self) -> None:
        termios_events: List[str] = []
        entered_cbreak = threading.Event()
        old_termios = ["saved_tty_settings"]
        arduino_events: List[str] = []

        class _FakeTTYStdin:
            def isatty(self) -> bool:
                return True

            def fileno(self) -> int:
                return 0

            def read(self, n: int) -> str:
                return ""

        class _MockArduino:
            def __init__(self, *args, **kwargs):
                pass

            def connect(self) -> bool:
                return True

            def send_command(self, cmd: str) -> str:
                arduino_events.append(f"send:{cmd}")
                return "ACK:EMERGENCY_STOP_ACTIVE"

            def close(self) -> None:
                arduino_events.append("close")

        class _MockMQTT:
            def start(self) -> None:
                pass

            def stop(self) -> None:
                arduino_events.append("mqtt.stop")

        class _FailingLidar:
            def __init__(self, *args, **kwargs):
                pass

            def connect(self) -> bool:
                # Wait briefly so terminal listener reliably enters cbreak mode
                # before simulating early RPLiDAR startup failure.
                entered_cbreak.wait(timeout=1.0)
                return False

            def stop(self) -> None:
                arduino_events.append("detector.stop")

        def _fake_setcbreak(fd):
            termios_events.append(f"setcbreak:{fd}")
            entered_cbreak.set()

        def _fake_tcsetattr(fd, when, settings):
            termios_events.append(f"tcsetattr:{fd}:{when}:{settings}")

        def _fake_select(rlist, wlist, xlist, timeout):
            time.sleep(min(0.02, timeout))
            return ([], [], [])

        with (
            mock.patch.object(main, "ArduinoBridge", _MockArduino),
            mock.patch.object(main, "CartMateMQTTClient", _MockMQTT),
            mock.patch.object(main, "ObstacleDetector", _FailingLidar),
            mock.patch.object(main.sys, "stdin", _FakeTTYStdin()),
            mock.patch.object(main.termios, "tcgetattr", return_value=old_termios),
            mock.patch.object(main.tty, "setcbreak", side_effect=_fake_setcbreak),
            mock.patch.object(main.termios, "tcsetattr", side_effect=_fake_tcsetattr),
            mock.patch.object(main.select, "select", side_effect=_fake_select),
        ):
            with self.assertRaises(SystemExit) as ctx:
                main.main()
            self.assertEqual(ctx.exception.code, 1)

        # Terminal entered cbreak and was reliably restored BEFORE main() exited
        self.assertIn("setcbreak:0", termios_events)
        self.assertIn(f"tcsetattr:0:{main.termios.TCSADRAIN}:{old_termios}", termios_events)
        self.assertLess(
            termios_events.index("setcbreak:0"),
            termios_events.index(f"tcsetattr:0:{main.termios.TCSADRAIN}:{old_termios}"),
        )
        # Arduino was safely emergency-stopped & closed and MQTT stopped
        self.assertIn("send:EMERGENCY_STOP", arduino_events)
        self.assertIn("close", arduino_events)
        self.assertIn("mqtt.stop", arduino_events)

    def test_d2_terminal_listener_space_triggers_estop_and_handles_noninteractive_stdin(self) -> None:
        # Non-interactive stdin must exit immediately without calling termios/tty
        shutdown_ev = threading.Event()

        class _NonInteractiveStdin:
            def isatty(self) -> bool:
                return False

        with (
            mock.patch.object(main.sys, "stdin", _NonInteractiveStdin()),
            mock.patch.object(main.tty, "setcbreak") as mock_cbreak,
        ):
            main.terminal_emergency_stop_listener(shutdown_ev)
            mock_cbreak.assert_not_called()

        # Pre-set shutdown event must never enter cbreak even if stdin is a TTY
        already_stopped = threading.Event()
        already_stopped.set()

        class _InteractiveStdin:
            def __init__(self, chars: List[str]):
                self._chars = list(chars)

            def isatty(self) -> bool:
                return True

            def fileno(self) -> int:
                return 0

            def read(self, n: int) -> str:
                return self._chars.pop(0) if self._chars else ""

        with (
            mock.patch.object(main.sys, "stdin", _InteractiveStdin([" "])),
            mock.patch.object(main.tty, "setcbreak") as mock_cbreak,
        ):
            main.terminal_emergency_stop_listener(already_stopped)
            mock_cbreak.assert_not_called()

        # Interactive TTY Space keypress latches E-stop and restores termios cleanly
        saved = ["orig"]
        restored = []
        active_shutdown = threading.Event()
        fake_tty = _InteractiveStdin([" "])

        def _fake_select(rlist, wlist, xlist, timeout):
            if fake_tty._chars:
                return ([fake_tty], [], [])
            active_shutdown.set()
            return ([], [], [])

        with (
            mock.patch.object(main.sys, "stdin", fake_tty),
            mock.patch.object(main.termios, "tcgetattr", return_value=saved),
            mock.patch.object(main.tty, "setcbreak"),
            mock.patch.object(
                main.termios, "tcsetattr", side_effect=lambda fd, when, s: restored.append((fd, when, s))
            ),
            mock.patch.object(main.select, "select", side_effect=_fake_select),
        ):
            main.terminal_emergency_stop_listener(active_shutdown)

        self.assertTrue(web_visualizer.is_emergency_stop_active())
        self.assertEqual(restored, [(0, main.termios.TCSADRAIN, saved)])

    # ------------------------------------------------------------------ #
    # D3: E-stop worker catches unexpected exceptions & stays responsive  #
    # ------------------------------------------------------------------ #

    def test_d3_estop_worker_survives_unexpected_exception_recovers_and_shuts_down_promptly(self) -> None:
        calls: List[str] = []
        acked = threading.Event()

        class _FlakyArduino:
            def send_command(self, cmd: str) -> str:
                calls.append(cmd)
                if len(calls) == 1:
                    raise RuntimeError("unexpected serial layer explosion")
                acked.set()
                return "ACK:EMERGENCY_STOP_ACTIVE"

        shutdown_ev = threading.Event()
        stderr_buf = io.StringIO()
        web_visualizer.request_emergency_stop()

        with mock.patch.object(main.sys, "stderr", stderr_buf):
            t = threading.Thread(
                target=main.emergency_stop_worker,
                args=(_FlakyArduino(), shutdown_ev),
                daemon=True,
            )
            t.start()
            try:
                # Worker must survive the first exception and recover on bounded retry
                self.assertTrue(acked.wait(timeout=2.0), "Worker did not recover after exception")
                self.assertTrue(t.is_alive(), "Worker thread died after unexpected exception")
                # Bounded retry: should not have hammered Arduino in a tight loop
                self.assertLessEqual(len(calls), 3)
                self.assertIn("unexpected serial layer explosion", stderr_buf.getvalue())
            finally:
                t0 = time.monotonic()
                shutdown_ev.set()
                t.join(timeout=1.0)
                elapsed = time.monotonic() - t0

        self.assertFalse(t.is_alive())
        self.assertLess(elapsed, 0.3)

    def test_d3_estop_worker_error_backoff_is_bounded_and_immediately_interruptible(self) -> None:
        attempts = [0]
        first_error = threading.Event()

        class _AlwaysFailingArduino:
            def send_command(self, cmd: str) -> str:
                attempts[0] += 1
                first_error.set()
                raise RuntimeError("persistent fault")

        shutdown_ev = threading.Event()
        stderr_buf = io.StringIO()
        web_visualizer.request_emergency_stop()

        with mock.patch.object(main.sys, "stderr", stderr_buf):
            t = threading.Thread(
                target=main.emergency_stop_worker,
                args=(_AlwaysFailingArduino(), shutdown_ev),
                daemon=True,
            )
            t.start()
            self.assertTrue(first_error.wait(timeout=1.0))
            # While sitting in error backoff, shutdown_ev.set() must interrupt immediately
            t0 = time.monotonic()
            shutdown_ev.set()
            t.join(timeout=1.0)
            elapsed = time.monotonic() - t0

        self.assertFalse(t.is_alive())
        self.assertLess(elapsed, 0.2)
        self.assertEqual(attempts[0], 1)

    # ------------------------------------------------------------------ #
    # D4: Reset locking race cannot transiently unlock movement           #
    # ------------------------------------------------------------------ #

    def test_d4_new_estop_during_reset_never_unlocks_movement_and_relocks_arduino(self) -> None:
        reset_started = threading.Event()
        movement_results: List[Optional[str]] = []
        latch_observed_false = [False]

        def _responder(cmd: str) -> Optional[str]:
            if cmd == "EMERGENCY_STOP":
                return "ACK:EMERGENCY_STOP_ACTIVE"
            if cmd == "RESET_EMERGENCY_STOP":
                reset_started.set()
                # Simulate a newer E-stop arriving while RESET_EMERGENCY_STOP is in flight
                web_visualizer.request_emergency_stop()
                return "ACK:EMERGENCY_STOP_RESET"
            return "ACK:OK"

        bridge, fake_serial = self._make_offline_bridge(_responder)

        # 1. Latch initial E-stop (gen 1)
        web_visualizer.request_emergency_stop()
        gen1 = web_visualizer.get_emergency_stop_generation()
        self.assertEqual(bridge.send_command("EMERGENCY_STOP"), "ACK:EMERGENCY_STOP_ACTIVE")
        self.assertTrue(bridge.is_emergency_stop_latched())

        # 2. Request reset for gen 1
        self.assertTrue(web_visualizer.request_emergency_stop_reset())
        requested, reset_gen = web_visualizer.consume_emergency_stop_reset_request()
        self.assertTrue(requested)
        self.assertEqual(reset_gen, gen1)

        # 3. Concurrently attempt MOVE_FORWARD while reset_emergency_stop runs
        def _contending_mover() -> None:
            reset_started.wait(timeout=1.0)
            if not bridge.emergency_stop_latched:
                latch_observed_false[0] = True
            movement_results.append(bridge.send_command("MOVE_FORWARD"))

        mover = threading.Thread(target=_contending_mover, daemon=True)
        mover.start()

        resp, confirmed, relock_resp = bridge.reset_emergency_stop(
            lambda: web_visualizer.confirm_emergency_stop_reset(reset_gen)
        )
        mover.join(timeout=1.0)

        # Serial protocol & ACK semantics unchanged
        self.assertEqual(resp, "ACK:EMERGENCY_STOP_RESET")
        self.assertFalse(confirmed)
        self.assertEqual(relock_resp, "ACK:EMERGENCY_STOP_ACTIVE")
        self.assertEqual(fake_serial.written, ["EMERGENCY_STOP", "RESET_EMERGENCY_STOP", "EMERGENCY_STOP"])

        # Latch was NEVER transiently False and MOVE_FORWARD was strictly blocked
        self.assertFalse(latch_observed_false[0])
        self.assertTrue(bridge.is_emergency_stop_latched())
        self.assertTrue(web_visualizer.is_emergency_stop_active())
        self.assertEqual(movement_results, ["ERROR:EMERGENCY_STOP_LOCKED"])
        self.assertNotIn("MOVE_FORWARD", fake_serial.written)

    def test_d4_clean_reset_and_rejected_reset_via_estop_worker(self) -> None:
        mode = ["reject_reset"]

        def _responder(cmd: str) -> Optional[str]:
            if cmd == "EMERGENCY_STOP":
                return "ACK:EMERGENCY_STOP_ACTIVE"
            if cmd == "RESET_EMERGENCY_STOP":
                return "ACK:EMERGENCY_STOP_RESET" if mode[0] == "accept_reset" else None
            if cmd == "MOVE_FORWARD":
                return "ACK: EXECUTING_MOVE_FORWARD"
            return "ACK:OK"

        bridge, fake_serial = self._make_offline_bridge(_responder)
        shutdown_ev = threading.Event()
        worker = threading.Thread(
            target=main.emergency_stop_worker,
            args=(bridge, shutdown_ev),
            daemon=True,
        )
        worker.start()
        try:
            # Trigger E-stop and wait for Arduino ACK
            web_visualizer.request_emergency_stop()
            deadline = time.monotonic() + 2.0
            while "EMERGENCY_STOP" not in fake_serial.written and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertTrue(bridge.is_emergency_stop_latched())
            self.assertEqual(bridge.send_command("MOVE_FORWARD"), "ERROR:EMERGENCY_STOP_LOCKED")

            # Attempt reset while Arduino rejects/times out -> stays latched and re-locks
            self.assertTrue(web_visualizer.request_emergency_stop_reset())
            deadline = time.monotonic() + 2.0
            while "RESET_EMERGENCY_STOP" not in fake_serial.written and time.monotonic() < deadline:
                time.sleep(0.02)
            time.sleep(0.15)
            self.assertTrue(web_visualizer.is_emergency_stop_active())
            self.assertTrue(bridge.is_emergency_stop_latched())
            self.assertEqual(bridge.send_command("MOVE_FORWARD"), "ERROR:EMERGENCY_STOP_LOCKED")

            # Now allow clean reset with no competing E-stop -> unlocks cleanly
            mode[0] = "accept_reset"
            self.assertTrue(web_visualizer.request_emergency_stop_reset())
            deadline = time.monotonic() + 2.0
            while web_visualizer.is_emergency_stop_active() and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertFalse(web_visualizer.is_emergency_stop_active())
            self.assertFalse(bridge.is_emergency_stop_latched())
            self.assertEqual(bridge.send_command("MOVE_FORWARD"), "ACK: EXECUTING_MOVE_FORWARD")
        finally:
            shutdown_ev.set()
            worker.join(timeout=1.0)

    # ------------------------------------------------------------------ #
    # Shutdown idempotency & Shadow deferred-logger closure preservation  #
    # ------------------------------------------------------------------ #

    def test_shutdown_main_resources_is_idempotent_and_preserves_shadow_deferred_close(self) -> None:
        bridge, fake_serial = self._make_offline_bridge(
            lambda cmd: "ACK:EMERGENCY_STOP_ACTIVE" if cmd == "EMERGENCY_STOP" else "ACK:OK"
        )
        shutdown_ev = threading.Event()
        cleanup_done = threading.Event()
        sub_stops: List[str] = []

        class _Sub:
            def __init__(self, name: str):
                self.name = name

            def stop(self) -> None:
                sub_stops.append(self.name)

            def close(self) -> None:
                sub_stops.append(self.name)

        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        detector._publish_completed_scan(_make_clean_scan(72, 3000.0))

        with tempfile.TemporaryDirectory() as tmpdir:
            log_path = os.path.join(tmpdir, "shadow_idempotent.jsonl")
            shadow = main.create_and_start_shadow_worker(
                obstacle_detector=detector,
                shutdown_event=shutdown_ev,
                is_estop_active=lambda: False,
                enabled=True,
                log_file_path=log_path,
            )
            self.assertIsNotNone(shadow)

            # First cleanup executes full sequence
            ran_first = main.shutdown_main_resources(
                emergency_stop_shutdown=shutdown_ev,
                arduino=bridge,
                arduino_connected=True,
                shadow_worker=shadow,
                obstacle_detector=_Sub("detector"),
                mqtt_node=_Sub("mqtt"),
                visualizer=_Sub("visualizer"),
                product_detector=_Sub("camera"),
                esp32_arm=_Sub("esp32"),
                cleanup_done=cleanup_done,
            )
            self.assertTrue(ran_first)
            self.assertTrue(shutdown_ev.is_set())
            self.assertFalse(fake_serial.is_open)
            self.assertTrue(bridge.is_emergency_stop_latched())
            self.assertEqual(shadow.get_stats()["log_close_count"], 1)
            self.assertTrue(shadow.get_stats()["log_closed"])
            self.assertEqual(sub_stops, ["detector", "mqtt", "visualizer", "camera", "esp32"])
            writes_after_first = list(fake_serial.written)

            # Second cleanup with cleanup_done is a complete no-op
            ran_second = main.shutdown_main_resources(
                emergency_stop_shutdown=shutdown_ev,
                arduino=bridge,
                arduino_connected=True,
                shadow_worker=shadow,
                obstacle_detector=_Sub("detector"),
                mqtt_node=_Sub("mqtt"),
                visualizer=_Sub("visualizer"),
                product_detector=_Sub("camera"),
                esp32_arm=_Sub("esp32"),
                cleanup_done=cleanup_done,
            )
            self.assertFalse(ran_second)
            self.assertEqual(sub_stops, ["detector", "mqtt", "visualizer", "camera", "esp32"])
            self.assertEqual(fake_serial.written, writes_after_first)
            self.assertEqual(shadow.get_stats()["log_close_count"], 1)

            # Even without cleanup_done, calling again on already-closed bridge & shadow is safe
            main.shutdown_main_resources(
                emergency_stop_shutdown=shutdown_ev,
                arduino=bridge,
                arduino_connected=True,
                shadow_worker=shadow,
            )
            self.assertEqual(fake_serial.written, writes_after_first)
            self.assertEqual(shadow.get_stats()["log_close_count"], 1)

        # Verify Shadow worker deferred logger closure on timed-out stop is preserved
        release_eval = threading.Event()
        entered_eval = threading.Event()

        class _SlowProvider:
            def get_latest_scan_record(self):
                entered_eval.set()
                release_eval.wait(timeout=2.0)
                return None

        with tempfile.TemporaryDirectory() as tmpdir:
            slow_log = os.path.join(tmpdir, "shadow_deferred.jsonl")
            slow_shutdown = threading.Event()
            slow_worker = main.create_and_start_shadow_worker(
                obstacle_detector=_SlowProvider(),
                shutdown_event=slow_shutdown,
                is_estop_active=lambda: False,
                enabled=True,
                log_file_path=slow_log,
            )
            self.assertIsNotNone(slow_worker)
            self.assertTrue(entered_eval.wait(timeout=2.0))

            # Timed-out stop must NOT close the logger prematurely while worker is alive
            main.shutdown_main_resources(
                emergency_stop_shutdown=slow_shutdown,
                shadow_worker=slow_worker,
                shadow_stop_timeout_s=0.05,
            )
            self.assertFalse(slow_worker.get_stats()["log_closed"])
            self.assertEqual(slow_worker.get_stats()["log_close_count"], 0)

            # Once worker finishes its in-flight call, its finally closes the logger exactly once
            release_eval.set()
            deadline = time.monotonic() + 2.0
            while slow_worker.is_running and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertTrue(slow_worker.get_stats()["log_closed"])
            self.assertEqual(slow_worker.get_stats()["log_close_count"], 1)


if __name__ == "__main__":
    unittest.main()
