"""
CartMate Offline Shadow Evaluation Worker Unit Tests (Phase 2.5.2.1)
====================================================================
Deterministic offline unit test suite for `navigation.shadow_evaluator`.

Uses strictly synthetic scans and mocks — zero hardware, zero serial ports,
zero ArduinoBridge / NavigationController / PathPlanner / main.py execution.
"""

import ast
import dataclasses
import json
import os
import tempfile
import threading
import time
import unittest
from typing import List, Optional

from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
)
from navigation.shadow_evaluator import (
    RawScanRecord,
    ShadowCandidateSummary,
    ShadowEvaluationResult,
    ShadowEvaluationStatus,
    ShadowEvaluationWorker,
)


def _make_full_clean_scan(distance_mm: float = 3000.0, step_deg: int = 5) -> tuple:
    """Deterministic 360-degree clear scan (72 points at 5-degree spacing)."""
    return tuple((15, float(deg), distance_mm) for deg in range(0, 360, step_deg))


class _ManualClock:
    """Deterministic monotonic clock for offline scheduling & freshness tests."""

    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, delta_s: float) -> None:
        self.now += delta_s


class TestShadowEvaluationWorker(unittest.TestCase):
    """Comprehensive offline test suite for ShadowEvaluationWorker."""

    # ------------------------------------------------------------------ #
    # 1. Valid scan evaluation produces diagnostic results                #
    # ------------------------------------------------------------------ #

    def test_valid_scan_evaluation_produces_diagnostic_results_and_jsonl(self) -> None:
        clock = _ManualClock(100.0)
        record = RawScanRecord(
            raw_points=_make_full_clean_scan(3000.0),
            timestamp_monotonic=99.8,
            sequence_number=1,
        )
        logged_lines: List[str] = []

        worker = ShadowEvaluationWorker(
            scan_provider=lambda: record,
            clock=clock,
            log_sink=logged_lines.append,
        )
        res = worker.evaluate_once()

        self.assertEqual(res.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(res.sequence_number, 1)
        self.assertAlmostEqual(res.snapshot_age_s, 0.2, places=3)
        self.assertEqual(len(res.candidates), 3)
        self.assertIs(worker.get_latest_result(), res)
        self.assertEqual(worker.get_stats()["completed_count"], 1)

        # Verify structured JSONL diagnostic line
        self.assertEqual(len(logged_lines), 1)
        payload = json.loads(logged_lines[0])
        self.assertEqual(payload["status"], "COMPLETED")
        self.assertEqual(payload["sequence_number"], 1)
        self.assertTrue(payload["shadow_only"])
        self.assertTrue(payload["is_provisional"])
        self.assertFalse(payload["turning_radius_verified"])
        self.assertFalse(payload["authorizes_movement"])
        self.assertEqual(len(payload["candidates"]), 3)

    # ------------------------------------------------------------------ #
    # 2. No scan available                                                #
    # ------------------------------------------------------------------ #

    def test_no_scan_available_skips_cleanly(self) -> None:
        clock = _ManualClock(100.0)
        worker = ShadowEvaluationWorker(scan_provider=lambda: None, clock=clock)

        res = worker.evaluate_once()
        self.assertEqual(res.status, ShadowEvaluationStatus.SKIPPED_NO_SCAN)
        self.assertEqual(res.candidates, ())
        self.assertIsNone(worker.get_latest_result())
        self.assertEqual(worker.get_stats()["skipped_no_scan_count"], 1)

    # ------------------------------------------------------------------ #
    # 3. Duplicate sequence number is skipped                             #
    # ------------------------------------------------------------------ #

    def test_duplicate_sequence_number_is_skipped(self) -> None:
        clock = _ManualClock(100.0)
        record = RawScanRecord(
            raw_points=_make_full_clean_scan(),
            timestamp_monotonic=99.9,
            sequence_number=7,
        )
        worker = ShadowEvaluationWorker(scan_provider=lambda: record, clock=clock)

        first = worker.evaluate_once()
        self.assertEqual(first.status, ShadowEvaluationStatus.COMPLETED)

        # Advance past 1 Hz rate limit, still same sequence number -> must skip
        clock.advance(1.5)
        second = worker.evaluate_once()
        self.assertEqual(second.status, ShadowEvaluationStatus.SKIPPED_DUPLICATE_SEQUENCE)
        self.assertEqual(second.candidates, ())
        self.assertEqual(worker.get_stats()["skipped_duplicate_count"], 1)
        self.assertEqual(worker.get_stats()["completed_count"], 1)

    # ------------------------------------------------------------------ #
    # 4. Latest-only behaviour; no backlog                                #
    # ------------------------------------------------------------------ #

    def test_latest_only_processing_builds_no_backlog(self) -> None:
        clock = _ManualClock(100.0)
        current_record = RawScanRecord(_make_full_clean_scan(), 99.9, sequence_number=1)

        worker = ShadowEvaluationWorker(
            scan_provider=lambda: current_record,
            clock=clock,
        )

        # Evaluate seq=1
        r1 = worker.evaluate_once()
        self.assertEqual(r1.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(r1.sequence_number, 1)

        # Multiple intermediate scans arrive (seq 2, 3, 4, 5) before next cycle
        for seq in (2, 3, 4, 5):
            current_record = RawScanRecord(_make_full_clean_scan(), 101.0, sequence_number=seq)

        clock.advance(1.2)
        r2 = worker.evaluate_once()
        # Worker jumps directly to latest seq=5; intermediate seq 2..4 are never queued
        self.assertEqual(r2.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(r2.sequence_number, 5)
        self.assertEqual(worker.get_stats()["completed_count"], 2)

    # ------------------------------------------------------------------ #
    # 5. Maximum 1 Hz rate limiting                                       #
    # ------------------------------------------------------------------ #

    def test_maximum_one_hz_rate_limiting_enforced(self) -> None:
        # Constructor rejects intervals faster than 1.0 Hz
        with self.assertRaises(ValueError):
            ShadowEvaluationWorker(scan_provider=lambda: None, min_interval_s=0.5)
        with self.assertRaises(ValueError):
            ShadowEvaluationWorker(scan_provider=lambda: None, min_interval_s=0.99)

        clock = _ManualClock(100.0)
        seq_box = [1]

        def provider():
            return (_make_full_clean_scan(), clock.now - 0.1, seq_box[0])

        worker = ShadowEvaluationWorker(
            scan_provider=provider,
            min_interval_s=1.0,
            clock=clock,
        )

        # First cycle at t=100.0 succeeds
        r1 = worker.evaluate_once()
        self.assertEqual(r1.status, ShadowEvaluationStatus.COMPLETED)

        # New scan at t=100.4 (< 1.0s elapsed) -> rate-limited
        seq_box[0] = 2
        clock.advance(0.4)
        r2 = worker.evaluate_once()
        self.assertEqual(r2.status, ShadowEvaluationStatus.SKIPPED_RATE_LIMITED)
        self.assertEqual(worker.get_stats()["skipped_rate_limited_count"], 1)

        # At t=101.0 (>= 1.0s elapsed) -> allowed
        clock.advance(0.6)
        r3 = worker.evaluate_once()
        self.assertEqual(r3.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(r3.sequence_number, 2)

    # ------------------------------------------------------------------ #
    # 6. No overlapping evaluations                                       #
    # ------------------------------------------------------------------ #

    def test_no_overlapping_evaluations_skips_instead_of_queueing(self) -> None:
        entered = threading.Event()
        release = threading.Event()

        class _SlowGenerator(CandidateTrajectoryGenerator):
            def evaluate_candidate(self, *args, **kwargs):
                entered.set()
                release.wait(timeout=2.0)
                return super().evaluate_candidate(*args, **kwargs)

        seq_box = [1]
        worker = ShadowEvaluationWorker(
            scan_provider=lambda: RawScanRecord(_make_full_clean_scan(), time.monotonic(), seq_box[0]),
            generator=_SlowGenerator(default_margin=0.05),
        )

        first_result: List[ShadowEvaluationResult] = []
        t1 = threading.Thread(target=lambda: first_result.append(worker.evaluate_once()))
        t1.start()

        self.assertTrue(entered.wait(timeout=2.0), "First evaluation did not start in time")

        # Attempt overlapping evaluation from another thread -> must skip immediately
        seq_box[0] = 2
        overlap_res = worker.evaluate_once()
        self.assertEqual(overlap_res.status, ShadowEvaluationStatus.SKIPPED_OVERLAP)
        self.assertEqual(overlap_res.candidates, ())
        self.assertEqual(worker.get_stats()["skipped_overlap_count"], 1)

        release.set()
        t1.join(timeout=2.0)
        self.assertEqual(len(first_result), 1)
        self.assertEqual(first_result[0].status, ShadowEvaluationStatus.COMPLETED)

    # ------------------------------------------------------------------ #
    # 7. E-stop active before evaluation                                  #
    # ------------------------------------------------------------------ #

    def test_estop_active_before_evaluation_skips_without_clearing_estop(self) -> None:
        clock = _ManualClock(100.0)
        estop_active = [True]
        provider_calls = [0]

        def provider():
            provider_calls[0] += 1
            return RawScanRecord(_make_full_clean_scan(), 99.9, 1)

        worker = ShadowEvaluationWorker(
            scan_provider=provider,
            is_emergency_stop_active=lambda: estop_active[0],
            clock=clock,
        )

        res = worker.evaluate_once()
        self.assertEqual(res.status, ShadowEvaluationStatus.SKIPPED_ESTOP_ACTIVE)
        self.assertEqual(res.candidates, ())
        self.assertEqual(provider_calls[0], 0)
        self.assertTrue(estop_active[0])  # Never clears or modifies E-stop
        self.assertIsNone(worker.get_latest_result())
        self.assertEqual(worker.get_stats()["skipped_estop_count"], 1)

    # ------------------------------------------------------------------ #
    # 8. E-stop activates during evaluation -> discarded / interrupted    #
    # ------------------------------------------------------------------ #

    def test_estop_activating_during_evaluation_discards_result_and_marks_interrupted(self) -> None:
        clock = _ManualClock(100.0)
        estop_active = [False]
        logged_lines: List[str] = []

        class _MidEstopGenerator(CandidateTrajectoryGenerator):
            def evaluate_candidate(self, *args, **kwargs):
                res = super().evaluate_candidate(*args, **kwargs)
                # Trigger E-stop right after the first candidate evaluates
                estop_active[0] = True
                return res

        worker = ShadowEvaluationWorker(
            scan_provider=lambda: RawScanRecord(_make_full_clean_scan(), 99.9, 10),
            is_emergency_stop_active=lambda: estop_active[0],
            generator=_MidEstopGenerator(default_margin=0.05),
            clock=clock,
            log_sink=logged_lines.append,
        )

        res = worker.evaluate_once()
        self.assertEqual(res.status, ShadowEvaluationStatus.INTERRUPTED_BY_ESTOP)
        self.assertEqual(res.candidates, ())
        # Interrupted result MUST NOT be published as a valid completed result
        self.assertIsNone(worker.get_latest_result())
        self.assertEqual(worker.get_stats()["interrupted_estop_count"], 1)
        self.assertEqual(worker.get_stats()["completed_count"], 0)
        self.assertTrue(estop_active[0])
        self.assertEqual(len(logged_lines), 1)
        self.assertEqual(json.loads(logged_lines[0])["status"], "INTERRUPTED_BY_ESTOP")

    # ------------------------------------------------------------------ #
    # 9. Stale snapshot produces UNKNOWN_SPACE rather than clear          #
    # ------------------------------------------------------------------ #

    def test_stale_snapshot_evaluates_all_candidates_as_unknown_space(self) -> None:
        clock = _ManualClock(200.0)
        # Snapshot captured 3.0 seconds ago (> 1.5s LiDAR stale timeout)
        stale_record = RawScanRecord(
            raw_points=_make_full_clean_scan(),
            timestamp_monotonic=197.0,
            sequence_number=3,
        )
        worker = ShadowEvaluationWorker(scan_provider=lambda: stale_record, clock=clock)

        res = worker.evaluate_once()
        self.assertEqual(res.status, ShadowEvaluationStatus.COMPLETED)
        self.assertGreater(res.snapshot_age_s, 1.5)
        self.assertEqual(len(res.candidates), 3)
        for cand in res.candidates:
            self.assertEqual(cand.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE.value)
            self.assertFalse(cand.is_geometrically_clear)
            self.assertFalse(cand.validation_is_safe)

    # ------------------------------------------------------------------ #
    # 10. Insufficient coverage remains UNKNOWN_SPACE                     #
    # ------------------------------------------------------------------ #

    def test_insufficient_coverage_concentrated_points_remains_unknown_space(self) -> None:
        clock = _ManualClock(100.0)
        # 100 points concentrated in [0 deg, 5 deg] -> passes scalar count, fails coverage
        concentrated = tuple((15, i * 0.05, 3000.0) for i in range(100))
        record = RawScanRecord(
            raw_points=concentrated,
            timestamp_monotonic=99.9,
            sequence_number=4,
        )
        worker = ShadowEvaluationWorker(scan_provider=lambda: record, clock=clock)

        res = worker.evaluate_once()
        self.assertEqual(res.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(res.usable_point_count, 100)
        for cand in res.candidates:
            self.assertEqual(cand.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE.value)
            self.assertFalse(cand.is_geometrically_clear)
            self.assertFalse(cand.validation_is_safe)
            self.assertFalse(cand.coverage_is_covered)

    # ------------------------------------------------------------------ #
    # 11. Exceptions are contained                                        #
    # ------------------------------------------------------------------ #

    def test_evaluation_exceptions_are_contained_and_never_converted_to_clear(self) -> None:
        clock = _ManualClock(100.0)
        fail_flag = [True]

        def flaky_provider():
            if fail_flag[0]:
                raise RuntimeError("synthetic scan provider failure")
            return RawScanRecord(_make_full_clean_scan(), clock.now - 0.1, 2)

        worker = ShadowEvaluationWorker(scan_provider=flaky_provider, clock=clock)

        # Exception must NOT escape; returns ERROR with diagnostic message and no candidates
        err_res = worker.evaluate_once()
        self.assertEqual(err_res.status, ShadowEvaluationStatus.ERROR)
        self.assertEqual(err_res.candidates, ())
        self.assertIn("RuntimeError", err_res.error_message)
        self.assertIsNone(worker.get_latest_result())
        self.assertEqual(worker.get_stats()["error_count"], 1)

        # Worker recovers cleanly on subsequent valid scan
        fail_flag[0] = False
        clock.advance(1.5)
        ok_res = worker.evaluate_once()
        self.assertEqual(ok_res.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(worker.get_stats()["completed_count"], 1)

    # ------------------------------------------------------------------ #
    # 12. Logging failures contained + bounded rotating file logger       #
    # ------------------------------------------------------------------ #

    def test_logging_failures_are_contained_and_rotating_file_logs_jsonl(self) -> None:
        clock = _ManualClock(100.0)

        def broken_sink(_line: str) -> None:
            raise OSError("disk full simulation")

        with tempfile.TemporaryDirectory() as tmpdir:
            log_path = os.path.join(tmpdir, "shadow.jsonl")
            worker = ShadowEvaluationWorker(
                scan_provider=lambda: RawScanRecord(_make_full_clean_scan(), 99.9, 11),
                clock=clock,
                log_file_path=log_path,
                log_max_bytes=4096,
                log_backup_count=1,
                log_sink=broken_sink,
            )

            # Broken sink must NOT crash or fail the evaluation
            res = worker.evaluate_once()
            self.assertEqual(res.status, ShadowEvaluationStatus.COMPLETED)
            self.assertEqual(worker.get_stats()["log_error_count"], 1)
            self.assertIn("OSError", worker.get_stats()["last_log_error"])

            worker.stop(timeout_s=1.0)

            # Bounded rotating JSONL file still captured valid JSONL line
            self.assertTrue(os.path.exists(log_path))
            with open(log_path, "r", encoding="utf-8") as fh:
                lines = [ln.strip() for ln in fh if ln.strip()]
            self.assertEqual(len(lines), 1)
            parsed = json.loads(lines[0])
            self.assertEqual(parsed["sequence_number"], 11)
            self.assertTrue(parsed["shadow_only"])

    # ------------------------------------------------------------------ #
    # 13. Clean background thread shutdown                                #
    # ------------------------------------------------------------------ #

    def test_background_thread_runs_and_shuts_down_cleanly(self) -> None:
        shutdown_event = threading.Event()
        seq_box = [1]

        def provider():
            return RawScanRecord(_make_full_clean_scan(), time.monotonic(), seq_box[0])

        worker = ShadowEvaluationWorker(
            scan_provider=provider,
            min_interval_s=1.0,
            poll_interval_s=0.05,
            shutdown_event=shutdown_event,
        )

        self.assertTrue(worker.start())
        self.assertFalse(worker.start())  # Idempotent start
        self.assertTrue(worker.is_running)

        # Wait briefly for at least one completed Shadow cycle
        deadline = time.monotonic() + 3.0
        while worker.get_latest_result() is None and time.monotonic() < deadline:
            time.sleep(0.02)

        self.assertIsNotNone(worker.get_latest_result())
        self.assertEqual(worker.get_latest_result().status, ShadowEvaluationStatus.COMPLETED)

        t0 = time.monotonic()
        stopped = worker.stop(timeout_s=1.0)
        elapsed = time.monotonic() - t0
        self.assertTrue(stopped)
        self.assertFalse(worker.is_running)
        self.assertLess(elapsed, 1.0)

    # ------------------------------------------------------------------ #
    # 14. Immutability of results and nested candidate summaries          #
    # ------------------------------------------------------------------ #

    def test_results_and_records_are_strictly_immutable(self) -> None:
        clock = _ManualClock(100.0)
        record = RawScanRecord(_make_full_clean_scan(), 99.9, 5)
        worker = ShadowEvaluationWorker(scan_provider=lambda: record, clock=clock)
        res = worker.evaluate_once()

        with self.assertRaises(dataclasses.FrozenInstanceError):
            record.sequence_number = 999  # type: ignore[misc]
        with self.assertRaises(TypeError):
            record.raw_points[0] = (0, 0.0, 0.0)  # type: ignore[index]

        with self.assertRaises(dataclasses.FrozenInstanceError):
            res.shadow_only = False  # type: ignore[misc]
        with self.assertRaises(TypeError):
            res.candidates[0] = None  # type: ignore[index]
        with self.assertRaises(dataclasses.FrozenInstanceError):
            res.candidates[0].is_geometrically_clear = False  # type: ignore[misc]

    # ------------------------------------------------------------------ #
    # 15. Mandatory Shadow / provisional metadata invariants              #
    # ------------------------------------------------------------------ #

    def test_all_results_enforce_shadow_provisional_non_authorizing_metadata(self) -> None:
        # Constructor rejects attempts to flip any safety invariant flag
        for bad_kwargs in (
            {"shadow_only": False},
            {"is_provisional": False},
            {"turning_radius_verified": True},
            {"authorizes_movement": True},
        ):
            with self.subTest(bad_kwargs=bad_kwargs):
                with self.assertRaises(ValueError):
                    ShadowEvaluationResult(
                        status=ShadowEvaluationStatus.SKIPPED_NO_SCAN,
                        sequence_number=None,
                        snapshot_timestamp_monotonic=None,
                        snapshot_age_s=None,
                        evaluated_at_monotonic=100.0,
                        evaluation_duration_ms=0.0,
                        **bad_kwargs,
                    )

        # Non-COMPLETED status cannot carry candidate summaries
        dummy_cand = ShadowCandidateSummary(
            path_type="STRAIGHT_FORWARD",
            evaluation="GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS",
            is_geometrically_clear=True,
            validation_is_safe=True,
            coverage_is_covered=True,
            minimum_clearance_m=2.0,
            arc_length_m=0.4,
            turning_radius_m=None,
            reason="dummy",
        )
        with self.assertRaises(ValueError):
            ShadowEvaluationResult(
                status=ShadowEvaluationStatus.INTERRUPTED_BY_ESTOP,
                sequence_number=1,
                snapshot_timestamp_monotonic=99.9,
                snapshot_age_s=0.1,
                evaluated_at_monotonic=100.0,
                evaluation_duration_ms=1.0,
                candidates=(dummy_cand,),
            )

    # ------------------------------------------------------------------ #
    # 16. Forward-only candidates (no reverse candidate generated)        #
    # ------------------------------------------------------------------ #

    def test_only_forward_candidates_generated_and_no_reverse(self) -> None:
        clock = _ManualClock(100.0)
        worker = ShadowEvaluationWorker(
            scan_provider=lambda: RawScanRecord(_make_full_clean_scan(), 99.9, 6),
            clock=clock,
        )
        res = worker.evaluate_once()
        path_types = [c.path_type for c in res.candidates]
        self.assertEqual(
            path_types,
            [
                CandidatePathType.STRAIGHT_FORWARD.value,
                CandidatePathType.CURVING_LEFT.value,
                CandidatePathType.CURVING_RIGHT.value,
            ],
        )
        for pt in path_types:
            self.assertNotIn("REVERSE", pt.upper())
            self.assertNotIn("BACKWARD", pt.upper())

    # ------------------------------------------------------------------ #
    # 17. Static import audit: zero actuator/controller dependencies      #
    # ------------------------------------------------------------------ #

    def test_shadow_module_has_zero_actuator_or_controller_imports(self) -> None:
        module_path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "navigation",
            "shadow_evaluator.py",
        )
        with open(module_path, "r", encoding="utf-8") as fh:
            tree = ast.parse(fh.read(), filename=module_path)

        imported_names: List[str] = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    imported_names.append(alias.name)
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                imported_names.append(mod)
                for alias in node.names:
                    imported_names.append(f"{mod}.{alias.name}")

        forbidden_substrings = (
            "arduino",
            "ArduinoBridge",
            "navigation_controller",
            "NavigationController",
            "path_planner",
            "PathPlanner",
            "obstacle_detector",
            "ObstacleDetector",
            "web_visualizer",
            "WebVisualizer",
            "serial",
            "rplidar",
            "mqtt",
            "esp32",
        )
        for imp in imported_names:
            for forbidden in forbidden_substrings:
                self.assertNotIn(
                    forbidden.lower(),
                    imp.lower(),
                    f"Forbidden dependency '{forbidden}' found in import '{imp}'",
                )

    # ------------------------------------------------------------------ #
    # Phase 2.5.2.1.2 Lifecycle, Clock, Shutdown & Immutability Tests     #
    # ------------------------------------------------------------------ #

    def test_bounded_stop_timeout_keeps_handler_usable_and_closes_once_on_exit(self) -> None:
        """
        Tests requirements 1, 2, 3, and 4:
        - Worker still alive after bounded stop(timeout_s=0.05) returns False promptly.
        - RotatingFileHandler remains open & usable until the worker exits (zero log errors).
        - After eventual worker exit, handler closes EXACTLY ONCE (log_close_count == 1).
        - Repeated stop() calls are safe and never double-close the handler.
        """
        entered = threading.Event()
        release = threading.Event()

        class _SlowGenerator(CandidateTrajectoryGenerator):
            def evaluate_candidate(self, *args, **kwargs):
                entered.set()
                release.wait(timeout=2.0)
                return super().evaluate_candidate(*args, **kwargs)

        with tempfile.TemporaryDirectory() as tmpdir:
            log_path = os.path.join(tmpdir, "deferred_close.jsonl")
            worker = ShadowEvaluationWorker(
                scan_provider=lambda: RawScanRecord(_make_full_clean_scan(), time.monotonic(), 1),
                generator=_SlowGenerator(default_margin=0.05),
                log_file_path=log_path,
                poll_interval_s=0.02,
            )
            self.assertTrue(worker.start())
            self.assertTrue(entered.wait(timeout=2.0))

            # Bounded stop expires while worker is still inside evaluate_candidate
            t0 = time.monotonic()
            stopped = worker.stop(timeout_s=0.05)
            elapsed = time.monotonic() - t0
            self.assertFalse(stopped)
            self.assertLess(elapsed, 0.5)
            self.assertTrue(worker.is_running)
            # Handler MUST still be open (deferred close) so live worker can log cleanly
            self.assertFalse(worker.get_stats()["log_closed"])
            self.assertEqual(worker.get_stats()["log_close_count"], 0)

            # Release worker -> it detects shutdown, emits INTERRUPTED_BY_SHUTDOWN log, exits
            release.set()
            deadline = time.monotonic() + 2.0
            while worker.is_running and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertFalse(worker.is_running)

            # Deferred closure executed cleanly and exactly once with zero logging errors
            stats = worker.get_stats()
            self.assertTrue(stats["log_closed"])
            self.assertEqual(stats["log_close_count"], 1)
            self.assertEqual(stats["log_error_count"], 0)
            self.assertEqual(stats["interrupted_shutdown_count"], 1)

            # Repeated stop() calls are safe and idempotent (still closed exactly once)
            self.assertTrue(worker.stop(timeout_s=0.1))
            self.assertTrue(worker.stop(timeout_s=0.1))
            self.assertEqual(worker.get_stats()["log_close_count"], 1)

            # Verify JSONL interruption record was flushed to disk before closure
            with open(log_path, "r", encoding="utf-8") as fh:
                lines = [ln.strip() for ln in fh if ln.strip()]
            self.assertEqual(len(lines), 1)
            self.assertEqual(json.loads(lines[0])["status"], "INTERRUPTED_BY_SHUTDOWN")

    def test_starting_stopped_worker_refused_and_external_event_never_mutated(self) -> None:
        """
        Tests requirements 5 and 6:
        - Starting a stopped worker is refused (single-use stopped lifecycle).
        - External shutdown_event is strictly read-only: never cleared by start()
          and never set/mutated by stop().
        """
        # 6a. External event initially unset -> stop() must NOT set it
        ext_event = threading.Event()
        worker = ShadowEvaluationWorker(
            scan_provider=lambda: None,
            shutdown_event=ext_event,
            poll_interval_s=0.02,
        )
        self.assertTrue(worker.start())
        self.assertTrue(worker.stop(timeout_s=1.0))
        self.assertTrue(worker.is_stopped)
        self.assertFalse(ext_event.is_set(), "stop() must never mutate external shutdown_event")

        # 5. Restarting a stopped worker is refused
        self.assertFalse(worker.start())
        self.assertFalse(worker.is_running)

        # 6b. External event already set -> start() must refuse and NEVER clear it
        ext_set = threading.Event()
        ext_set.set()
        worker2 = ShadowEvaluationWorker(
            scan_provider=lambda: None,
            shutdown_event=ext_set,
        )
        self.assertFalse(worker2.start())
        self.assertTrue(ext_set.is_set(), "start() must never clear external shutdown_event")
        self.assertFalse(worker2.is_running)

    def test_estop_callback_exception_fails_closed(self) -> None:
        """Test requirement 7: E-stop callback exception fails closed as ERROR."""
        clock = _ManualClock(100.0)
        provider_calls = [0]

        def provider():
            provider_calls[0] += 1
            return RawScanRecord(_make_full_clean_scan(), 99.9, 1)

        def broken_estop() -> bool:
            raise RuntimeError("estop state unavailable")

        worker = ShadowEvaluationWorker(
            scan_provider=provider,
            is_emergency_stop_active=broken_estop,
            clock=clock,
        )
        res = worker.evaluate_once()
        self.assertEqual(res.status, ShadowEvaluationStatus.ERROR)
        self.assertEqual(res.candidates, ())
        self.assertIn("RuntimeError", res.error_message)
        self.assertEqual(provider_calls[0], 0)
        self.assertIsNone(worker.get_latest_result())

    def test_invalid_and_malformed_scan_records_fail_closed(self) -> None:
        """
        Test requirement 8: Malformed scan records from scan_provider never
        produce COMPLETED or geometrically-clear results.
        """
        bad_records = [
            "not_a_scan_record",
            (1, 2),                                        # Wrong tuple length
            (_make_full_clean_scan(), float("nan"), 1),    # NaN timestamp
            (_make_full_clean_scan(), float("inf"), 1),    # Inf timestamp
            (_make_full_clean_scan(), 99.9, -1),           # Negative sequence
            (_make_full_clean_scan(), 99.9, True),         # Bool sequence
            ([(15, 0.0)], 99.9, 1),                        # Malformed 2-element point
            ([{"q": 15}], 99.9, 1),                        # Malformed dict point
            ("raw_string_points", 99.9, 1),                # String instead of sequence of pts
        ]
        for idx, bad in enumerate(bad_records):
            with self.subTest(bad_idx=idx, bad=bad):
                clock = _ManualClock(100.0)
                worker = ShadowEvaluationWorker(scan_provider=lambda b=bad: b, clock=clock)
                res = worker.evaluate_once()
                self.assertEqual(res.status, ShadowEvaluationStatus.ERROR)
                self.assertEqual(res.candidates, ())
                self.assertIsNone(worker.get_latest_result())

    def test_clock_exceptions_and_non_finite_values_fail_closed(self) -> None:
        """
        Tests requirements 9 and 10:
        - Clock callback raising an exception fails closed as ERROR.
        - NaN, +inf, -inf, and bool clock values fail closed and never permit evaluation.
        """
        provider_calls = [0]

        def provider():
            provider_calls[0] += 1
            return RawScanRecord(_make_full_clean_scan(), 99.9, 1)

        # 9. Raising clock callback
        def broken_clock() -> float:
            raise OSError("monotonic clock failed")

        w_exc = ShadowEvaluationWorker(scan_provider=provider, clock=broken_clock)
        r_exc = w_exc.evaluate_once()
        self.assertEqual(r_exc.status, ShadowEvaluationStatus.ERROR)
        self.assertEqual(r_exc.candidates, ())
        self.assertIn("Clock callback error", r_exc.error_message)
        self.assertEqual(provider_calls[0], 0)
        self.assertIsNone(w_exc.get_latest_result())

        # 10. NaN, +inf, -inf, and bool clock readings
        for bad_t in (float("nan"), float("inf"), float("-inf"), True, "100.0"):
            with self.subTest(bad_t=bad_t):
                w_bad = ShadowEvaluationWorker(
                    scan_provider=provider,
                    clock=lambda t=bad_t: t,  # type: ignore[return-value]
                )
                r_bad = w_bad.evaluate_once()
                self.assertEqual(r_bad.status, ShadowEvaluationStatus.ERROR)
                self.assertEqual(r_bad.candidates, ())
                self.assertIn("Invalid non-finite clock reading", r_bad.error_message)
                self.assertEqual(provider_calls[0], 0)
                self.assertIsNone(w_bad.get_latest_result())

    def test_previous_completed_result_preserved_on_estop_interruption_and_error(self) -> None:
        """
        Tests requirements 11 and 12:
        - A previously completed result is preserved intact when a subsequent
          evaluation is interrupted by E-stop.
        - A previously completed result is preserved intact when a subsequent
          evaluation errors.
        """
        clock = _ManualClock(100.0)
        estop_active = [False]
        trigger_estop_mid = [False]
        trigger_error_mid = [False]
        seq_box = [1]

        class _ControlledGenerator(CandidateTrajectoryGenerator):
            def evaluate_candidate(self, *args, **kwargs):
                if trigger_error_mid[0]:
                    raise ValueError("simulated mid-cycle failure")
                res = super().evaluate_candidate(*args, **kwargs)
                if trigger_estop_mid[0]:
                    estop_active[0] = True
                return res

        worker = ShadowEvaluationWorker(
            scan_provider=lambda: RawScanRecord(
                _make_full_clean_scan(), clock.now - 0.1, seq_box[0]
            ),
            is_emergency_stop_active=lambda: estop_active[0],
            generator=_ControlledGenerator(default_margin=0.05),
            clock=clock,
        )

        # First cycle completes cleanly (seq=1)
        r1 = worker.evaluate_once()
        self.assertEqual(r1.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(r1.sequence_number, 1)
        self.assertIs(worker.get_latest_result(), r1)

        # 11. Second cycle (seq=2) interrupted mid-evaluation by E-stop -> r1 preserved!
        seq_box[0] = 2
        clock.advance(1.5)
        trigger_estop_mid[0] = True
        r2 = worker.evaluate_once()
        self.assertEqual(r2.status, ShadowEvaluationStatus.INTERRUPTED_BY_ESTOP)
        self.assertEqual(r2.candidates, ())
        self.assertIs(worker.get_latest_result(), r1)

        # 12. Third cycle (seq=3) raises mid-evaluation error -> r1 STILL preserved!
        estop_active[0] = False
        trigger_estop_mid[0] = False
        trigger_error_mid[0] = True
        seq_box[0] = 3
        clock.advance(1.5)
        r3 = worker.evaluate_once()
        self.assertEqual(r3.status, ShadowEvaluationStatus.ERROR)
        self.assertEqual(r3.candidates, ())
        self.assertIs(worker.get_latest_result(), r1)

    def test_raw_scan_record_deep_immutability_and_malformed_rejection(self) -> None:
        """
        Test requirement 13: Nested RawScanRecord list inputs are deep-frozen into
        tuples; caller mutation after construction cannot alter the record;
        malformed structures are rejected safely.
        """
        mutable_pts = [[15, 0.0, 3000.0], [15, 90.0, 2500.0]]
        rec = RawScanRecord(raw_points=mutable_pts, timestamp_monotonic=100.0, sequence_number=1)

        # Mutate caller's original lists aggressively after construction
        mutable_pts[0][2] = 0.0
        mutable_pts.append([15, 180.0, 100.0])

        # Record must remain completely unaffected and deeply tuple-typed
        self.assertIsInstance(rec.raw_points, tuple)
        self.assertEqual(len(rec.raw_points), 2)
        self.assertIsInstance(rec.raw_points[0], tuple)
        self.assertEqual(rec.raw_points[0], (15, 0.0, 3000.0))
        with self.assertRaises(TypeError):
            rec.raw_points[0][2] = 1.0  # type: ignore[index]

        # Malformed measurement structures raise ValueError
        for bad_pts in (
            "not_a_list",
            [(15, 0.0)],            # Too short
            [(15, 0.0, 1000.0, 9)], # Too long
            [({"q": 15}, 0.0, 1000.0)],  # Nested mutable dict
        ):
            with self.subTest(bad_pts=bad_pts):
                with self.assertRaises(ValueError):
                    RawScanRecord(raw_points=bad_pts, timestamp_monotonic=100.0, sequence_number=1)  # type: ignore[arg-type]

    def test_shutdown_before_evaluate_once_prevents_scan_provider_access(self) -> None:
        """
        Test requirement 14: Shutdown requested (via stop() or external
        shutdown_event) before evaluate_once() prevents scan_provider() access.
        """
        clock = _ManualClock(100.0)
        provider_calls = [0]

        def provider():
            provider_calls[0] += 1
            return RawScanRecord(_make_full_clean_scan(), 99.9, 1)

        # 14a. Internal stop() requested before evaluate_once()
        w1 = ShadowEvaluationWorker(scan_provider=provider, clock=clock)
        w1.stop(timeout_s=0.1)
        res1 = w1.evaluate_once()
        self.assertEqual(res1.status, ShadowEvaluationStatus.INTERRUPTED_BY_SHUTDOWN)
        self.assertEqual(res1.candidates, ())
        self.assertEqual(provider_calls[0], 0)
        self.assertIsNone(w1.get_latest_result())

        # 14b. External shutdown_event already set before evaluate_once()
        ext_shutdown = threading.Event()
        ext_shutdown.set()
        w2 = ShadowEvaluationWorker(
            scan_provider=provider,
            shutdown_event=ext_shutdown,
            clock=clock,
        )
        res2 = w2.evaluate_once()
        self.assertEqual(res2.status, ShadowEvaluationStatus.INTERRUPTED_BY_SHUTDOWN)
        self.assertEqual(res2.candidates, ())
        self.assertEqual(provider_calls[0], 0)
        self.assertIsNone(w2.get_latest_result())

    # ------------------------------------------------------------------ #
    # Phase 2.6.A (M4): Diagnostic Observability Regression Tests         #
    # ------------------------------------------------------------------ #

    def test_m4_jsonl_includes_backward_compatible_gap_and_filtering_diagnostics(self) -> None:
        """
        M4 regression: JSONL output preserves all existing fields while adding
        accurate uncovered-bearing, gap-endpoint, and filtering diagnostics
        without altering coverage decisions or safety invariants.
        """
        clock = _ManualClock(100.0)
        # 360-degree scan with a deliberate 20-degree gap between 30 deg and 50 deg
        # plus 1 near-field point (40mm) and 1 low-quality point (Q=5)
        raw_pts = tuple(
            [(15, float(a), 3000.0) for a in range(360) if not (30 < a < 50)]
            + [(15, 0.0, 40.0), (5, 10.0, 2000.0)]
        )
        record = RawScanRecord(
            raw_points=raw_pts,
            timestamp_monotonic=99.9,
            sequence_number=11,
        )
        logged: List[str] = []
        worker = ShadowEvaluationWorker(
            scan_provider=lambda: record,
            clock=clock,
            log_sink=logged.append,
        )
        res = worker.evaluate_once()

        self.assertEqual(res.status, ShadowEvaluationStatus.COMPLETED)
        self.assertTrue(res.shadow_only)
        self.assertTrue(res.is_provisional)
        self.assertFalse(res.turning_radius_verified)
        self.assertFalse(res.authorizes_movement)
        self.assertEqual(len(logged), 1)

        payload = json.loads(logged[0])

        # Existing backward-compatible top-level keys preserved
        for legacy_key in (
            "status", "sequence_number", "snapshot_timestamp_monotonic",
            "snapshot_age_s", "evaluated_at_monotonic", "evaluation_duration_ms",
            "usable_point_count", "total_raw_points", "candidates",
            "error_message", "shadow_only", "is_provisional",
            "turning_radius_verified", "authorizes_movement",
        ):
            self.assertIn(legacy_key, payload)

        # New top-level diagnostic fields accurately report the 30..50 deg gap & filtering
        self.assertAlmostEqual(payload["snapshot_max_angular_gap_deg"], 20.0, places=2)
        self.assertEqual(payload["snapshot_max_gap_endpoints_deg"], [30.0, 50.0])
        fstats = payload["filtering_stats"]
        self.assertIsNotNone(fstats)
        self.assertEqual(fstats["total_raw_points"], len(raw_pts))
        self.assertEqual(fstats["rejected_near_field"], 1)
        self.assertEqual(fstats["rejected_low_quality"], 1)

        # Candidate-level diagnostics pinpoint uncovered bearing & required envelope
        self.assertEqual(len(payload["candidates"]), 3)
        for cand in payload["candidates"]:
            self.assertEqual(cand["evaluation"], "UNKNOWN_SPACE")
            self.assertFalse(cand["is_geometrically_clear"])
            self.assertEqual(cand["first_uncovered_cause"], "ANGULAR_GAP")
            self.assertIsNotNone(cand["first_uncovered_point"])
            self.assertEqual(len(cand["first_uncovered_point"]), 2)
            self.assertIsNotNone(cand["first_uncovered_bearing_deg"])
            self.assertGreater(cand["first_uncovered_bearing_deg"], 30.0)
            self.assertLess(cand["first_uncovered_bearing_deg"], 50.0)
            self.assertIsNotNone(cand["required_bearing_min_deg"])
            self.assertIsNotNone(cand["required_bearing_max_deg"])
            self.assertAlmostEqual(cand["max_encountered_gap_deg"], 20.0, places=2)
            self.assertGreater(cand["angular_gap_count"], 0)

    def test_m4_wraparound_gap_endpoints_and_unavailable_diagnostics_not_invented(self) -> None:
        """M4 regression: wraparound seam gaps report [350.0, 10.0]; <2 rays report None."""
        clock = _ManualClock(200.0)
        wrap_pts = tuple((15, float(a), 3000.0) for a in range(10, 351))
        worker = ShadowEvaluationWorker(
            scan_provider=lambda: RawScanRecord(wrap_pts, 199.9, 1),
            clock=clock,
        )
        res = worker.evaluate_once()
        self.assertEqual(res.snapshot_max_gap_endpoints_deg, (350.0, 10.0))
        self.assertAlmostEqual(res.snapshot_max_angular_gap_deg, 20.0, places=2)

        # Single-ray scan has no gap endpoints -> must be None (never invented)
        worker_sparse = ShadowEvaluationWorker(
            scan_provider=lambda: RawScanRecord(((15, 0.0, 3000.0),), 199.9, 2),
            clock=clock,
        )
        res_sparse = worker_sparse.evaluate_once()
        self.assertIsNone(res_sparse.snapshot_max_gap_endpoints_deg)
        self.assertIsNotNone(res_sparse.filtering_stats)

        # Non-snapshot skipped result leaves diagnostic fields None
        worker_none = ShadowEvaluationWorker(scan_provider=lambda: None, clock=clock)
        res_none = worker_none.evaluate_once()
        self.assertIsNone(res_none.snapshot_max_angular_gap_deg)
        self.assertIsNone(res_none.snapshot_max_gap_endpoints_deg)
        self.assertIsNone(res_none.filtering_stats)


if __name__ == "__main__":
    unittest.main()
