"""
Offline unit & regression tests for CartMate Phase 2.6.B.1
`tools/lidar_diagnostic.py`.

Strictly offline: uses mocked measurement streams, mocked clocks, and mocked
RPLidar objects only. Zero serial device or hardware access.
"""

from __future__ import annotations

import argparse
import json
import os
import tempfile
import unittest
from typing import Any, Callable, Iterable, List, Optional, Tuple

from tools import lidar_diagnostic as diag


def _make_full_revolution_measures(
    n_points: int = 180,
    *,
    start_angle: float = 0.0,
    span_deg: float = 360.0,
    distance_mm: float = 1500.0,
    quality: int = 15,
    zero_sector: Optional[Tuple[float, float]] = None,
    first_new_scan: bool = True,
) -> List[Tuple[bool, int, float, float]]:
    """Generates a deterministic synthetic revolution of `(new_scan, q, a, d)` tuples."""
    step = span_deg / float(n_points)
    out: List[Tuple[bool, int, float, float]] = []
    for i in range(n_points):
        angle = (start_angle + i * step) % 360.0
        dist = distance_mm
        q = quality
        if zero_sector is not None and zero_sector[0] <= angle < zero_sector[1]:
            dist = 0.0
            q = 0
        out.append((first_new_scan if i == 0 else False, q, angle, dist))
    return out


class FakeSerial:
    def __init__(self, *, dtr_exc: Optional[Exception] = None) -> None:
        self.flush_calls = 0
        self.dtr_calls: List[bool] = []
        self.dtr_exc = dtr_exc

    def flushInput(self) -> None:
        self.flush_calls += 1

    def setDTR(self, value: bool) -> None:
        self.dtr_calls.append(bool(value))
        if self.dtr_exc is not None:
            raise self.dtr_exc


class FakeRPLidar:
    def __init__(
        self,
        measures: Iterable[Tuple[Any, Any, Any, Any]],
        *,
        stop_exc: Optional[Exception] = None,
        stop_motor_exc: Optional[Exception] = None,
        disconnect_exc: Optional[Exception] = None,
        dtr_exc: Optional[Exception] = None,
        has_serial: bool = True,
    ) -> None:
        self._measures = measures
        self._serial = FakeSerial(dtr_exc=dtr_exc) if has_serial else None
        self.stop_exc = stop_exc
        self.stop_motor_exc = stop_motor_exc
        self.disconnect_exc = disconnect_exc
        self.call_order: List[str] = []
        self.iter_kwargs: dict = {}

    def iter_measures(self, scan_type: str = "normal", max_buf_meas: int = 3000):
        self.iter_kwargs = {"scan_type": scan_type, "max_buf_meas": max_buf_meas}
        return iter(self._measures)

    def stop(self) -> None:
        self.call_order.append("stop")
        if self.stop_exc is not None:
            raise self.stop_exc

    def stop_motor(self) -> None:
        self.call_order.append("stop_motor")
        if self.stop_motor_exc is not None:
            raise self.stop_motor_exc

    def disconnect(self) -> None:
        self.call_order.append("disconnect")
        if self.disconnect_exc is not None:
            raise self.disconnect_exc


class SequenceClock:
    """Deterministic monotonic clock advancing through an explicit timeline."""

    def __init__(self, times: Iterable[float], fallback_step: float = 0.001) -> None:
        self._times = list(times)
        self._idx = 0
        self._last = self._times[0] if self._times else 0.0
        self._fallback_step = fallback_step

    def __call__(self) -> float:
        if self._idx < len(self._times):
            val = self._times[self._idx]
            self._idx += 1
            self._last = val
            return val
        self._last += self._fallback_step
        return self._last


class TestLidarDiagnosticUtility(unittest.TestCase):
    def setUp(self) -> None:
        self._tmpdir = tempfile.TemporaryDirectory()
        self.report_json = os.path.join(self._tmpdir.name, "report.json")
        self.raw_csv = os.path.join(self._tmpdir.name, "raw.csv")
        self.rev_csv = os.path.join(self._tmpdir.name, "revs.csv")

    def tearDown(self) -> None:
        self._tmpdir.cleanup()

    def _make_args(
        self,
        *,
        mode: str = "normal",
        target_revolutions: int = 2,
        max_duration_s: float = 45.0,
        raw_csv: Optional[str] = None,
        rev_csv: Optional[str] = None,
    ) -> argparse.Namespace:
        return argparse.Namespace(
            confirm_stationary_capture=True,
            port="/dev/null-mock",
            baudrate=115200,
            mode=mode,
            target_revolutions=target_revolutions,
            max_duration_s=max_duration_s,
            max_buf_bytes=6000,
            report_json=self.report_json,
            raw_csv=self.raw_csv if raw_csv is None else raw_csv,
            rev_csv=self.rev_csv if rev_csv is None else rev_csv,
        )

    def _load_report(self) -> dict:
        with open(self.report_json, "r", encoding="utf-8") as f:
            return json.load(f)

    # ------------------------------------------------------------------
    # 1 & 2. Pre-sync discard and first synchronization boundary
    # ------------------------------------------------------------------
    def test_pre_sync_measurements_discarded_and_timing_starts_at_first_sync(self) -> None:
        # 50 unsynchronized pre-sync samples (even covering 360 deg) MUST be discarded
        # and MUST NOT be counted as a revolution.
        pre_sync = _make_full_revolution_measures(
            n_points=50, first_new_scan=False, distance_mm=999.0, quality=30
        )
        rev1 = _make_full_revolution_measures(n_points=180, first_new_scan=True)
        # Closing boundary for rev1 (starts rev2, triggers target_revolutions=1 break)
        closing_boundary = [(True, 15, 0.0, 1500.0)]

        stream = pre_sync + rev1 + closing_boundary
        # Timeline:
        # t_capture_start = 100.0 (includes 5.0 s spin-up delay before first sync!)
        # pre_sync samples at 100.5 .. 104.5
        # first new_scan=True at 105.0 -> rev1 runs 105.0 .. 105.15 (duration 0.15 s!)
        times = [100.0]
        times.extend(100.5 + i * 0.05 for i in range(len(pre_sync)))
        times.extend(105.0 + i * (0.15 / len(rev1)) for i in range(len(rev1)))
        times.append(105.15)  # closing new_scan=True
        times.append(105.16)  # t_capture_end

        fake_lidar = FakeRPLidar(stream)
        args = self._make_args(target_revolutions=1)
        rc = diag.run_stationary_capture(
            args,
            lidar_factory=lambda *a, **kw: fake_lidar,
            clock=SequenceClock(times),
        )
        self.assertEqual(rc, 0)
        report = self._load_report()

        self.assertEqual(report["pre_sync_discarded_measurements"], 50)
        self.assertEqual(report["captured_total_revolutions"], 1)
        self.assertEqual(report["captured_complete_revolutions"], 1)
        self.assertEqual(report["stop_reason"], "target_revolutions_reached")

        # Revolution 1 timing started at first sync (105.0), NOT t_capture_start (100.0)
        rev_summary = report["revolutions"][0]
        self.assertAlmostEqual(rev_summary["timestamp_start_monotonic"], 105.0, places=3)
        self.assertAlmostEqual(rev_summary["timestamp_end_monotonic"], 105.15, places=3)
        self.assertAlmostEqual(rev_summary["duration_s"], 0.15, places=3)
        self.assertTrue(rev_summary["started_at_sync"])
        self.assertTrue(rev_summary["ended_at_sync"])
        self.assertTrue(rev_summary["is_complete_revolution"])

        # Population reconciliation: all_observed == pre_sync + complete + incomplete
        pops = report["measurement_populations"]
        self.assertEqual(
            pops["all_observed_measurements"]["total_raw_measurements"],
            pops["pre_sync_measurements"]["total_raw_measurements"]
            + pops["complete_revolutions_measurements"]["total_raw_measurements"]
            + pops["incomplete_revolutions_measurements"]["total_raw_measurements"],
        )
        self.assertEqual(pops["pre_sync_measurements"]["total_raw_measurements"], 50)
        self.assertEqual(pops["complete_revolutions_measurements"]["total_raw_measurements"], 180)
        self.assertEqual(pops["incomplete_revolutions_measurements"]["total_raw_measurements"], 0)

    # ------------------------------------------------------------------
    # 3. Startup partial revolution
    # ------------------------------------------------------------------
    def test_startup_partial_revolution_rejected_even_with_over_60_points(self) -> None:
        # 90 measurements covering only 0..178 deg -> used to pass old `>= 60` heuristic!
        startup_partial = _make_full_revolution_measures(
            n_points=90, start_angle=0.0, span_deg=180.0, first_new_scan=True
        )
        rev2_complete = _make_full_revolution_measures(n_points=180, first_new_scan=True)
        closing = [(True, 15, 0.0, 1500.0)]

        times = [10.0]
        times.extend(10.1 + i * (0.12 / 90) for i in range(90))
        times.extend(10.22 + i * (0.14 / 180) for i in range(180))
        times.append(10.36)
        times.append(10.37)

        fake_lidar = FakeRPLidar(startup_partial + rev2_complete + closing)
        args = self._make_args(target_revolutions=1)
        diag.run_stationary_capture(
            args,
            lidar_factory=lambda *a, **kw: fake_lidar,
            clock=SequenceClock(times),
        )
        report = self._load_report()

        self.assertEqual(report["captured_total_revolutions"], 2)
        self.assertEqual(report["captured_complete_revolutions"], 1)
        self.assertEqual(report["captured_incomplete_revolutions"], 1)
        self.assertEqual(report["startup_partial_revolutions"], [1])

        r1 = report["revolutions"][0]
        self.assertFalse(r1["is_complete_revolution"])
        self.assertTrue(r1["is_startup_partial"])
        self.assertEqual(r1["classification"], "startup_partial")
        self.assertIn("below_min_measurement_count", r1["rejection_reasons"])
        self.assertIn("insufficient_angular_span", r1["rejection_reasons"])
        self.assertIn("excessive_angular_gap", r1["rejection_reasons"])

        r2 = report["revolutions"][1]
        self.assertTrue(r2["is_complete_revolution"])
        self.assertEqual(r2["classification"], "complete")

    # ------------------------------------------------------------------
    # 4. Complete revolution acceptance (including zero-return doorway sector)
    # ------------------------------------------------------------------
    def test_complete_revolution_accepted_with_zero_return_open_sector(self) -> None:
        # 200 slots across 360 deg with a 40-deg open doorway returning distance==0
        records = [
            diag.classify_raw_measurement(q, a, d)
            for _, q, a, d in _make_full_revolution_measures(
                n_points=200, zero_sector=(90.0, 130.0)
            )
        ]
        summary = diag.summarize_revolution(
            rev_index=1,
            t_start=50.0,
            t_end=50.14,  # ~7.14 Hz
            records=records,
            started_at_sync=True,
            ended_at_sync=True,
        )
        self.assertTrue(summary["is_complete_revolution"])
        self.assertEqual(summary["classification"], "complete")
        self.assertEqual(summary["rejection_reasons"], [])
        self.assertGreater(summary["zero_distance_count"], 0)
        self.assertGreaterEqual(summary["angular_span_deg"], 355.0)
        self.assertLessEqual(summary["all_valid_max_angular_gap_deg"], 5.0)
        # Positive-only gap still reports the 40-deg open doorway accurately
        self.assertGreaterEqual(summary["max_angular_gap_deg"], 38.0)

    # ------------------------------------------------------------------
    # 5. Incomplete revolution rejection across every criterion
    # ------------------------------------------------------------------
    def test_incomplete_revolution_rejected_for_span_gap_count_duration_and_sync(self) -> None:
        # (a) 160 measurements packed into [0, 180) deg (passes count, fails span & gap)
        half_arc_records = [
            diag.classify_raw_measurement(q, a, d)
            for _, q, a, d in _make_full_revolution_measures(n_points=160, span_deg=180.0)
        ]
        s_half = diag.summarize_revolution(
            rev_index=5, t_start=1.0, t_end=1.15, records=half_arc_records
        )
        self.assertFalse(s_half["is_complete_revolution"])
        self.assertEqual(s_half["classification"], "incomplete")
        self.assertIn("insufficient_angular_span", s_half["rejection_reasons"])
        self.assertIn("excessive_angular_gap", s_half["rejection_reasons"])

        # (b) Only 80 measurements spanning 360 deg (passes span & gap, fails min count)
        sparse_records = [
            diag.classify_raw_measurement(q, a, d)
            for _, q, a, d in _make_full_revolution_measures(n_points=80, span_deg=360.0)
        ]
        s_sparse = diag.summarize_revolution(
            rev_index=5, t_start=1.0, t_end=1.15, records=sparse_records
        )
        self.assertFalse(s_sparse["is_complete_revolution"])
        self.assertIn("below_min_measurement_count", s_sparse["rejection_reasons"])

        # (c) Duration too short (< 0.05 s)
        full_records = [
            diag.classify_raw_measurement(q, a, d)
            for _, q, a, d in _make_full_revolution_measures(n_points=180)
        ]
        s_short = diag.summarize_revolution(
            rev_index=5, t_start=1.0, t_end=1.01, records=full_records
        )
        self.assertFalse(s_short["is_complete_revolution"])
        self.assertIn("duration_too_short", s_short["rejection_reasons"])

        # (d) Duration too long (> 0.50 s, e.g. merged revolutions or stall)
        s_long = diag.summarize_revolution(
            rev_index=5, t_start=1.0, t_end=1.80, records=full_records
        )
        self.assertFalse(s_long["is_complete_revolution"])
        self.assertIn("duration_too_long", s_long["rejection_reasons"])

        # (e) Zero positive returns (all distance==0)
        all_zero_records = [
            diag.classify_raw_measurement(0, i * 2.0, 0.0) for i in range(180)
        ]
        s_zero = diag.summarize_revolution(
            rev_index=5, t_start=1.0, t_end=1.15, records=all_zero_records
        )
        self.assertFalse(s_zero["is_complete_revolution"])
        self.assertIn("no_positive_returns", s_zero["rejection_reasons"])

        # (f) Missing closing sync boundary
        s_unsync = diag.summarize_revolution(
            rev_index=5, t_start=1.0, t_end=1.15, records=full_records, ended_at_sync=False
        )
        self.assertFalse(s_unsync["is_complete_revolution"])
        self.assertEqual(s_unsync["classification"], "trailing_incomplete")
        self.assertIn("missing_closing_sync_boundary", s_unsync["rejection_reasons"])

    # ------------------------------------------------------------------
    # 6. Mid-capture interrupted / truncated revolution
    # ------------------------------------------------------------------
    def test_mid_capture_truncated_and_interrupted_revolutions_rejected(self) -> None:
        rev1 = _make_full_revolution_measures(n_points=180, first_new_scan=True)
        rev2 = _make_full_revolution_measures(n_points=180, first_new_scan=True)
        # Rev 3 simulates rplidar.py silent buffer-overflow reset at 210 deg (130 pts >= 60!)
        rev3_truncated = _make_full_revolution_measures(
            n_points=130, span_deg=210.0, first_new_scan=True
        )
        rev4 = _make_full_revolution_measures(n_points=180, first_new_scan=True)
        closing = [(True, 15, 0.0, 1500.0)]

        times = [0.0]
        t = 1.0
        for block, dur in ((rev1, 0.14), (rev2, 0.14), (rev3_truncated, 0.09), (rev4, 0.14)):
            step = dur / len(block)
            times.extend(t + i * step for i in range(len(block)))
            t += dur
        times.append(t)
        times.append(t + 0.01)

        fake_lidar = FakeRPLidar(rev1 + rev2 + rev3_truncated + rev4 + closing)
        args = self._make_args(target_revolutions=3)
        diag.run_stationary_capture(
            args,
            lidar_factory=lambda *a, **kw: fake_lidar,
            clock=SequenceClock(times),
        )
        report = self._load_report()

        self.assertEqual(report["captured_total_revolutions"], 4)
        self.assertEqual(report["captured_complete_revolutions"], 3)
        self.assertEqual(report["captured_incomplete_revolutions"], 1)
        self.assertEqual(report["incomplete_revolution_breakdown"]["incomplete"], 1)

        r3 = report["revolutions"][2]
        self.assertEqual(r3["revolution_index"], 3)
        self.assertFalse(r3["is_complete_revolution"])
        self.assertEqual(r3["classification"], "incomplete")
        self.assertIn("insufficient_angular_span", r3["rejection_reasons"])

    # ------------------------------------------------------------------
    # 7 & 8. Trailing incomplete revolution & histogram population consistency
    # ------------------------------------------------------------------
    def test_trailing_incomplete_and_histogram_population_strictly_complete_only(self) -> None:
        # Pre-sync places points in [0, 5) deg with quality=60
        pre_sync = [(False, 60, 2.0, 1000.0) for _ in range(10)]
        # Startup partial (rev 1) places 70 points in [0, 100) deg with quality=50
        startup_partial = _make_full_revolution_measures(
            n_points=70, start_angle=0.0, span_deg=100.0, quality=50, first_new_scan=True
        )
        # Complete rev (rev 2): 180 points across 360 deg, quality=20,
        # with [10, 15) deg forced to distance==0 so bin 2 has 0 positive returns!
        rev_complete = _make_full_revolution_measures(
            n_points=180,
            start_angle=0.0,
            span_deg=360.0,
            quality=20,
            zero_sector=(10.0, 15.0),
            first_new_scan=True,
        )
        # Trailing incomplete (rev 3): 40 points in [10, 15) deg with quality=40, NO closing sync!
        # If histogram leaked trailing samples, bin [10, 15) would falsely look populated!
        trailing = [
            (True if i == 0 else False, 40, 12.0, 1200.0)
            for i in range(40)
        ]

        times = [0.0]
        t = 1.0
        for block, dur in (
            (pre_sync, 0.02),
            (startup_partial, 0.08),
            (rev_complete, 0.15),
            (trailing, 0.04),
        ):
            step = dur / len(block)
            times.extend(t + i * step for i in range(len(block)))
            t += dur
        times.append(t + 0.01)

        fake_lidar = FakeRPLidar(pre_sync + startup_partial + rev_complete + trailing)
        args = self._make_args(target_revolutions=5)
        diag.run_stationary_capture(
            args,
            lidar_factory=lambda *a, **kw: fake_lidar,
            clock=SequenceClock(times),
        )
        report = self._load_report()

        self.assertEqual(report["pre_sync_discarded_measurements"], 10)
        self.assertEqual(report["captured_complete_revolutions"], 1)
        self.assertEqual(report["captured_incomplete_revolutions"], 2)
        self.assertEqual(report["incomplete_revolution_breakdown"]["startup_partial"], 1)
        self.assertEqual(report["incomplete_revolution_breakdown"]["trailing_incomplete"], 1)

        # Histogram MUST strictly represent complete revolutions only:
        # Bin [10, 15) (index 2) must have 0 positive returns despite trailing & startup points!
        self.assertEqual(report["angular_histogram_5deg_population"], "complete_revolutions_only")
        bin_10_15 = report["angular_histogram_5deg"][2]
        self.assertEqual(bin_10_15["bin_start_deg"], 10.0)
        self.assertEqual(bin_10_15["positive_count"], 0)
        self.assertGreater(bin_10_15["zero_distance_count"], 0)

        # Sum of histogram bins MUST equal complete-revolution positive + zero counts
        pops = report["measurement_populations"]
        cmp_pop = pops["complete_revolutions_measurements"]
        hist_pos_sum = sum(b["positive_count"] for b in report["angular_histogram_5deg"])
        hist_zero_sum = sum(b["zero_distance_count"] for b in report["angular_histogram_5deg"])
        self.assertEqual(hist_pos_sum, cmp_pop["positive_distance_measurements"])
        self.assertEqual(hist_zero_sum, cmp_pop["zero_distance_no_return_measurements"])

        # Quality distribution MUST reflect ONLY complete revolutions (quality == 20, never 40/50/60)
        qdist = report["quality_distribution"]
        self.assertEqual(qdist["population"], "complete_revolutions_only")
        self.assertEqual(qdist["min"], 20)
        self.assertEqual(qdist["max"], 20)
        self.assertEqual(qdist["count"], cmp_pop["positive_distance_measurements"])

        # Exact total reconciliation across all 4 populations
        self.assertEqual(pops["all_observed_measurements"]["total_raw_measurements"], 300)
        self.assertEqual(
            pops["pre_sync_measurements"]["total_raw_measurements"]
            + pops["complete_revolutions_measurements"]["total_raw_measurements"]
            + pops["incomplete_revolutions_measurements"]["total_raw_measurements"],
            300,
        )

    # ------------------------------------------------------------------
    # 9. Duration check enforced on EVERY iteration (even without new_scan)
    # ------------------------------------------------------------------
    def test_max_duration_checked_on_every_iteration_without_new_scan(self) -> None:
        # Stream never sends another new_scan=True after sample 0.
        # Old code only checked max_duration_s inside `if new_scan:`, so it would
        # consume all 500 samples instead of stopping at max_duration_s=1.0!
        def endless_no_new_scan():
            yield (True, 15, 0.0, 1500.0)
            for i in range(1, 500):
                yield (False, 15, (i * 1.0) % 360.0, 1500.0)

        # Clock advances 0.25 s per yielded sample -> hits 1.0 s on the 5th sample!
        times = [0.0] + [0.25 * i for i in range(1, 50)]
        fake_lidar = FakeRPLidar(endless_no_new_scan())
        args = self._make_args(target_revolutions=10, max_duration_s=1.0)

        diag.run_stationary_capture(
            args,
            lidar_factory=lambda *a, **kw: fake_lidar,
            clock=SequenceClock(times),
        )
        report = self._load_report()

        self.assertEqual(report["stop_reason"], "max_duration_reached")
        # Stopped at sample index 3 (t=1.0 >= 1.0), NOT after 500 samples!
        self.assertEqual(
            report["measurement_populations"]["all_observed_measurements"]["total_raw_measurements"],
            3,
        )
        self.assertEqual(report["captured_complete_revolutions"], 0)
        self.assertEqual(report["incomplete_revolution_breakdown"]["trailing_incomplete"], 1)

    # ------------------------------------------------------------------
    # 10, 11, 12, 13. Cleanup failure resilience & A1 DTR fallback
    # ------------------------------------------------------------------
    def test_cleanup_after_scan_stop_failure_still_stops_motor_and_disconnects(self) -> None:
        fake_lidar = FakeRPLidar([], stop_exc=RuntimeError("scan stop failed"))
        cleanup = diag._cleanup_lidar(fake_lidar)

        self.assertEqual(fake_lidar.call_order, ["stop", "stop_motor", "disconnect"])
        self.assertTrue(cleanup["scan_stop_attempted"])
        self.assertFalse(cleanup["scan_stop_ok"])
        self.assertTrue(cleanup["motor_stop_attempted"])
        self.assertTrue(cleanup["motor_stop_ok"])
        self.assertFalse(cleanup["a1_dtr_fallback_attempted"])
        self.assertTrue(cleanup["disconnect_attempted"])
        self.assertTrue(cleanup["disconnect_ok"])
        self.assertEqual([e["step"] for e in cleanup["errors"]], ["stop"])

    def test_cleanup_after_motor_stop_failure_attempts_a1_dtr_fallback_and_disconnects(self) -> None:
        fake_lidar = FakeRPLidar([], stop_motor_exc=OSError("A2 _set_pwm failed"))
        cleanup = diag._cleanup_lidar(fake_lidar)

        self.assertEqual(fake_lidar.call_order, ["stop", "stop_motor", "disconnect"])
        self.assertTrue(cleanup["scan_stop_ok"])
        self.assertTrue(cleanup["motor_stop_attempted"])
        self.assertFalse(cleanup["motor_stop_ok"])
        self.assertTrue(cleanup["a1_dtr_fallback_attempted"])
        self.assertTrue(cleanup["a1_dtr_fallback_ok"])
        self.assertEqual(fake_lidar._serial.dtr_calls, [True])
        self.assertTrue(cleanup["disconnect_attempted"])
        self.assertTrue(cleanup["disconnect_ok"])
        self.assertEqual([e["step"] for e in cleanup["errors"]], ["stop_motor"])

    def test_disconnect_still_attempted_when_all_prior_cleanup_steps_fail(self) -> None:
        fake_lidar = FakeRPLidar(
            [],
            stop_exc=RuntimeError("stop err"),
            stop_motor_exc=RuntimeError("motor err"),
            dtr_exc=OSError("dtr err"),
            disconnect_exc=OSError("disconnect err"),
        )
        cleanup = diag._cleanup_lidar(fake_lidar)

        self.assertEqual(fake_lidar.call_order, ["stop", "stop_motor", "disconnect"])
        self.assertEqual(fake_lidar._serial.dtr_calls, [True])
        self.assertTrue(cleanup["a1_dtr_fallback_attempted"])
        self.assertFalse(cleanup["a1_dtr_fallback_ok"])
        self.assertTrue(cleanup["disconnect_attempted"])
        self.assertFalse(cleanup["disconnect_ok"])
        self.assertEqual(
            [e["step"] for e in cleanup["errors"]],
            ["stop", "stop_motor", "a1_dtr_fallback", "disconnect"],
        )

    # ------------------------------------------------------------------
    # 14. Original capture exception preserved (in report AND re-raised)
    # ------------------------------------------------------------------
    def test_original_capture_exception_preserved_despite_cleanup_failures(self) -> None:
        original_error = RuntimeError("Check bit not equal to 1")

        def failing_stream():
            for sample in _make_full_revolution_measures(n_points=50, first_new_scan=True):
                yield sample
            raise original_error

        fake_lidar = FakeRPLidar(
            failing_stream(),
            stop_exc=OSError("stop failed after crash"),
            stop_motor_exc=OSError("stop_motor failed after crash"),
            disconnect_exc=OSError("disconnect failed after crash"),
        )
        args = self._make_args(target_revolutions=5)
        times = [0.0] + [0.01 * i for i in range(1, 100)]

        with self.assertRaises(RuntimeError) as ctx:
            diag.run_stationary_capture(
                args,
                lidar_factory=lambda *a, **kw: fake_lidar,
                clock=SequenceClock(times),
            )

        # Exact original capture exception preserved (never masked by cleanup errors)
        self.assertIs(ctx.exception, original_error)

        # Cleanup ran full chain including A1 DTR fallback and disconnect
        self.assertEqual(fake_lidar.call_order, ["stop", "stop_motor", "disconnect"])
        self.assertEqual(fake_lidar._serial.dtr_calls, [True])

        # Written report preserves original capture exception, cleanup errors, and interrupted rev
        report = self._load_report()
        self.assertEqual(report["stop_reason"], "capture_exception")
        self.assertEqual(report["capture_exception"]["type"], "RuntimeError")
        self.assertEqual(report["capture_exception"]["message"], "Check bit not equal to 1")
        self.assertTrue(report["cleanup_status"]["a1_dtr_fallback_attempted"])
        self.assertTrue(report["cleanup_status"]["a1_dtr_fallback_ok"])
        self.assertTrue(report["cleanup_status"]["disconnect_attempted"])
        self.assertEqual(
            [e["step"] for e in report["cleanup_status"]["errors"]],
            ["stop", "stop_motor", "disconnect"],
        )
        self.assertEqual(report["incomplete_revolution_breakdown"]["interrupted_incomplete"], 1)
        self.assertEqual(report["captured_complete_revolutions"], 0)

    # ------------------------------------------------------------------
    # 15. Express mode disabled / CLI safety guardrails
    # ------------------------------------------------------------------
    def test_express_mode_rejected_and_confirm_flag_required(self) -> None:
        # Missing --confirm-stationary-capture -> refused cleanly
        self.assertEqual(diag.main([]), 2)

        # Express mode -> refused cleanly on CLI
        self.assertEqual(
            diag.main(["--confirm-stationary-capture", "--mode", "express"]),
            2,
        )

        # Express mode -> rejected programmatically before touching lidar_factory
        called = False

        def forbidden_factory(*a, **kw):
            nonlocal called
            called = True
            raise AssertionError("lidar_factory must not be called for unsupported mode")

        args = self._make_args(mode="express")
        with self.assertRaises(ValueError):
            diag.run_stationary_capture(args, lidar_factory=forbidden_factory)
        self.assertFalse(called)
        self.assertFalse(os.path.exists(self.report_json))
        self.assertFalse(os.path.exists(self.raw_csv))
        self.assertFalse(os.path.exists(self.rev_csv))

    # ------------------------------------------------------------------
    # Fix 1 additional coverage: first measurement already has new_scan=True
    # ------------------------------------------------------------------
    def test_first_measurement_already_synced_starts_revolution_1_with_zero_pre_sync(self) -> None:
        rev1 = _make_full_revolution_measures(n_points=180, first_new_scan=True)
        closing = [(True, 15, 0.0, 1500.0)]

        times = [20.0]
        times.extend(20.05 + i * (0.14 / len(rev1)) for i in range(len(rev1)))
        times.append(20.19)
        times.append(20.20)

        fake_lidar = FakeRPLidar(rev1 + closing)
        args = self._make_args(target_revolutions=1)
        rc = diag.run_stationary_capture(
            args,
            lidar_factory=lambda *a, **kw: fake_lidar,
            clock=SequenceClock(times),
        )
        self.assertEqual(rc, 0)
        report = self._load_report()

        self.assertEqual(report["pre_sync_discarded_measurements"], 0)
        self.assertEqual(report["captured_total_revolutions"], 1)
        self.assertEqual(report["captured_complete_revolutions"], 1)
        r1 = report["revolutions"][0]
        self.assertEqual(r1["revolution_index"], 1)
        self.assertEqual(r1["total_measurements"], 180)
        self.assertAlmostEqual(r1["timestamp_start_monotonic"], 20.05, places=3)
        self.assertAlmostEqual(r1["timestamp_end_monotonic"], 20.19, places=3)
        self.assertAlmostEqual(r1["duration_s"], 0.14, places=3)
        self.assertEqual(
            report["measurement_populations"]["all_observed_measurements"]["total_raw_measurements"],
            180,
        )

    # ------------------------------------------------------------------
    # Fix 2 additional coverage: concentrated sector, 359/0 wrap-around gap,
    # too few valid angles (with >= 120 raw), missing opening sync
    # ------------------------------------------------------------------
    def test_concentrated_sector_wrap_around_gap_valid_angles_and_opening_sync(self) -> None:
        # (a) 150 points concentrated inside a small 30-degree sector [10, 40)
        concentrated = [
            diag.classify_raw_measurement(15, 10.0 + i * (30.0 / 150.0), 1500.0)
            for i in range(150)
        ]
        s_conc = diag.summarize_revolution(
            rev_index=4, t_start=1.0, t_end=1.14, records=concentrated
        )
        self.assertFalse(s_conc["is_complete_revolution"])
        self.assertEqual(s_conc["classification"], "incomplete")
        self.assertGreater(s_conc["all_valid_max_angular_gap_deg"], 320.0)
        self.assertLess(s_conc["angular_span_deg"], 40.0)
        self.assertIn("insufficient_angular_span", s_conc["rejection_reasons"])
        self.assertIn("excessive_angular_gap", s_conc["rejection_reasons"])

        # (b) 180 points covering [40, 320] deg -> 80-deg circular gap across 359 -> 0 deg!
        wrap_gap_records = [
            diag.classify_raw_measurement(15, 40.0 + i * (280.0 / 179.0), 1500.0)
            for i in range(180)
        ]
        s_wrap = diag.summarize_revolution(
            rev_index=4, t_start=1.0, t_end=1.14, records=wrap_gap_records
        )
        self.assertFalse(s_wrap["is_complete_revolution"])
        self.assertAlmostEqual(s_wrap["all_valid_max_angular_gap_deg"], 80.0, places=1)
        self.assertAlmostEqual(s_wrap["angular_span_deg"], 280.0, places=1)
        self.assertEqual(s_wrap["all_valid_max_gap_endpoints_deg"], [320.0, 40.0])
        self.assertIn("insufficient_angular_span", s_wrap["rejection_reasons"])
        self.assertIn("excessive_angular_gap", s_wrap["rejection_reasons"])

        # (c) 130 raw measurements (>= 120), but 20 are INVALID -> only 110 valid angles (< 120)
        valid_110 = [
            diag.classify_raw_measurement(15, i * (360.0 / 110.0), 1500.0)
            for i in range(110)
        ]
        invalid_20 = [
            diag.classify_raw_measurement(15, float("nan"), 1500.0)
            for _ in range(20)
        ]
        s_val = diag.summarize_revolution(
            rev_index=4, t_start=1.0, t_end=1.14, records=valid_110 + invalid_20
        )
        self.assertFalse(s_val["is_complete_revolution"])
        self.assertEqual(s_val["total_measurements"], 130)
        self.assertEqual(s_val["valid_angle_count"], 110)
        self.assertNotIn("below_min_measurement_count", s_val["rejection_reasons"])
        self.assertIn("below_min_valid_angle_count", s_val["rejection_reasons"])

        # (d) Missing opening synchronization boundary
        full_180 = [
            diag.classify_raw_measurement(q, a, d)
            for _, q, a, d in _make_full_revolution_measures(n_points=180)
        ]
        s_open = diag.summarize_revolution(
            rev_index=4,
            t_start=1.0,
            t_end=1.14,
            records=full_180,
            started_at_sync=False,
            ended_at_sync=True,
        )
        self.assertFalse(s_open["is_complete_revolution"])
        self.assertIn("missing_opening_sync_boundary", s_open["rejection_reasons"])

    # ------------------------------------------------------------------
    # Fix 3 invariance proof: adding extra pre-sync & incomplete measurements
    # MUST NOT alter ANY complete-revolution statistic
    # ------------------------------------------------------------------
    def test_extra_pre_sync_and_incomplete_data_leave_complete_stats_unchanged(self) -> None:
        clean_rev1 = _make_full_revolution_measures(
            n_points=180, quality=22, zero_sector=(30.0, 45.0), first_new_scan=True
        )
        clean_rev2 = _make_full_revolution_measures(
            n_points=180, quality=28, zero_sector=(30.0, 45.0), first_new_scan=True
        )
        closing = [(True, 15, 0.0, 1500.0)]

        # Run 1: strictly clean complete revolutions only
        times_clean = [0.0]
        times_clean.extend(1.0 + i * (0.14 / 180) for i in range(180))
        times_clean.extend(1.14 + i * (0.16 / 180) for i in range(180))
        times_clean.append(1.30)
        times_clean.append(1.31)

        report_clean_path = os.path.join(self._tmpdir.name, "clean.json")
        args_clean = self._make_args(target_revolutions=2, raw_csv="", rev_csv="")
        args_clean.report_json = report_clean_path
        diag.run_stationary_capture(
            args_clean,
            lidar_factory=lambda *a, **kw: FakeRPLidar(clean_rev1 + clean_rev2 + closing),
            clock=SequenceClock(times_clean),
        )
        with open(report_clean_path, "r", encoding="utf-8") as f:
            r_clean = json.load(f)

        # Run 2: same 2 complete revolutions surrounded by pre-sync (pos+zero+invalid),
        # startup partial, mid-capture truncated (pos+zero+invalid), and trailing incomplete
        extra_pre_sync = (
            [(False, 55, 35.0, 1200.0)] * 12
            + [(False, 0, 36.0, 0.0)] * 5
            + [(False, 10, float("nan"), -5.0)] * 3
        )
        extra_startup = _make_full_revolution_measures(
            n_points=80, span_deg=120.0, quality=50, first_new_scan=True
        )
        extra_mid_trunc = (
            _make_full_revolution_measures(
                n_points=130, span_deg=170.0, quality=60, zero_sector=(30.0, 40.0), first_new_scan=True
            )
            + [(False, 10, -1.0, 500.0)] * 4
        )
        extra_trailing = [(True if i == 0 else False, 48, 35.0, 900.0) for i in range(30)]

        stream_noisy = (
            extra_pre_sync
            + extra_startup
            + clean_rev1
            + extra_mid_trunc
            + clean_rev2
            + extra_trailing
        )
        times_noisy = [0.0]
        t = 1.0
        for blk, dur in (
            (extra_pre_sync, 0.05),
            (extra_startup, 0.08),
            (clean_rev1, 0.14),
            (extra_mid_trunc, 0.09),
            (clean_rev2, 0.16),
            (extra_trailing, 0.04),
        ):
            step = dur / len(blk)
            times_noisy.extend(t + i * step for i in range(len(blk)))
            t += dur
        times_noisy.append(t + 0.01)

        report_noisy_path = os.path.join(self._tmpdir.name, "noisy.json")
        args_noisy = self._make_args(target_revolutions=5, raw_csv="", rev_csv="")
        args_noisy.report_json = report_noisy_path
        diag.run_stationary_capture(
            args_noisy,
            lidar_factory=lambda *a, **kw: FakeRPLidar(stream_noisy),
            clock=SequenceClock(times_noisy),
        )
        with open(report_noisy_path, "r", encoding="utf-8") as f:
            r_noisy = json.load(f)

        # Every complete-revolution metric MUST be strictly identical between clean and noisy runs
        self.assertEqual(r_noisy["captured_complete_revolutions"], 2)
        self.assertEqual(r_noisy["angular_histogram_5deg"], r_clean["angular_histogram_5deg"])
        self.assertEqual(r_noisy["quality_distribution"], r_clean["quality_distribution"])
        self.assertEqual(r_noisy["scan_frequency_hz"], r_clean["scan_frequency_hz"])
        self.assertEqual(
            r_noisy["complete_revolution_point_variation"],
            r_clean["complete_revolution_point_variation"],
        )
        self.assertEqual(r_noisy["angular_gap_summary_deg"], r_clean["angular_gap_summary_deg"])
        self.assertEqual(
            r_noisy["measurement_populations"]["complete_revolutions_measurements"],
            r_clean["measurement_populations"]["complete_revolutions_measurements"],
        )

        # All 4 sub-categories reconcile exactly across all 4 populations (no double counting)
        pops = r_noisy["measurement_populations"]
        for key in (
            "total_raw_measurements",
            "positive_distance_measurements",
            "zero_distance_no_return_measurements",
            "invalid_measurements",
        ):
            self.assertEqual(
                pops["all_observed_measurements"][key],
                pops["pre_sync_measurements"][key]
                + pops["complete_revolutions_measurements"][key]
                + pops["incomplete_revolutions_measurements"][key],
            )
        self.assertEqual(pops["all_observed_measurements"]["invalid_measurements"], 7)
        self.assertEqual(pops["pre_sync_measurements"]["invalid_measurements"], 3)
        self.assertEqual(pops["incomplete_revolutions_measurements"]["invalid_measurements"], 4)
        self.assertEqual(pops["complete_revolutions_measurements"]["invalid_measurements"], 0)

    # ------------------------------------------------------------------
    # Fix 4 additional coverage: deadline not reached, deadline during pre-sync,
    # and cleanup verified after duration expiration
    # ------------------------------------------------------------------
    def test_duration_deadline_not_reached_vs_expired_with_cleanup(self) -> None:
        # Case A: Deadline NOT reached -> completes normally with target_revolutions_reached
        rev1 = _make_full_revolution_measures(n_points=180, first_new_scan=True)
        closing = [(True, 15, 0.0, 1500.0)]
        times_ok = [0.0] + [0.10 + i * (0.15 / 180) for i in range(180)] + [0.25, 0.26]
        fake_ok = FakeRPLidar(rev1 + closing)
        args_ok = self._make_args(target_revolutions=1, max_duration_s=10.0)
        rc = diag.run_stationary_capture(
            args_ok, lidar_factory=lambda *a, **kw: fake_ok, clock=SequenceClock(times_ok)
        )
        self.assertEqual(rc, 0)
        rep_ok = self._load_report()
        self.assertEqual(rep_ok["stop_reason"], "target_revolutions_reached")
        self.assertEqual(rep_ok["captured_complete_revolutions"], 1)
        self.assertEqual(fake_ok.call_order, ["stop", "stop_motor", "disconnect"])

        # Case B: Deadline expires during pre-sync -> clean stop, 0 revolutions, cleanup executed once
        pre_only = [(False, 15, i * 1.0, 1500.0) for i in range(100)]
        times_pre = [0.0] + [0.30 * i for i in range(1, 50)]
        fake_pre = FakeRPLidar(pre_only)
        args_pre = self._make_args(target_revolutions=5, max_duration_s=1.0)
        diag.run_stationary_capture(
            args_pre, lidar_factory=lambda *a, **kw: fake_pre, clock=SequenceClock(times_pre)
        )
        rep_pre = self._load_report()
        self.assertEqual(rep_pre["stop_reason"], "max_duration_reached")
        self.assertEqual(rep_pre["captured_total_revolutions"], 0)
        self.assertEqual(rep_pre["pre_sync_discarded_measurements"], 3)
        self.assertEqual(fake_pre.call_order, ["stop", "stop_motor", "disconnect"])
        self.assertEqual(rep_pre["cleanup_status"]["cleanup_attempts"], 1)
        self.assertEqual(rep_pre["cleanup_status"]["motor_stop_state"], "stop_command_completed")
        self.assertFalse(rep_pre["cleanup_status"]["motor_stop_unconfirmed"])

    # ------------------------------------------------------------------
    # Fix 5 additional coverage: normal cleanup status, motor_stop_unconfirmed,
    # single-use cleanup guard (no duplicate attempts), and traceback preserved
    # ------------------------------------------------------------------
    def test_cleanup_status_motor_stop_unconfirmed_and_single_execution_guard(self) -> None:
        # (a) Normal cleanup success
        fake_ok = FakeRPLidar([])
        guard_ok = diag._SingleUseLidarCleanup()
        c1 = guard_ok.run_once(fake_ok)
        c2 = guard_ok.run_once(fake_ok)  # Duplicate call must be a no-op!
        self.assertIs(c1, c2)
        self.assertEqual(fake_ok.call_order, ["stop", "stop_motor", "disconnect"])
        self.assertEqual(c1["cleanup_attempts"], 1)
        self.assertTrue(c1["motor_stop_command_completed"])
        self.assertFalse(c1["motor_stop_unconfirmed"])
        self.assertEqual(c1["motor_stop_state"], "stop_command_completed")
        self.assertEqual(c1["errors"], [])

        # (b) stop_motor() fails, DTR fallback succeeds -> command completed via fallback
        fake_fb = FakeRPLidar([], stop_motor_exc=OSError("A2 PWM unsupported"))
        c_fb = diag._cleanup_lidar(fake_fb)
        self.assertTrue(c_fb["motor_stop_command_completed"])
        self.assertFalse(c_fb["motor_stop_unconfirmed"])
        self.assertEqual(c_fb["motor_stop_state"], "dtr_fallback_command_completed")

        # (c) Both stop_motor() AND DTR fallback fail -> motor_stop_unconfirmed=True
        fake_unconf = FakeRPLidar(
            [],
            stop_motor_exc=OSError("A2 PWM failed"),
            dtr_exc=OSError("DTR failed"),
        )
        c_unconf = diag._cleanup_lidar(fake_unconf)
        self.assertFalse(c_unconf["motor_stop_command_completed"])
        self.assertTrue(c_unconf["motor_stop_unconfirmed"])
        self.assertEqual(c_unconf["motor_stop_state"], "unconfirmed")
        self.assertEqual(fake_unconf.call_order, ["stop", "stop_motor", "disconnect"])

        # (d) Disconnect-only failure still reports motor stop command completed & records error
        fake_disc = FakeRPLidar([], disconnect_exc=OSError("close failed"))
        c_disc = diag._cleanup_lidar(fake_disc)
        self.assertTrue(c_disc["motor_stop_command_completed"])
        self.assertFalse(c_disc["motor_stop_unconfirmed"])
        self.assertTrue(c_disc["disconnect_attempted"])
        self.assertFalse(c_disc["disconnect_ok"])
        self.assertEqual([e["step"] for e in c_disc["errors"]], ["disconnect"])

    def test_original_capture_exception_and_traceback_preserved_even_with_unconfirmed_motor_stop(
        self,
    ) -> None:
        import traceback

        def inner_fault_source():
            yield (True, 15, 0.0, 1500.0)
            raise RuntimeError("Simulated framing fault")

        fake_lidar = FakeRPLidar(
            inner_fault_source(),
            stop_exc=OSError("stop err"),
            stop_motor_exc=OSError("stop_motor err"),
            dtr_exc=OSError("dtr err"),
            disconnect_exc=OSError("disconnect err"),
        )
        args = self._make_args(target_revolutions=5)
        times = [0.0, 0.01, 0.02, 0.03]

        caught_exc = None
        tb_text = ""
        try:
            diag.run_stationary_capture(
                args,
                lidar_factory=lambda *a, **kw: fake_lidar,
                clock=SequenceClock(times),
            )
        except RuntimeError as exc:
            caught_exc = exc
            tb_text = "".join(traceback.format_tb(exc.__traceback__))

        self.assertIsNotNone(caught_exc)
        self.assertEqual(str(caught_exc), "Simulated framing fault")
        self.assertIn("inner_fault_source", tb_text)

        # Single cleanup pass in exact order
        self.assertEqual(fake_lidar.call_order, ["stop", "stop_motor", "disconnect"])
        report = self._load_report()
        self.assertTrue(report["cleanup_status"]["motor_stop_unconfirmed"])
        self.assertEqual(report["cleanup_status"]["motor_stop_state"], "unconfirmed")
        self.assertEqual(report["cleanup_status"]["cleanup_attempts"], 1)
        summary_text = diag.format_human_summary(report)
        self.assertIn("Motor-stop state is UNCONFIRMED", summary_text)


if __name__ == "__main__":
    unittest.main()
