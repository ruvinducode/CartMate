"""
CartMate ObstacleDetector Immutable Scan-Record Unit Tests (Phase 2.5.2.2)
==========================================================================
Offline unit test suite verifying `ObstacleDetector.get_latest_scan_record()`
and `LidarScanRecord` immutability, monotonicity, concurrency safety,
incomplete-scan rejection, and seamless compatibility with
`LidarScanSnapshot.from_raw_scan()` and `ShadowEvaluationWorker`.

Strictly offline: uses mocked LiDAR iterators and synthetic scans only.
Zero hardware, zero serial connections, zero main.py execution.
"""

import threading
import time
import unittest
from typing import List

from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.obstacle_detector import LidarScanRecord, ObstacleDetector
from navigation.shadow_evaluator import (
    ShadowEvaluationStatus,
    ShadowEvaluationWorker,
)


def _make_synthetic_scan(num_points: int = 72, distance_mm: float = 3000.0) -> List[tuple]:
    """Creates a deterministic synthetic 360-degree scan [(quality, angle, dist_mm), ...]."""
    step = 360.0 / max(1, num_points)
    return [(15, i * step, distance_mm) for i in range(num_points)]


class TestObstacleDetectorScanRecord(unittest.TestCase):
    """Offline tests for ObstacleDetector immutable scan-record publication and retrieval."""

    # ------------------------------------------------------------------ #
    # 1. No completed scan returns None                                   #
    # ------------------------------------------------------------------ #

    def test_no_completed_scan_returns_none(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        self.assertIsNone(detector.get_latest_scan_record())
        self.assertEqual(detector.get_latest_scan(), [])
        self.assertEqual(detector.scan_count, 0)

    # ------------------------------------------------------------------ #
    # 2. Completed scan produces a valid immutable record                 #
    # ------------------------------------------------------------------ #

    def test_completed_scan_produces_valid_record(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        scan = _make_synthetic_scan(num_points=36, distance_mm=2500.0)

        t_before = time.monotonic()
        published = detector._publish_completed_scan(scan)
        t_after = time.monotonic()

        self.assertTrue(published)
        rec = detector.get_latest_scan_record()
        self.assertIsNotNone(rec)
        self.assertIsInstance(rec, LidarScanRecord)
        self.assertEqual(rec.sequence_number, 1)
        self.assertEqual(rec.point_count, 36)
        self.assertEqual(len(rec.raw_points), 36)
        self.assertGreaterEqual(rec.timestamp_monotonic, t_before)
        self.assertLessEqual(rec.timestamp_monotonic, t_after)
        self.assertEqual(rec.raw_points, tuple(scan))

    # ------------------------------------------------------------------ #
    # 3 & 4. Monotonically increasing sequence numbers and timestamps     #
    # ------------------------------------------------------------------ #

    def test_sequence_numbers_increase_and_timestamps_are_monotonic(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        records: List[LidarScanRecord] = []

        for dist in (2000.0, 2500.0, 3000.0):
            detector._publish_completed_scan(_make_synthetic_scan(20, dist))
            rec = detector.get_latest_scan_record()
            self.assertIsNotNone(rec)
            records.append(rec)

        self.assertEqual([r.sequence_number for r in records], [1, 2, 3])
        self.assertLessEqual(records[0].timestamp_monotonic, records[1].timestamp_monotonic)
        self.assertLessEqual(records[1].timestamp_monotonic, records[2].timestamp_monotonic)
        self.assertEqual(records[0].raw_points[0][2], 2000.0)
        self.assertEqual(records[2].raw_points[0][2], 3000.0)

    # ------------------------------------------------------------------ #
    # 5 & 6. Immutability: caller mutation cannot alter detector state    #
    # ------------------------------------------------------------------ #

    def test_returned_record_and_caller_mutations_cannot_alter_internal_state(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        mutable_scan = [[15, float(i * 10), 2000.0] for i in range(10)]
        detector._publish_completed_scan(mutable_scan)

        # Mutate original caller list and inner list after publication
        mutable_scan[0][2] = 0.0
        mutable_scan.append([15, 355.0, 100.0])

        # Mutate list returned by legacy get_latest_scan()
        legacy_copy = detector.get_latest_scan()
        legacy_copy.clear()

        rec = detector.get_latest_scan_record()
        self.assertIsNotNone(rec)
        self.assertEqual(rec.point_count, 10)
        self.assertEqual(rec.raw_points[0], (15, 0.0, 2000.0))

        # Verify record, outer points tuple, and inner measurement tuple are immutable
        with self.assertRaises(AttributeError):
            rec.sequence_number = 999  # type: ignore[misc]
        with self.assertRaises(TypeError):
            rec[0] = ()  # type: ignore[index]
        with self.assertRaises(TypeError):
            rec.raw_points[0] = (0, 0.0, 0.0)  # type: ignore[index]
        with self.assertRaises(TypeError):
            rec.raw_points[0][2] = 0.0  # type: ignore[index]

    # ------------------------------------------------------------------ #
    # 7. Concurrent publication and retrieval safety                      #
    # ------------------------------------------------------------------ #

    def test_concurrent_publication_and_retrieval_are_thread_safe(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        errors: List[Exception] = []
        stop_readers = threading.Event()

        def writer() -> None:
            try:
                for i in range(1, 101):
                    # Point count varies deterministically with i (10..29 points)
                    n_pts = 10 + (i % 20)
                    detector._publish_completed_scan(_make_synthetic_scan(n_pts, 1000.0 + i))
            except Exception as exc:
                errors.append(exc)

        def reader() -> None:
            last_seq = 0
            try:
                while not stop_readers.is_set():
                    rec = detector.get_latest_scan_record()
                    if rec is not None:
                        self.assertGreaterEqual(rec.sequence_number, last_seq)
                        last_seq = rec.sequence_number
                        self.assertEqual(rec.point_count, len(rec.raw_points))
                        self.assertGreater(rec.point_count, 5)
            except Exception as exc:
                errors.append(exc)

        readers = [threading.Thread(target=reader, daemon=True) for _ in range(3)]
        for t in readers:
            t.start()

        w = threading.Thread(target=writer)
        w.start()
        w.join(timeout=5.0)
        stop_readers.set()
        for t in readers:
            t.join(timeout=2.0)

        self.assertEqual(errors, [])
        final_rec = detector.get_latest_scan_record()
        self.assertIsNotNone(final_rec)
        self.assertEqual(final_rec.sequence_number, 100)

    # ------------------------------------------------------------------ #
    # 8. Retrieval never waits for the next LiDAR revolution              #
    # ------------------------------------------------------------------ #

    def test_retrieval_does_not_wait_for_next_lidar_revolution(self) -> None:
        first_published = threading.Event()
        release_second = threading.Event()
        scan_1 = _make_synthetic_scan(36, 2500.0)
        scan_2 = _make_synthetic_scan(36, 3500.0)

        class _MockBlockingLidar:
            def iter_scans(self, max_buf_meas=6000):
                yield scan_1
                first_published.set()
                # Simulate LiDAR taking a long time to finish revolution #2
                release_second.wait(timeout=3.0)
                yield scan_2

            def stop(self):
                pass

        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        detector.lidar = _MockBlockingLidar()
        detector.is_running = True
        scan_thread = threading.Thread(target=detector._scan_loop, daemon=True)
        scan_thread.start()

        try:
            self.assertTrue(first_published.wait(timeout=2.0))
            # Allow _publish_completed_scan for scan_1 to complete
            deadline = time.monotonic() + 1.0
            while detector.get_latest_scan_record() is None and time.monotonic() < deadline:
                time.sleep(0.005)

            # While revolution #2 is blocked, get_latest_scan_record() must return immediately
            t0 = time.monotonic()
            rec = detector.get_latest_scan_record()
            elapsed_ms = (time.monotonic() - t0) * 1000.0

            self.assertIsNotNone(rec)
            self.assertEqual(rec.sequence_number, 1)
            self.assertLess(elapsed_ms, 50.0)
        finally:
            detector.is_running = False
            release_second.set()
            scan_thread.join(timeout=2.0)

    # ------------------------------------------------------------------ #
    # 9. Incomplete or interrupted scans are never published              #
    # ------------------------------------------------------------------ #

    def test_incomplete_or_interrupted_scans_are_never_published(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)

        # Empty scan
        self.assertFalse(detector._publish_completed_scan([]))
        self.assertIsNone(detector.get_latest_scan_record())

        # Partial scan with <= 5 points
        self.assertFalse(detector._publish_completed_scan(_make_synthetic_scan(5, 2000.0)))
        self.assertIsNone(detector.get_latest_scan_record())
        self.assertEqual(detector.scan_count, 0)

        # Malformed scan items (not 3-element tuples) must NOT publish a LidarScanRecord
        malformed = [(15, float(i * 10)) for i in range(10)]
        detector._publish_completed_scan(malformed)
        self.assertIsNone(detector.get_latest_scan_record())

        # Interrupted mid-revolution exception in mocked iter_scans -> never published
        interrupted_once = threading.Event()

        class _InterruptingLidar:
            def iter_scans(self, max_buf_meas=6000):
                interrupted_once.set()
                raise RuntimeError("mid-revolution packet loss")
                yield []  # pragma: no cover

            def stop(self):
                pass

        det2 = ObstacleDetector(port=None, safe_distance_m=0.20)
        det2.lidar = _InterruptingLidar()
        det2.is_running = True
        t = threading.Thread(target=det2._scan_loop, daemon=True)
        t.start()
        try:
            self.assertTrue(interrupted_once.wait(timeout=2.0))
            time.sleep(0.05)
            self.assertIsNone(det2.get_latest_scan_record())
            self.assertEqual(det2.scan_count, 0)
        finally:
            det2.is_running = False
            t.join(timeout=2.0)

    # ------------------------------------------------------------------ #
    # 10. Compatibility with LidarScanSnapshot & ShadowEvaluationWorker   #
    # ------------------------------------------------------------------ #

    def test_direct_compatibility_with_snapshot_and_shadow_worker(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        detector._publish_completed_scan(_make_synthetic_scan(72, 3000.0))

        rec = detector.get_latest_scan_record()
        self.assertIsNotNone(rec)

        # Compatible with LidarScanSnapshot.from_raw_scan()
        snap = LidarScanSnapshot.from_raw_scan(
            raw_scan=rec.raw_points,
            sequence_number=rec.sequence_number,
            timestamp_monotonic=rec.timestamp_monotonic,
        )
        self.assertEqual(snap.sequence_number, 1)
        self.assertEqual(snap.usable_point_count, 72)
        self.assertTrue(snap.is_provisional)

        # Drop-in compatible with ShadowEvaluationWorker (zero modifications to worker!)
        worker = ShadowEvaluationWorker(
            scan_provider=detector.get_latest_scan_record,
            clock=time.monotonic,
        )
        shadow_res = worker.evaluate_once()
        self.assertEqual(shadow_res.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(shadow_res.sequence_number, 1)
        self.assertEqual(len(shadow_res.candidates), 3)
        self.assertTrue(shadow_res.shadow_only)
        self.assertTrue(shadow_res.is_provisional)
        self.assertFalse(shadow_res.authorizes_movement)

    # ------------------------------------------------------------------ #
    # 11. Existing ObstacleDetector behaviour remains unchanged           #
    # ------------------------------------------------------------------ #

    def test_existing_obstacle_detection_and_freshness_unchanged(self) -> None:
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5))

        # Publish clear scan
        clear_scan = _make_synthetic_scan(36, 2000.0)
        detector._publish_completed_scan(clear_scan)
        self.assertTrue(detector.is_scanning_active(max_stale_sec=1.5))

        blocked, min_dist = detector.check_front_obstacle(detector.get_latest_scan())
        self.assertFalse(blocked)
        self.assertAlmostEqual(min_dist, 2.0, places=2)

        # Publish scan with close front obstacle at 15 cm (<= 20 cm threshold)
        blocked_scan = [(15, 0.0, 150.0)] + _make_synthetic_scan(10, 2000.0)
        detector._publish_completed_scan(blocked_scan)
        blocked2, min_dist2 = detector.check_front_obstacle(detector.get_latest_scan())
        self.assertTrue(blocked2)
        self.assertAlmostEqual(min_dist2, 0.15, places=2)

    # ------------------------------------------------------------------ #
    # Phase 2.5.2.2.1 M1 & M2 Defensive Regression Tests                  #
    # ------------------------------------------------------------------ #

    def test_m1_nested_mutable_and_invalid_scalar_measurements_rejected(self) -> None:
        """
        M1 regression: nested mutable containers (list, dict, set, bytearray)
        and invalid scalar types (bool, str, None) in quality, angle, or
        distance MUST be rejected cleanly by `_publish_completed_scan()`.
        """
        bad_points_cases = [
            ([15], 0.0, 2000.0),               # Nested list in quality
            (15, [0.0], 2000.0),               # Nested list in angle
            (15, 0.0, [2000.0]),               # Nested list in distance
            ({"q": 15}, 0.0, 2000.0),          # Dict in quality
            (15, {0.0}, 2000.0),               # Set in angle
            (15, 0.0, bytearray(b"2000")),     # Bytearray in distance
            (True, 0.0, 2000.0),               # Bool in quality
            (15, False, 2000.0),               # Bool in angle
            (15, 0.0, True),                   # Bool in distance
            (15, "0.0", 2000.0),               # String in angle
            (15, 0.0, None),                   # None in distance
        ]
        for bad_pt in bad_points_cases:
            with self.subTest(bad_pt=bad_pt):
                detector = ObstacleDetector(port=None, safe_distance_m=0.20)
                bad_scan = _make_synthetic_scan(10, 2000.0)
                bad_scan[5] = bad_pt
                self.assertFalse(detector._publish_completed_scan(bad_scan))
                self.assertIsNone(detector.get_latest_scan_record())
                self.assertEqual(detector.scan_count, 0)

    def test_m1_direct_lidar_scan_record_construction_enforces_deep_immutability(self) -> None:
        """
        M1 regression: direct `LidarScanRecord(...)` construction must deep-freeze
        nested lists into tuples, isolate from post-construction caller mutation,
        and reject mutable/boolean/malformed inputs.
        """
        caller_scan = [[15, 0.0, 2000.0], [15, 90.0, 2500.0]]
        rec = LidarScanRecord(
            raw_points=caller_scan,
            timestamp_monotonic=100.0,
            sequence_number=1,
        )
        # Mutate caller-owned outer and inner lists after construction
        caller_scan[0][2] = 0.0
        caller_scan.append([15, 180.0, 100.0])

        self.assertIsInstance(rec.raw_points, tuple)
        self.assertIsInstance(rec.raw_points[0], tuple)
        self.assertEqual(rec.point_count, 2)
        self.assertEqual(rec.raw_points[0], (15, 0.0, 2000.0))
        with self.assertRaises(TypeError):
            rec.raw_points[0][2] = 1.0  # type: ignore[index]

        # Direct construction rejects nested mutable / bool / malformed measurements
        for bad_raw in (
            "not_a_sequence",
            [(15, 0.0)],
            [([15], 0.0, 2000.0)],
            [(15, {"a": 0.0}, 2000.0)],
            [(15, 0.0, {2000.0})],
            [(15, 0.0, bytearray(b"1"))],
            [(True, 0.0, 2000.0)],
        ):
            with self.subTest(bad_raw=bad_raw):
                with self.assertRaises(ValueError):
                    LidarScanRecord(raw_points=bad_raw, timestamp_monotonic=100.0, sequence_number=1)

        # Direct construction rejects invalid timestamps and sequence numbers
        for bad_t in (float("nan"), float("inf"), float("-inf"), True, "100.0"):
            with self.subTest(bad_t=bad_t):
                with self.assertRaises(ValueError):
                    LidarScanRecord(
                        raw_points=[(15, 0.0, 2000.0)],
                        timestamp_monotonic=bad_t,  # type: ignore[arg-type]
                        sequence_number=1,
                    )
        for bad_seq in (-1, True, 1.5, "1"):
            with self.subTest(bad_seq=bad_seq):
                with self.assertRaises(ValueError):
                    LidarScanRecord(
                        raw_points=[(15, 0.0, 2000.0)],
                        timestamp_monotonic=100.0,
                        sequence_number=bad_seq,  # type: ignore[arg-type]
                    )

    def test_m2_malformed_scan_before_first_valid_scan_leaves_all_state_untouched(self) -> None:
        """
        M2 regression: submitting malformed scans before any valid scan returns
        False and leaves all legacy and record state completely untouched.
        """
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        for bad_scan in (
            None,
            [],
            "malformed_string",
            {"not": "a_scan"},
            [(15, float(i * 10)) for i in range(10)],  # 2-element tuples
            [([15], float(i * 10), 2000.0) for i in range(10)],
        ):
            with self.subTest(bad_scan=bad_scan):
                self.assertFalse(detector._publish_completed_scan(bad_scan))
                self.assertEqual(detector.latest_scan, [])
                self.assertEqual(detector.last_scan_time, 0.0)
                self.assertEqual(detector.last_scan_monotonic, 0.0)
                self.assertEqual(detector.scan_count, 0)
                self.assertIsNone(detector.get_latest_scan_record())

    def test_m2_malformed_scan_after_valid_scan_leaves_all_state_unchanged(self) -> None:
        """
        M2 regression: after a valid scan is published, submitting a malformed
        scan MUST return False and MUST NOT mutate `latest_scan`, `last_scan_time`,
        `last_scan_monotonic`, `scan_count`, or `_latest_scan_record`.
        """
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        valid_scan = _make_synthetic_scan(20, 2500.0)
        self.assertTrue(detector._publish_completed_scan(valid_scan))

        # Capture every state field after the valid publication
        saved_latest_scan = detector.get_latest_scan()
        saved_last_scan_time = detector.last_scan_time
        saved_last_scan_mono = detector.last_scan_monotonic
        saved_scan_count = detector.scan_count
        saved_record = detector.get_latest_scan_record()
        self.assertIsNotNone(saved_record)

        time.sleep(0.02)  # Ensure clocks advance so any unintended refresh is detectable

        for bad_scan in (
            [],
            _make_synthetic_scan(5, 1000.0),                      # Undersized (<= 5)
            [(15, float(i * 10)) for i in range(10)],             # 2-element tuples
            [(15, float(i * 10), [2000.0]) for i in range(10)],   # Nested mutable list
            [(True, float(i * 10), 2000.0) for i in range(10)],   # Bool quality
            "corrupted_string_payload",
        ):
            with self.subTest(bad_scan=bad_scan):
                self.assertFalse(detector._publish_completed_scan(bad_scan))
                self.assertEqual(detector.get_latest_scan(), saved_latest_scan)
                self.assertEqual(detector.last_scan_time, saved_last_scan_time)
                self.assertEqual(detector.last_scan_monotonic, saved_last_scan_mono)
                self.assertEqual(detector.scan_count, saved_scan_count)
                self.assertIs(detector.get_latest_scan_record(), saved_record)

    def test_m1_raw_nan_and_inf_scalars_never_become_free_space_downstream(self) -> None:
        """
        Verifies raw NaN/Inf float scalars in valid 3-tuples are preserved without
        silent conversion and evaluate strictly to UNKNOWN_SPACE downstream.
        """
        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        nan_scan = [(15, float("nan"), 2000.0) for _ in range(10)]
        self.assertTrue(detector._publish_completed_scan(nan_scan))

        worker = ShadowEvaluationWorker(scan_provider=detector.get_latest_scan_record)
        res = worker.evaluate_once()
        self.assertEqual(res.status, ShadowEvaluationStatus.COMPLETED)
        for cand in res.candidates:
            self.assertEqual(cand.evaluation, "UNKNOWN_SPACE")
            self.assertFalse(cand.is_geometrically_clear)
            self.assertFalse(cand.validation_is_safe)

    # ------------------------------------------------------------------ #
    # Phase 2.6.A (M2): Monotonic LiDAR Freshness Regression Tests        #
    # ------------------------------------------------------------------ #

    def test_m2_lidar_freshness_uses_monotonic_clock_and_rejects_invalid_states(self) -> None:
        """M2 regression: is_scanning_active() uses monotonic clock, enforces 1.5s, and rejects negative age."""
        from unittest import mock

        detector = ObstacleDetector(port=None, safe_distance_m=0.20)
        self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5))

        self.assertTrue(detector._publish_completed_scan(_make_synthetic_scan(20, 2000.0)))
        t0 = detector.last_scan_monotonic
        self.assertGreater(t0, 0.0)

        # Fresh (< 1.5s) and exactly at threshold (== 1.5s)
        self.assertTrue(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 + 0.5))
        self.assertTrue(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 + 1.5))

        # Expired (> 1.5s)
        self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 + 1.501))

        # Negative age (future timestamp) rejected
        self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 - 0.1))

        # Immune to backward wall-clock (time.time) jump
        with mock.patch("navigation.obstacle_detector.time.time", return_value=detector.last_scan_time - 120.0):
            self.assertTrue(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 + 0.2))
            self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 + 2.0))

        # Invalid max_stale_sec / invalid now_monotonic / invalid stored timestamp fail closed
        for bad in (float("nan"), float("inf"), float("-inf"), 0.0, -1.0, True, False):
            self.assertFalse(detector.is_scanning_active(max_stale_sec=bad, now_monotonic=t0 + 0.1))
        for bad_now in (float("nan"), float("inf"), float("-inf"), True, False):
            self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=bad_now))

        detector.last_scan_monotonic = float("nan")
        self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 + 0.1))
        detector.last_scan_monotonic = 0.0
        self.assertFalse(detector.is_scanning_active(max_stale_sec=1.5, now_monotonic=t0 + 0.1))

        # Recovery after new valid scan publication
        self.assertTrue(detector._publish_completed_scan(_make_synthetic_scan(20, 2000.0)))
        self.assertTrue(detector.is_scanning_active(max_stale_sec=1.5))


if __name__ == "__main__":
    unittest.main()
