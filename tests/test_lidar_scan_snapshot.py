"""
CartMate LiDAR Scan Snapshot Unit Tests (Phase 2.4)
===================================================
Offline unit test suite for `navigation.lidar_scan_snapshot`.
Verifies immutability, monotonic freshness, provisional coordinates,
and filtering statistics.
"""

import math
import time
import unittest

from navigation.geometry import CartDimensions, Point2D
from navigation.lidar_scan_snapshot import (
    DEFAULT_LIDAR_STALE_TIMEOUT_S,
    LidarScanSnapshot,
    ScanFilteringStatistics,
)


class TestLidarScanSnapshot(unittest.TestCase):
    """Test suite for LidarScanSnapshot data structure and factory."""

    def test_immutable_raw_point_storage(self) -> None:
        """Verifies raw points are stored as an immutable tuple."""
        raw_scan = [
            (15, 0.0, 1000.0),
            (15, 45.0, 1200.0),
            (15, 90.0, 1500.0),
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=42, timestamp_monotonic=100.0)
        self.assertIsInstance(snapshot.raw_points, tuple)
        self.assertEqual(len(snapshot.raw_points), 3)
        self.assertEqual(snapshot.sequence_number, 42)

        # Confirm immutability
        with self.assertRaises((TypeError, AttributeError)):
            snapshot.raw_points[0] = (20, 0.0, 1000.0)  # type: ignore

    def test_monotonic_freshness_calculations(self) -> None:
        """Verifies freshness evaluation using monotonic timestamps."""
        t_capture = 200.0
        raw_scan = [(15, float(i), 1000.0) for i in range(20)]
        snapshot = LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=1, timestamp_monotonic=t_capture)

        # Fresh at t = 200.5s (age 0.5s <= 1.5s)
        self.assertTrue(snapshot.is_fresh(max_age_s=1.5, now_monotonic=200.5))

        # Boundary at t = 201.5s (age 1.5s <= 1.5s)
        self.assertTrue(snapshot.is_fresh(max_age_s=1.5, now_monotonic=201.5))

        # Stale at t = 201.6s (age 1.6s > 1.5s)
        self.assertFalse(snapshot.is_fresh(max_age_s=1.5, now_monotonic=201.6))

        # Future timestamp (clock skew or negative age) rejected
        self.assertFalse(snapshot.is_fresh(max_age_s=1.5, now_monotonic=199.9))

    def test_invalid_measurement_handling_and_filtering_stats(self) -> None:
        """Verifies accounting of invalid, near-field, far-field, and low-quality measurements."""
        raw_scan = [
            (15, 0.0, 1000.0),      # Valid (1.0m)
            (15, 10.0, 2000.0),     # Valid (2.0m)
            (15, 20.0, 50.0),       # Rejected near-field (50mm <= 60mm)
            (15, 30.0, 9000.0),     # Rejected far-field (9000mm > 8000mm)
            (5, 40.0, 1500.0),      # Rejected low-quality (Q=5 < 10)
            (15, float("nan"), 1200.0),  # Rejected non-numeric NaN angle
            (15, 50.0, float("inf")),    # Rejected non-numeric Inf dist
            ("bad", "item", "val"),      # Rejected non-numeric
            (15, -10.0, 1500.0),    # Rejected negative angle
            (15, 60.0, -500.0),     # Rejected negative distance
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=10, timestamp_monotonic=10.0)

        stats = snapshot.filtering_stats
        self.assertEqual(stats.valid_usable_points, 2)
        self.assertEqual(stats.rejected_near_field, 1)
        self.assertEqual(stats.rejected_far_field, 1)
        self.assertEqual(stats.rejected_low_quality, 1)
        self.assertEqual(stats.rejected_invalid_numeric, 5)
        self.assertEqual(snapshot.usable_point_count, 2)

    def test_angular_gap_statistics_without_falsely_identifying_packet_loss(self) -> None:
        """
        Verifies angular gap statistics are computed as geometric observations,
        without assuming dropped packets.
        """
        # Scan with 4 points at 0, 90, 180, 270 degrees
        raw_scan = [
            (15, 0.0, 1000.0),
            (15, 90.0, 1000.0),
            (15, 180.0, 1000.0),
            (15, 270.0, 1000.0),
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=1, timestamp_monotonic=1.0)
        stats = snapshot.filtering_stats
        self.assertAlmostEqual(stats.max_angular_gap_deg, 90.0)
        self.assertAlmostEqual(stats.mean_angular_gap_deg, 90.0)

    def test_provisional_coordinate_transformation(self) -> None:
        """
        Verifies that polar points are transformed using the approximate +0.240m axle offset
        and are explicitly flagged as PROVISIONAL.
        """
        dims = CartDimensions(lidar_x_offset=0.240, lidar_y_offset=0.000, lidar_yaw_offset=0.0)
        raw_scan = [
            (15, 0.0, 1000.0),  # Forward 1.0 m from sensor -> axle X = 1.0 + 0.240 = 1.240 m, Y = 0.0 m
            (15, 90.0, 1000.0), # Left 1.0 m from sensor    -> axle X = 0.240 m, Y = +1.000 m
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=5, timestamp_monotonic=1.0, dimensions=dims
        )

        self.assertTrue(snapshot.is_provisional)
        self.assertEqual(len(snapshot.cart_local_points), 2)

        pt_fwd = snapshot.cart_local_points[0]
        self.assertAlmostEqual(pt_fwd.x, 1.240, places=3)
        self.assertAlmostEqual(pt_fwd.y, 0.000, places=3)

        pt_left = snapshot.cart_local_points[1]
        self.assertAlmostEqual(pt_left.x, 0.240, places=3)
        self.assertAlmostEqual(pt_left.y, 1.000, places=3)


    # ------------------------------------------------------------------ #
    # Phase 2.4.2 Regression Tests                                        #
    # ------------------------------------------------------------------ #

    def test_cart_local_points_tuple_is_immutable(self) -> None:
        """cart_local_points must be a tuple that raises TypeError on item assignment.

        Issue 4.2 (Phase 2.4.1 audit): only raw_points immutability was previously tested.
        """
        raw_scan = [
            (15, 0.0, 1000.0),
            (15, 90.0, 1000.0),
            (15, 180.0, 1000.0),
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=1, timestamp_monotonic=1.0
        )

        # cart_local_points must be a tuple (not a list)
        self.assertIsInstance(snapshot.cart_local_points, tuple)
        # Attempting item assignment must raise TypeError
        with self.assertRaises(TypeError):
            snapshot.cart_local_points[0] = None  # type: ignore[index]

    def test_sequence_number_round_trip_through_from_raw_scan(self) -> None:
        """sequence_number supplied to from_raw_scan() must be preserved unchanged.

        Issue 4.3 (Phase 2.4.1 audit): no test previously verified this propagation.
        """
        for seq in (0, 1, 42, 65535):
            with self.subTest(sequence_number=seq):
                raw_scan = [(15, 0.0, 500.0)]
                snapshot = LidarScanSnapshot.from_raw_scan(
                    raw_scan, sequence_number=seq, timestamp_monotonic=1.0
                )
                self.assertEqual(snapshot.sequence_number, seq)

    def test_concentrated_points_pass_has_sufficient_points_but_not_coverage(self) -> None:
        """100 points in a narrow 5-degree arc pass has_sufficient_points() (count-only check).

        Issue 4.1 (Phase 2.4.1 audit): documents the KNOWN LIMITATION that point density is
        NOT equivalent to angular sector coverage.  This test must be updated or removed when
        angular sector coverage validation is introduced in a future phase.

        Key assertions:
        - has_sufficient_points() returns True  (count threshold is met)
        - max_angular_gap_deg is close to 355 degrees (most of the circle is unobserved)
        - The snapshot is marked provisional (physical calibration not yet done)
        """
        # 100 points all within 0°–5°, every point at a range of 1.0 m
        concentrated_scan = [(15, angle * 0.05, 1000.0) for angle in range(100)]
        snapshot = LidarScanSnapshot.from_raw_scan(
            concentrated_scan, sequence_number=99, timestamp_monotonic=1.0
        )

        # Count-only gate passes — this is the documented limitation
        self.assertTrue(
            snapshot.has_sufficient_points(min_points=10),
            "KNOWN LIMITATION: has_sufficient_points() uses point count only, "
            "not angular sector coverage. 100 concentrated points passes the threshold.",
        )

        # The angular gap metric exposes the coverage deficit clearly
        self.assertGreater(
            snapshot.filtering_stats.max_angular_gap_deg,
            350.0,  # approximately 355° of the circle has no observations
            "max_angular_gap_deg should expose the near-full-circle coverage gap.",
        )

        # Coordinates remain provisional — no physical movement may be authorised
        self.assertTrue(snapshot.is_provisional)

    # ------------------------------------------------------------------ #
    # Phase 2.5 Final Hardening Regression Tests                          #
    # ------------------------------------------------------------------ #

    def test_post_init_rejects_bool_and_infinite_timestamps(self) -> None:
        """LidarScanSnapshot must reject bool sequence/timestamp and +/-inf timestamps."""
        raw_scan = [(15, 0.0, 1000.0)]
        for bad_seq in (True, False, -1):
            with self.assertRaises(ValueError):
                LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=bad_seq, timestamp_monotonic=10.0)
        for bad_ts in (float("inf"), float("-inf"), float("nan"), True, False):
            with self.assertRaises(ValueError):
                LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=1, timestamp_monotonic=bad_ts)

    def test_is_fresh_fails_closed_on_non_finite_and_bool_inputs(self) -> None:
        """is_fresh() must return False on inf/nan/bool max_age_s or now_monotonic."""
        snap = LidarScanSnapshot.from_raw_scan([(15, 0.0, 1000.0)], sequence_number=1, timestamp_monotonic=100.0)
        for bad_max_age in (float("inf"), float("-inf"), float("nan"), 0.0, -1.0, True, False):
            self.assertFalse(snap.is_fresh(max_age_s=bad_max_age, now_monotonic=100.1))
        for bad_now in (float("inf"), float("-inf"), float("nan"), True, False):
            self.assertFalse(snap.is_fresh(max_age_s=1.5, now_monotonic=bad_now))

    def test_from_raw_scan_rejects_boolean_measurement_elements(self) -> None:
        """Boolean values in (quality, angle, distance) must be counted as invalid numeric."""
        raw_scan = [
            (15, 0.0, 1000.0),      # valid
            (True, 10.0, 1000.0),   # bool quality -> rejected
            (15, False, 1000.0),    # bool angle -> rejected
            (15, 20.0, True),       # bool distance -> rejected
        ]
        snap = LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=2, timestamp_monotonic=100.0)
        self.assertEqual(snap.usable_point_count, 1)
        self.assertEqual(snap.filtering_stats.rejected_invalid_numeric, 3)
        self.assertEqual(snap.filtering_stats.total_raw_points, 4)
        self.assertEqual(snap.raw_point_count, 4)

    def test_total_raw_points_reconciles_all_valid_and_rejected_categories(self) -> None:
        """L1 regression: total_raw_points counts all input entries and reconciles exactly."""
        raw_scan = [
            (15, 0.0, 1000.0),            # valid
            (20, 90.0, 2500.0),           # valid
            (15, float("nan"), 1000.0),   # invalid numeric (NaN)
            (15, 10.0, float("inf")),     # invalid numeric (+Inf)
            (15, 20.0, float("-inf")),    # invalid numeric (-Inf)
            (True, 30.0, 1000.0),         # invalid numeric (bool)
            (15, -5.0, 1000.0),           # invalid numeric (neg angle)
            (15, 40.0, -100.0),           # invalid numeric (neg dist)
            (15, 50.0, 50.0),             # near-field (<= 60mm)
            (15, 60.0, 9500.0),           # far-field (> 8000mm)
            (5, 70.0, 1500.0),            # low quality (< 10)
            ("malformed",),               # invalid numeric (bad tuple)
        ]
        snap = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=7, timestamp_monotonic=50.0
        )
        st = snap.filtering_stats
        self.assertEqual(st.total_raw_points, len(raw_scan))
        self.assertEqual(snap.raw_point_count, len(raw_scan))
        self.assertEqual(st.valid_usable_points, 2)
        self.assertEqual(st.rejected_near_field, 1)
        self.assertEqual(st.rejected_far_field, 1)
        self.assertEqual(st.rejected_low_quality, 1)
        self.assertEqual(st.rejected_invalid_numeric, 7)
        self.assertEqual(
            st.total_raw_points,
            st.valid_usable_points
            + st.rejected_near_field
            + st.rejected_far_field
            + st.rejected_low_quality
            + st.rejected_invalid_numeric,
        )


if __name__ == "__main__":
    unittest.main()
