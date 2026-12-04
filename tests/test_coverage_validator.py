"""
CartMate Offline Candidate-Specific LiDAR Coverage Unit Tests (Phase 2.5.1)
===========================================================================
Deterministic offline test suite for `navigation.coverage_validator` and its
integration with `navigation.lidar_scan_snapshot` and
`navigation.candidate_path_generator`.

Verifies all Phase 2.5.1 safety and coverage requirements:
1. Points concentrated in a narrow angular region (100+ points != coverage).
2. Adequate observations along a candidate path (without requiring rear sector).
3. Angular gaps intersecting the candidate footprint (without false dropped-packet claims).
4. Missing measurements (empty, None, single-ray, missing hemisphere).
5. Occlusion behind measured returns (pure shadow without collision + epsilon buffer).
6. Collision versus UNKNOWN_SPACE distinction.
7. Different coverage outcomes for different candidate paths on the same snapshot.
8. Provisional calibration status and approximate (+0.240 m, 0.000 m) mounting offset.
9. Invalid, malformed, low-quality, near-field, and far-field measurements excluded.
10. Input validation, immutability, and Phase 2.4 invariant preservation.

No hardware access, no serial ports, no runtime integration.
"""

import math
import unittest
from typing import List, Tuple

from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
)
from navigation.coverage_validator import (
    CandidateCoverageValidator,
    CoverageStatus,
    PointObservability,
)
from navigation.geometry import CartDimensions, Point2D, Pose2D
from navigation.lidar_scan_snapshot import LidarRay, LidarScanSnapshot
from navigation.swept_path_validator import ValidationStatus


def _make_arc_scan(
    start_deg: float,
    end_deg: float,
    step_deg: float = 2.0,
    distance_mm: float = 3000.0,
    quality: int = 15,
) -> List[Tuple[int, float, float]]:
    """
    Generates deterministic synthetic raw scan tuples (quality, angle_deg, distance_mm)
    spanning [start_deg, end_deg] inclusive (angles normalized modulo 360).
    """
    pts: List[Tuple[int, float, float]] = []
    angle = start_deg
    while angle <= end_deg + 1e-9:
        pts.append((quality, angle % 360.0, distance_mm))
        angle += step_deg
    return pts


class TestCandidateCoverageValidation(unittest.TestCase):
    """Comprehensive offline tests for candidate-specific LiDAR coverage validation."""

    def setUp(self) -> None:
        self.start = Pose2D(0.0, 0.0, 0.0)
        self.generator = CandidateTrajectoryGenerator(default_margin=0.05)
        self.coverage_validator = self.generator.coverage_validator

    # ------------------------------------------------------------------ #
    # 1. Points concentrated in a narrow angular region                   #
    # ------------------------------------------------------------------ #

    def test_concentrated_points_rejected_as_unknown_space(self) -> None:
        """
        100 valid points concentrated inside a 5-degree narrow arc pass scalar
        has_sufficient_points(10) yet MUST be rejected as UNKNOWN_SPACE by
        candidate-specific coverage validation.
        """
        concentrated_scan = [(15, i * 0.05, 3000.0) for i in range(100)]
        snapshot = LidarScanSnapshot.from_raw_scan(
            concentrated_scan, sequence_number=1, timestamp_monotonic=100.0
        )

        # Scalar point count is high, proving count != coverage
        self.assertTrue(snapshot.has_sufficient_points(min_points=10))
        self.assertEqual(snapshot.usable_point_count, 100)

        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        result = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            now_monotonic=100.2,
        )

        self.assertEqual(result.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(result.is_geometrically_clear)
        self.assertFalse(result.validation_result.is_safe)
        self.assertEqual(result.validation_result.status, ValidationStatus.INVALID_INPUT)
        self.assertIsNotNone(result.coverage_result)
        self.assertFalse(result.coverage_result.is_covered)
        self.assertEqual(result.coverage_result.status, CoverageStatus.INSUFFICIENT_COVERAGE)
        self.assertGreater(result.coverage_result.angular_gap_count, 0)
        self.assertGreater(result.coverage_result.max_encountered_gap_deg, 350.0)

    # ------------------------------------------------------------------ #
    # 2. Adequate observations along a candidate path                     #
    # ------------------------------------------------------------------ #

    def test_adequate_forward_observations_cover_straight_without_rear_sector(self) -> None:
        """
        Verifies adequate candidate-specific observations without requiring rear
        sector visibility (where the Raspberry Pi occludes the LiDAR):
        - Nominal straight sweep (margin=0.0) is covered by forward-only [-75, +75] deg.
        - Padded straight sweep (margin=0.05, including side margins) is covered by
          [-155, +155] deg while the entire 50-degree rear sector (155..205 deg) is absent.
        """
        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)

        # 2a. Nominal forward sweep (margin=0.0): forward-only [-75, +75] deg suffices
        forward_only_scan = _make_arc_scan(-75.0, 75.0, step_deg=2.0, distance_mm=3000.0)
        snap_fwd = LidarScanSnapshot.from_raw_scan(
            forward_only_scan, sequence_number=2, timestamp_monotonic=100.0
        )
        res_nom = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snap_fwd,
            margin=0.0,
            now_monotonic=100.2,
        )
        self.assertEqual(
            res_nom.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )
        self.assertTrue(res_nom.is_geometrically_clear)
        self.assertTrue(res_nom.coverage_result.is_covered)
        self.assertEqual(
            res_nom.coverage_result.status,
            CoverageStatus.ADEQUATE_PROVISIONAL_COVERAGE,
        )

        # 2b. Padded sweep (margin=0.05): covered when rear [155..205 deg] is completely missing
        no_rear_scan = _make_arc_scan(-155.0, 155.0, step_deg=2.0, distance_mm=3000.0)
        snap_no_rear = LidarScanSnapshot.from_raw_scan(
            no_rear_scan, sequence_number=20, timestamp_monotonic=100.0
        )
        res_pad = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snap_no_rear,
            margin=0.05,
            now_monotonic=100.2,
        )
        self.assertEqual(
            res_pad.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )
        self.assertTrue(res_pad.is_geometrically_clear)
        self.assertIsNotNone(res_pad.coverage_result)
        self.assertTrue(res_pad.coverage_result.is_covered)
        self.assertEqual(res_pad.coverage_result.angular_gap_count, 0)
        self.assertEqual(res_pad.coverage_result.occluded_count, 0)
        self.assertEqual(res_pad.coverage_result.missing_observation_count, 0)
        self.assertGreater(res_pad.coverage_result.evaluated_sample_count, 0)
        self.assertEqual(
            res_pad.coverage_result.observed_free_count,
            res_pad.coverage_result.evaluated_sample_count,
        )

    # ------------------------------------------------------------------ #
    # 3. Angular gaps intersecting the candidate footprint                #
    # ------------------------------------------------------------------ #

    def test_forward_angular_gap_rejects_candidate_without_claiming_dropped_packets(self) -> None:
        """
        A dense 360-degree scan (170+ points) with a 20-degree unobserved angular
        gap straight ahead (-10 deg to +10 deg) rejects the straight candidate as
        UNKNOWN_SPACE without falsely labeling the gap as dropped packets.
        """
        raw_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (deg < 10 or deg > 350)
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=3, timestamp_monotonic=100.0
        )
        self.assertGreater(snapshot.usable_point_count, 160)

        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        result = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            now_monotonic=100.2,
        )

        self.assertEqual(result.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(result.is_geometrically_clear)
        self.assertFalse(result.validation_result.is_safe)
        self.assertIsNotNone(result.coverage_result)
        self.assertFalse(result.coverage_result.is_covered)
        self.assertGreater(result.coverage_result.angular_gap_count, 0)
        self.assertEqual(
            result.coverage_result.first_uncovered_cause,
            PointObservability.ANGULAR_GAP,
        )
        self.assertAlmostEqual(result.coverage_result.max_encountered_gap_deg, 20.0, places=1)
        # Never falsely label angular gaps as dropped packets
        self.assertNotIn("dropped", result.reason.lower())
        self.assertNotIn("packet", result.reason.lower())

    def test_rear_angular_gap_does_not_reject_straight_forward_candidate(self) -> None:
        """
        A 40-degree unobserved gap directly behind the cart (160 deg to 200 deg,
        e.g. Raspberry Pi rear occlusion) does NOT intersect a forward straight
        candidate's swept footprint and therefore does not reject it.
        """
        raw_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (160 <= deg <= 200)
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=4, timestamp_monotonic=100.0
        )

        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        result = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            now_monotonic=100.2,
        )

        self.assertEqual(
            result.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )
        self.assertTrue(result.coverage_result.is_covered)

    # ------------------------------------------------------------------ #
    # 4. Missing measurements                                             #
    # ------------------------------------------------------------------ #

    def test_missing_measurements_never_treated_as_free_space(self) -> None:
        """
        Empty scan, single-ray scan, and None snapshot must all fail coverage
        and produce UNKNOWN_SPACE with ValidationResult.is_safe == False.
        """
        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)

        # 4a. Empty scan (0 valid rays)
        empty_snap = LidarScanSnapshot.from_raw_scan(
            [], sequence_number=5, timestamp_monotonic=100.0
        )
        res_empty = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=empty_snap,
            now_monotonic=100.2,
        )
        self.assertEqual(res_empty.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_empty.is_geometrically_clear)
        self.assertFalse(res_empty.validation_result.is_safe)
        self.assertGreater(res_empty.coverage_result.missing_observation_count, 0)
        self.assertEqual(
            res_empty.coverage_result.first_uncovered_cause,
            PointObservability.MISSING_OBSERVATIONS,
        )

        # 4b. Single valid ray (cannot cover a 2D footprint)
        single_ray_snap = LidarScanSnapshot.from_raw_scan(
            [(15, 0.0, 3000.0)], sequence_number=6, timestamp_monotonic=100.0
        )
        res_single = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=single_ray_snap,
            now_monotonic=100.2,
        )
        self.assertEqual(res_single.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_single.is_geometrically_clear)
        self.assertFalse(res_single.validation_result.is_safe)

        # 4c. Direct coverage validator call with None snapshot
        cov_none = self.coverage_validator.validate_trajectory_coverage(
            trajectory=traj, snapshot=None, margin=0.05
        )
        self.assertFalse(cov_none.is_covered)
        self.assertEqual(cov_none.status, CoverageStatus.INSUFFICIENT_COVERAGE)
        self.assertTrue(cov_none.is_provisional)

    # ------------------------------------------------------------------ #
    # 5. Occlusion behind measured returns                                #
    # ------------------------------------------------------------------ #

    def test_pure_occlusion_behind_non_colliding_inner_obstacle(self) -> None:
        """
        An obstacle placed strictly inside the inner turning circle of a
        CURVING_LEFT arc does NOT collide with the cart at any pose, yet it
        casts an occlusion shadow across the far end of the curved swept path.
        The candidate MUST be rejected as UNKNOWN_SPACE (occluded), NOT clear.
        """
        # Curving left with R = 0.45 m, margin = 0.0 -> inner left wheel edge sits at
        # radius R - half_width = 0.450 - 0.155 = 0.295 m from ICC (0.0, +0.450).
        # An obstacle at cart-local (0.20, 0.30) is only 0.250 m from ICC (< 0.295 m),
        # so collision is geometrically impossible at every pose along the arc.
        # Relative to LiDAR origin (0.240, 0.0): dx = -0.040, dy = +0.300
        # -> bearing = 97.59 deg, range = 0.3027 m.
        # At arc_length = 0.85 m, the cart's front sweeps across bearing ~96-100 deg
        # at range ~0.85 m (far behind the 0.303 m obstacle return!).
        raw_scan: List[Tuple[int, float, float]] = []
        for deg in range(0, 360, 2):
            if 92 <= deg <= 104:
                # Inner occluder at 300 mm from LiDAR (strictly inside turn radius)
                raw_scan.append((15, float(deg), 300.0))
            else:
                raw_scan.append((15, float(deg), 3000.0))

        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=7, timestamp_monotonic=100.0
        )

        curve_traj = self.generator.generate_curving_candidate(
            self.start,
            direction="left",
            turning_radius_m=0.45,
            arc_length_m=0.85,
        )

        # First confirm mathematically that there is ZERO collision with any supplied point
        col_check = self.generator.validator.validate_trajectory(
            trajectory=curve_traj,
            obstacles=snapshot.cart_local_points,
            margin=0.0,
            auto_densify=True,
        )
        self.assertEqual(col_check.status, ValidationStatus.SAFE)

        # Now evaluate candidate: occlusion behind the inner obstacle must reject as UNKNOWN_SPACE
        eval_res = self.generator.evaluate_candidate(
            path_type=CandidatePathType.CURVING_LEFT,
            trajectory=curve_traj,
            snapshot=snapshot,
            margin=0.0,
            turning_radius_m=0.45,
            now_monotonic=100.2,
        )

        self.assertEqual(eval_res.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(eval_res.is_geometrically_clear)
        self.assertFalse(eval_res.validation_result.is_safe)
        self.assertEqual(eval_res.validation_result.status, ValidationStatus.INVALID_INPUT)
        self.assertIsNotNone(eval_res.coverage_result)
        self.assertFalse(eval_res.coverage_result.is_covered)
        self.assertGreater(eval_res.coverage_result.occluded_count, 0)
        self.assertEqual(
            eval_res.coverage_result.first_uncovered_cause,
            PointObservability.OCCLUDED_BEHIND_RETURN,
        )

    def test_free_space_epsilon_horizon_before_measured_return(self) -> None:
        """
        A valid measured ray provides observed free-space evidence ONLY up to
        (range_m - free_space_epsilon_m). A surface just outside the front
        bumper (no collision) within the epsilon band rejects the candidate as
        UNKNOWN_SPACE, whereas moving the surface past (reach + epsilon) allows
        adequate provisional coverage.
        """
        # Straight forward 0.40 m with margin = 0.0 -> front bumper reaches x = 0.710 m,
        # which is r = 0.470 m directly ahead of LiDAR (0.240, 0.0).
        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)

        # Flat wall at cart-local x = 0.730 m (20 mm clear of front bumper x = 0.710 m,
        # so ZERO collision at any angle!). Along 0 deg, r = 0.490 m, so with default
        # epsilon = 0.050 m the observed free horizon is 0.440 m < 0.470 m (UNKNOWN_SPACE).
        near_wall_scan = [
            (
                15,
                float(deg),
                (490.0 / math.cos(math.radians(deg)))
                if (deg <= 25 or deg >= 335)
                else 3000.0,
            )
            for deg in range(0, 360, 2)
        ]
        near_snap = LidarScanSnapshot.from_raw_scan(
            near_wall_scan, sequence_number=8, timestamp_monotonic=100.0
        )

        res_near = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=near_snap,
            margin=0.0,
            now_monotonic=100.2,
        )
        self.assertEqual(res_near.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_near.validation_result.is_safe)
        self.assertGreater(res_near.coverage_result.occluded_count, 0)

        # Move wall out to r = 0.650 m -> free horizon = 0.600 m > max corner range (0.495 m)
        far_wall_scan = [
            (15, float(deg), 650.0 if (deg <= 25 or deg >= 335) else 3000.0)
            for deg in range(0, 360, 2)
        ]
        far_snap = LidarScanSnapshot.from_raw_scan(
            far_wall_scan, sequence_number=9, timestamp_monotonic=100.0
        )

        res_far = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=far_snap,
            margin=0.0,
            now_monotonic=100.2,
        )
        self.assertEqual(
            res_far.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )
        self.assertTrue(res_far.coverage_result.is_covered)

    def test_duplicate_bearing_uses_conservative_minimum_range_for_occlusion(self) -> None:
        """
        If two valid rays share the exact same bearing (one near, one far),
        the nearer return MUST conservatively occlude space behind it.
        """
        raw_scan = [(15, float(deg), 3000.0) for deg in range(0, 360, 2)]
        # Add nearer returns at 0 deg and 2 deg (490 mm -> no collision for margin=0,
        # but within epsilon horizon of 0.470 m reach)
        raw_scan.append((15, 0.0, 490.0))
        raw_scan.append((15, 2.0, 490.0))

        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=10, timestamp_monotonic=100.0
        )
        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)

        cov_res = self.coverage_validator.validate_trajectory_coverage(
            trajectory=traj, snapshot=snapshot, margin=0.0
        )
        self.assertFalse(cov_res.is_covered)
        self.assertGreater(cov_res.occluded_count, 0)

    # ------------------------------------------------------------------ #
    # 6. Collision versus unknown-space distinction                       #
    # ------------------------------------------------------------------ #

    def test_collision_remains_distinct_from_unknown_space_when_wall_blocks_path(self) -> None:
        """
        When a measured LiDAR return lies directly inside the candidate's swept
        footprint, the candidate MUST evaluate to COLLISION (not UNKNOWN_SPACE),
        even though space behind that wall is also occluded.
        """
        # Wall directly ahead at 260 mm from LiDAR -> cart-local x = 0.240 + 0.260 = 0.500 m
        # Straight candidate sweeps to x = 0.710 m -> confirmed COLLISION.
        wall_scan = [
            (15, float(deg), 260.0 if (deg <= 20 or deg >= 340) else 3000.0)
            for deg in range(0, 360, 2)
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(
            wall_scan, sequence_number=11, timestamp_monotonic=100.0
        )

        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        result = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            now_monotonic=100.2,
        )

        self.assertEqual(result.evaluation, CandidateSafetyEvaluation.COLLISION)
        self.assertFalse(result.is_geometrically_clear)
        self.assertFalse(result.validation_result.is_safe)
        self.assertEqual(result.validation_result.status, ValidationStatus.COLLISION)

    # ------------------------------------------------------------------ #
    # 7. Different coverage outcomes for different candidate paths        #
    # ------------------------------------------------------------------ #

    def test_candidate_specific_coverage_differentiates_left_straight_and_right(self) -> None:
        """
        On a single snapshot with an unobserved angular gap on the left side
        [+70 deg, +115 deg], CURVING_LEFT sweeps into the unobserved region and
        MUST be rejected as UNKNOWN_SPACE, while STRAIGHT_FORWARD and
        CURVING_RIGHT stay inside the observed region and evaluate as
        GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS.
        """
        raw_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (70 <= deg <= 115)
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=12, timestamp_monotonic=100.0
        )

        results = self.generator.generate_and_evaluate_all_candidates(
            start_pose=self.start,
            snapshot=snapshot,
            turning_radius_m=0.50,
            straight_distance_m=0.40,
            turn_arc_length_m=0.60,
            margin=0.0,
            now_monotonic=100.2,
        )
        straight_eval, left_eval, right_eval = results

        self.assertEqual(
            straight_eval.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )
        self.assertTrue(straight_eval.coverage_result.is_covered)

        self.assertEqual(left_eval.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(left_eval.is_geometrically_clear)
        self.assertFalse(left_eval.validation_result.is_safe)
        self.assertFalse(left_eval.coverage_result.is_covered)
        self.assertGreater(left_eval.coverage_result.angular_gap_count, 0)

        self.assertEqual(
            right_eval.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )
        self.assertTrue(right_eval.coverage_result.is_covered)

    # ------------------------------------------------------------------ #
    # 8. Provisional calibration status                                   #
    # ------------------------------------------------------------------ #

    def test_provisional_calibration_status_and_offset_preserved(self) -> None:
        """
        Verifies that coverage results preserve provisional calibration status,
        use the approximate (+0.240 m, 0.000 m) mounting offset, and explicitly
        state that provisional results do NOT authorize physical movement.
        """
        raw_scan = [(15, float(deg), 3000.0) for deg in range(0, 360, 2)]
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=13, timestamp_monotonic=100.0
        )

        self.assertTrue(snapshot.is_provisional)
        self.assertAlmostEqual(snapshot.dimensions.lidar_x_offset, 0.240, places=3)
        self.assertAlmostEqual(snapshot.dimensions.lidar_y_offset, 0.000, places=3)
        self.assertIsInstance(snapshot.valid_rays, tuple)
        self.assertEqual(len(snapshot.valid_rays), 180)
        self.assertIsInstance(snapshot.valid_rays[0], LidarRay)

        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        eval_res = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            now_monotonic=100.2,
        )

        self.assertIsNotNone(eval_res.coverage_result)
        self.assertTrue(eval_res.coverage_result.is_provisional)
        self.assertIn("PROVISIONAL", eval_res.coverage_result.reason)
        self.assertIn("does NOT authorize physical movement", eval_res.coverage_result.reason)
        self.assertIn("does not authorize physical movement", eval_res.reason)
        self.assertIn("coverage_result", eval_res.as_dict())
        self.assertTrue(eval_res.as_dict()["coverage_result"]["is_provisional"])

    # ------------------------------------------------------------------ #
    # 9. Invalid, malformed, and filtered measurements                    #
    # ------------------------------------------------------------------ #

    def test_invalid_and_filtered_forward_measurements_never_count_as_free_space(self) -> None:
        """
        If the forward sector contains ONLY malformed, NaN, Inf, negative,
        low-quality, near-field, or far-field readings (while the rear sector
        has 100 valid readings), none of the rejected forward measurements may
        provide free-space coverage. The forward candidate MUST be rejected as
        UNKNOWN_SPACE.
        """
        # 100 valid points strictly in the rear sector [140 deg, 220 deg]
        rear_valid = _make_arc_scan(140.0, 220.0, step_deg=0.8, distance_mm=3000.0)

        # Forward sector populated exclusively with rejected / malformed entries
        bad_forward = [
            (3, 0.0, 3000.0),               # Low quality (Q=3 < 10)
            (5, 10.0, 3000.0),              # Low quality
            (15, 20.0, 40.0),               # Near-field (<= 60 mm)
            (15, 340.0, 60.0),              # Near-field boundary (<= 60 mm)
            (15, 350.0, 9500.0),            # Far-field (> 8000 mm)
            (15, float("nan"), 3000.0),     # NaN angle
            (15, 5.0, float("inf")),        # Inf distance
            (15, -5.0, 3000.0),             # Negative angle
            (15, 15.0, -500.0),             # Negative distance
            ("bad", "tuple", "values"),     # Non-numeric
            (15, 30.0),                     # Too short tuple
        ]

        snapshot = LidarScanSnapshot.from_raw_scan(
            rear_valid + bad_forward,
            sequence_number=14,
            timestamp_monotonic=100.0,
        )

        # Confirm rear points survived and all bad forward entries were excluded from valid_rays
        self.assertGreaterEqual(snapshot.usable_point_count, 100)
        self.assertTrue(snapshot.has_sufficient_points(min_points=10))
        self.assertEqual(len(snapshot.valid_rays), snapshot.usable_point_count)
        for ray in snapshot.valid_rays:
            self.assertGreaterEqual(ray.angle_deg, 139.0)
            self.assertLessEqual(ray.angle_deg, 221.0)

        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        eval_res = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            now_monotonic=100.2,
        )

        self.assertEqual(eval_res.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(eval_res.is_geometrically_clear)
        self.assertFalse(eval_res.validation_result.is_safe)
        self.assertFalse(eval_res.coverage_result.is_covered)
        self.assertGreater(eval_res.coverage_result.angular_gap_count, 0)

    # ------------------------------------------------------------------ #
    # 10. Configuration validation, immutability, & safety invariants     #
    # ------------------------------------------------------------------ #

    def test_coverage_validator_rejects_invalid_configuration_and_empty_trajectory(self) -> None:
        """Verifies strict validation of configuration parameters and empty inputs."""
        with self.assertRaises(ValueError):
            CandidateCoverageValidator(max_angular_gap_deg=0.0)
        with self.assertRaises(ValueError):
            CandidateCoverageValidator(max_angular_gap_deg=360.0)
        with self.assertRaises(ValueError):
            CandidateCoverageValidator(free_space_epsilon_m=-0.01)
        with self.assertRaises(ValueError):
            CandidateCoverageValidator(sample_step_m=0.0)

        snapshot = LidarScanSnapshot.from_raw_scan(
            [(15, float(deg), 3000.0) for deg in range(0, 360, 2)],
            sequence_number=15,
            timestamp_monotonic=100.0,
        )

        # Empty trajectory returns INVALID_INPUT with is_covered=False
        empty_res = self.coverage_validator.validate_trajectory_coverage(
            trajectory=[], snapshot=snapshot
        )
        self.assertEqual(empty_res.status, CoverageStatus.INVALID_INPUT)
        self.assertFalse(empty_res.is_covered)

        # Negative margin returns INVALID_INPUT with is_covered=False
        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        bad_margin_res = self.coverage_validator.validate_trajectory_coverage(
            trajectory=traj, snapshot=snapshot, margin=-0.1
        )
        self.assertEqual(bad_margin_res.status, CoverageStatus.INVALID_INPUT)
        self.assertFalse(bad_margin_res.is_covered)

        # valid_rays tuple on snapshot is immutable
        with self.assertRaises(TypeError):
            snapshot.valid_rays[0] = None  # type: ignore[index]

    # ------------------------------------------------------------------ #
    # 11. Audit Regression Tests: Lateral/Rear Sweep, Wrap-Around, Guards #
    # ------------------------------------------------------------------ #

    def test_curving_left_physical_side_and_rear_outswing_checked_under_margin(self) -> None:
        """
        Regression for Phase 2.5.1.1 Critical Finding 1:
        During CURVING_LEFT (R=0.80 m, margin=0.05 m):
        - Solid physical left frame enters (+0.263, +0.178) [bearing ~82.5 deg from LiDAR].
        - Physical rear-right corner swings laterally to (+0.016, -0.158) [bearing ~215.2 deg].
        Neither newly entered region may be excluded from coverage validation.
        """
        curve_left = self.generator.generate_curving_candidate(
            self.start, direction="left", turning_radius_m=0.80, arc_length_m=0.45
        )

        # Gap directly over bearing ~82.5 deg (75..92 deg) -> left physical frame sweep
        left_gap_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (75 <= deg <= 92)
        ]
        snap_left_gap = LidarScanSnapshot.from_raw_scan(
            left_gap_scan, sequence_number=21, timestamp_monotonic=100.0
        )
        res_left_gap = self.generator.evaluate_candidate(
            path_type=CandidatePathType.CURVING_LEFT,
            trajectory=curve_left,
            snapshot=snap_left_gap,
            margin=0.05,
            turning_radius_m=0.80,
            now_monotonic=100.2,
        )
        self.assertEqual(res_left_gap.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_left_gap.validation_result.is_safe)
        self.assertGreater(res_left_gap.coverage_result.angular_gap_count, 0)

        # Gap directly over bearing ~215 deg (208..224 deg) -> rear-right corner outswing
        rear_right_gap_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (208 <= deg <= 224)
        ]
        snap_rr_gap = LidarScanSnapshot.from_raw_scan(
            rear_right_gap_scan, sequence_number=22, timestamp_monotonic=100.0
        )
        res_rr_gap = self.generator.evaluate_candidate(
            path_type=CandidatePathType.CURVING_LEFT,
            trajectory=curve_left,
            snapshot=snap_rr_gap,
            margin=0.05,
            turning_radius_m=0.80,
            now_monotonic=100.2,
        )
        self.assertEqual(res_rr_gap.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_rr_gap.validation_result.is_safe)
        self.assertGreater(res_rr_gap.coverage_result.angular_gap_count, 0)

    def test_curving_right_physical_side_and_rear_outswing_checked_under_margin(self) -> None:
        """
        Mirror regression for CURVING_RIGHT (R=0.80 m, margin=0.05 m):
        - Solid physical right frame enters (+0.263, -0.178) [bearing ~277.5 deg].
        - Physical rear-left corner swings laterally to (+0.016, +0.158) [bearing ~144.8 deg].
        Both newly entered regions MUST be coverage-validated.
        """
        curve_right = self.generator.generate_curving_candidate(
            self.start, direction="right", turning_radius_m=0.80, arc_length_m=0.45
        )

        # Gap over bearing ~277.5 deg (268..285 deg) -> right physical frame sweep
        right_gap_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (268 <= deg <= 285)
        ]
        snap_right_gap = LidarScanSnapshot.from_raw_scan(
            right_gap_scan, sequence_number=23, timestamp_monotonic=100.0
        )
        res_right_gap = self.generator.evaluate_candidate(
            path_type=CandidatePathType.CURVING_RIGHT,
            trajectory=curve_right,
            snapshot=snap_right_gap,
            margin=0.05,
            turning_radius_m=0.80,
            now_monotonic=100.2,
        )
        self.assertEqual(res_right_gap.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_right_gap.validation_result.is_safe)

        # Gap over bearing ~145 deg (136..152 deg) -> rear-left corner outswing
        rl_gap_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (136 <= deg <= 152)
        ]
        snap_rl_gap = LidarScanSnapshot.from_raw_scan(
            rl_gap_scan, sequence_number=24, timestamp_monotonic=100.0
        )
        res_rl_gap = self.generator.evaluate_candidate(
            path_type=CandidatePathType.CURVING_RIGHT,
            trajectory=curve_right,
            snapshot=snap_rl_gap,
            margin=0.05,
            turning_radius_m=0.80,
            now_monotonic=100.2,
        )
        self.assertEqual(res_rl_gap.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_rl_gap.validation_result.is_safe)

    def test_exact_safety_margin_coverage_boundary(self) -> None:
        """
        Verifies that expanding footprint by margin=0.05 m causes an unobserved
        side corridor (bearing +75..+110 deg) to reject the candidate, whereas
        the nominal footprint (margin=0.0, max bearing +65.7 deg) stays inside
        the observed region and passes.
        """
        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        # Observed everywhere EXCEPT [+75..+110 deg] (covers side margin beside x=0.24..0.31)
        side_gap_scan = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (75 <= deg <= 110)
        ]
        snapshot = LidarScanSnapshot.from_raw_scan(
            side_gap_scan, sequence_number=25, timestamp_monotonic=100.0
        )

        # Nominal footprint (margin=0.0): stays within [-65.7, +65.7] deg -> covered
        res_nom = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            margin=0.0,
            now_monotonic=100.2,
        )
        self.assertEqual(
            res_nom.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )

        # Padded footprint (margin=0.05): side margin enters +75..+110 deg gap -> UNKNOWN_SPACE
        res_pad = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=snapshot,
            margin=0.05,
            now_monotonic=100.2,
        )
        self.assertEqual(res_pad.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(res_pad.validation_result.is_safe)
        self.assertGreater(res_pad.coverage_result.angular_gap_count, 0)

    def test_zero_360_wrap_around_gap_and_duplicate_ray_merging(self) -> None:
        """
        Verifies circular wrap-around across 0 / 360 deg:
        - 8-degree gap crossing 0 deg (356..4 deg) passes under 10-degree limit.
        - 12-degree gap crossing 0 deg (354..6 deg) fails as ANGULAR_GAP.
        - Cross-seam near-duplicate rays at 359.9999999995 deg (near) and 0.0 deg (far)
          merge conservatively to the nearer range.
        """
        traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)

        # 8-degree wrap-around gap (356 -> 4 deg) <= 10 deg -> covered
        scan_8 = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (deg < 4 or deg > 356)
        ]
        snap_8 = LidarScanSnapshot.from_raw_scan(
            scan_8, sequence_number=26, timestamp_monotonic=100.0
        )
        cov_8 = self.coverage_validator.validate_trajectory_coverage(
            trajectory=traj, snapshot=snap_8, margin=0.0, max_angular_gap_deg=10.0
        )
        self.assertTrue(cov_8.is_covered)
        self.assertAlmostEqual(cov_8.max_encountered_gap_deg, 8.0, places=1)

        # 12-degree wrap-around gap (354 -> 6 deg) > 10 deg -> rejected
        scan_12 = [
            (15, float(deg), 3000.0)
            for deg in range(0, 360, 2)
            if not (deg < 6 or deg > 354)
        ]
        snap_12 = LidarScanSnapshot.from_raw_scan(
            scan_12, sequence_number=27, timestamp_monotonic=100.0
        )
        cov_12 = self.coverage_validator.validate_trajectory_coverage(
            trajectory=traj, snapshot=snap_12, margin=0.0, max_angular_gap_deg=10.0
        )
        self.assertFalse(cov_12.is_covered)
        self.assertEqual(cov_12.first_uncovered_cause, PointObservability.ANGULAR_GAP)
        self.assertAlmostEqual(cov_12.max_encountered_gap_deg, 12.0, places=1)

        # Cross-seam near-duplicate rays: 0.0 deg at 3000 mm + 359.9999999995 deg at 490 mm
        seam_scan = [(15, float(deg), 3000.0) for deg in range(0, 360, 2)]
        seam_scan.append((15, 359.9999999995, 490.0))
        snap_seam = LidarScanSnapshot.from_raw_scan(
            seam_scan, sequence_number=28, timestamp_monotonic=100.0
        )
        angles, ranges = CandidateCoverageValidator._build_conservative_ray_index(snap_seam)
        self.assertAlmostEqual(angles[0], 0.0, places=9)
        self.assertAlmostEqual(ranges[0], 0.490, places=4)

    def test_adjacent_rays_with_asymmetric_ranges_and_isolated_exact_hit(self) -> None:
        """
        Verifies:
        1. Between two adjacent rays with asymmetric ranges (0.45 m and 3.00 m),
           points beyond min(d_prev, d_next)*cos(gap/2) - epsilon are OCCLUDED_BEHIND_RETURN.
        2. An exact bearing hit on an isolated ray surrounded by > max_angular_gap_deg
           on BOTH sides is rejected as ANGULAR_GAP.
        """
        # Asymmetric adjacent rays at 0 deg (0.45 m) and 4 deg (3.00 m)
        obs_asym, gap_asym = CandidateCoverageValidator._classify_polar_point(
            phi_deg=2.0,
            r_m=0.43,
            angles_deg=[0.0, 4.0, 8.0],
            min_ranges_m=[0.45, 3.00, 3.00],
            max_angular_gap_deg=10.0,
            free_space_epsilon_m=0.05,
        )
        self.assertEqual(obs_asym, PointObservability.OCCLUDED_BEHIND_RETURN)
        self.assertAlmostEqual(gap_asym, 4.0, places=3)

        # Isolated exact-hit ray at 0 deg surrounded by 180-deg gaps on both sides
        obs_iso, gap_iso = CandidateCoverageValidator._classify_polar_point(
            phi_deg=0.0,
            r_m=0.50,
            angles_deg=[0.0, 180.0],
            min_ranges_m=[3.00, 3.00],
            max_angular_gap_deg=10.0,
            free_space_epsilon_m=0.05,
        )
        self.assertEqual(obs_iso, PointObservability.ANGULAR_GAP)
        self.assertAlmostEqual(gap_iso, 180.0, places=1)

    def test_narrow_single_ray_occlusion_shadow_caught_analytically(self) -> None:
        """
        A single narrow ray returning at 300 mm along 92.5 deg (strictly inside
        the inner turn circle of CURVING_LEFT R=0.45 m: 0.272 m < 0.295 m from ICC
        -> ZERO collision) casts a narrow shadow across the far swept footprint
        (which sweeps past 93.9 deg at arc=0.85 m). Analytical ray-vs-OBB occlusion
        checking guarantees detection even for a single isolated ray.
        """
        raw_scan = [(15, float(deg), 3000.0) for deg in range(0, 360, 2)]
        raw_scan.append((15, 92.5, 300.0))
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=29, timestamp_monotonic=100.0
        )

        curve_traj = self.generator.generate_curving_candidate(
            self.start, direction="left", turning_radius_m=0.45, arc_length_m=0.85
        )
        col_res = self.generator.validator.validate_trajectory(
            trajectory=curve_traj,
            obstacles=snapshot.cart_local_points,
            margin=0.0,
            auto_densify=True,
        )
        self.assertEqual(col_res.status, ValidationStatus.SAFE)

        eval_res = self.generator.evaluate_candidate(
            path_type=CandidatePathType.CURVING_LEFT,
            trajectory=curve_traj,
            snapshot=snapshot,
            margin=0.0,
            turning_radius_m=0.45,
            now_monotonic=100.2,
        )
        self.assertEqual(eval_res.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(eval_res.validation_result.is_safe)
        self.assertGreater(eval_res.coverage_result.occluded_count, 0)

    def test_coordinate_frame_and_dimension_mismatch_guards(self) -> None:
        """
        Verifies defensive guards against:
        1. Silently evaluating a world-frame trajectory (start_pose != (0,0,0))
           against a cart-local snapshot.
        2. Silently mixing mismatched CartDimensions between snapshot and validator.
        """
        raw_scan = [(15, float(deg), 3000.0) for deg in range(0, 360, 2)]
        snapshot = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=30, timestamp_monotonic=100.0
        )

        # 1. Non-origin world-frame trajectory
        world_traj = self.generator.generate_straight_candidate(
            Pose2D(1.0, 2.0, math.pi / 2), distance_m=0.40
        )
        res_world = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=world_traj,
            snapshot=snapshot,
            now_monotonic=100.2,
        )
        self.assertEqual(res_world.evaluation, CandidateSafetyEvaluation.INVALID_CONFIGURATION)
        self.assertFalse(res_world.is_geometrically_clear)
        self.assertFalse(res_world.validation_result.is_safe)
        self.assertEqual(res_world.coverage_result.status, CoverageStatus.INVALID_INPUT)

        # 2. Mismatched CartDimensions
        custom_dims = CartDimensions(lidar_x_offset=0.500)
        snap_custom = LidarScanSnapshot.from_raw_scan(
            raw_scan, sequence_number=31, timestamp_monotonic=100.0, dimensions=custom_dims
        )
        local_traj = self.generator.generate_straight_candidate(self.start, distance_m=0.40)
        res_mismatch = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=local_traj,
            snapshot=snap_custom,
            now_monotonic=100.2,
        )
        self.assertEqual(res_mismatch.evaluation, CandidateSafetyEvaluation.INVALID_CONFIGURATION)
        self.assertFalse(res_mismatch.is_geometrically_clear)
        self.assertFalse(res_mismatch.validation_result.is_safe)
        self.assertEqual(res_mismatch.coverage_result.status, CoverageStatus.INVALID_INPUT)

    # ------------------------------------------------------------------ #
    # 12. Phase 2.5.1.4 Defensive Hardening Regression Tests              #
    # ------------------------------------------------------------------ #

    def test_lidar_ray_direct_construction_rejects_invalid_values(self) -> None:
        """
        Phase 2.5.1.4 hardening: direct LidarRay construction must reject
        non-finite angles, non-finite ranges, zero range, and negative ranges.
        """
        pt = Point2D(1.0, 0.0)

        # Valid direct construction succeeds
        valid = LidarRay(angle_deg=0.0, range_m=1.0, quality=15, cart_local_point=pt)
        self.assertAlmostEqual(valid.range_m, 1.0)

        # Invalid ranges: NaN, +inf, -inf, zero, negative
        for bad_range in (float("nan"), float("inf"), float("-inf"), 0.0, -0.5, True):
            with self.subTest(bad_range=bad_range):
                with self.assertRaises(ValueError):
                    LidarRay(angle_deg=0.0, range_m=bad_range, quality=15, cart_local_point=pt)

        # Invalid angles: NaN, +inf, -inf, bool
        for bad_angle in (float("nan"), float("inf"), float("-inf"), False):
            with self.subTest(bad_angle=bad_angle):
                with self.assertRaises(ValueError):
                    LidarRay(angle_deg=bad_angle, range_m=1.0, quality=15, cart_local_point=pt)

    def test_exact_point_to_segment_distance_projection_and_edge_cases(self) -> None:
        """
        Phase 2.5.1.4 hardening: verifies exact point-to-segment distance when
        the closest point lies away from the midpoint, when projection clamps
        to endpoints, and for degenerate zero-length segments.
        """
        dist_fn = CandidateCoverageValidator._point_to_segment_distance

        # Closest point away from midpoint (t = 0.8205 on CartMate's actual left chassis edge):
        # LiDAR origin (0.240, 0.0) to segment [(-0.080, 0.155), (0.310, 0.155)].
        # Exact perpendicular distance is 0.155 m (smaller than endpoints 0.356/0.170 and midpoint 0.199).
        d_left_edge = dist_fn(0.240, 0.0, -0.080, 0.155, 0.310, 0.155)
        self.assertAlmostEqual(d_left_edge, 0.155, places=9)

        # Closest point at t = 0.2 (away from midpoint on slanted segment [(0, 1), (1, 1)])
        d_quarter = dist_fn(0.2, 0.0, 0.0, 1.0, 1.0, 1.0)
        self.assertAlmostEqual(d_quarter, 1.0, places=9)

        # Projection clamped to start endpoint (t < 0)
        d_clamp_a = dist_fn(-1.0, 0.0, 0.0, 0.0, 2.0, 0.0)
        self.assertAlmostEqual(d_clamp_a, 1.0, places=9)

        # Projection clamped to end endpoint (t > 1)
        d_clamp_b = dist_fn(5.0, 4.0, 0.0, 0.0, 2.0, 0.0)
        self.assertAlmostEqual(d_clamp_b, 5.0, places=9)

        # Degenerate zero-length segment (A == B)
        d_zero = dist_fn(3.0, 4.0, 0.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(d_zero, 5.0, places=9)

    def test_dense_occlusion_chord_probing_catches_t_junction_and_tangential_hits(self) -> None:
        """
        Phase 2.5.1.4 hardening:
        1. Non-convex trailing-rear-margin T-junction case:
           A ray from LiDAR (+0.240, 0.0) toward (-0.130, +0.205) (bearing ~151.01 deg)
           with d_m=0.20 m, epsilon=0.05 m (d_free=0.15 m) has:
           - t_occ_start=0.15 m inside the excluded nominal chassis,
           - chord midpoint=0.2865 m inside the excluded nominal chassis,
           - t_exit=0.4230 m inside the excluded trailing rear margin,
           while crossing the NON-EXCLUDED left side-margin strip [0.320 m, 0.366 m].
           Dense chord probing MUST detect this occluded non-excluded segment.
        2. Tangential zero-length corner intersection (t_enter == t_exit > d_free)
           MUST be conservatively detected as occluded.
        """
        dims = CartDimensions()
        cv = CandidateCoverageValidator(geometry=dims, sample_step_m=0.04)
        poses = [Pose2D(0.0, 0.0, 0.0)]

        # 1. Non-convex T-junction ray along atan2(0.205, -0.370) ~= 151.008 deg
        t_junction_angle = math.degrees(math.atan2(0.205, -0.370)) % 360.0
        occ_pt = cv._find_analytical_ray_occlusion(
            poses=poses,
            margin=0.05,
            angles_deg=[t_junction_angle],
            min_ranges_m=[0.20],
            dims=dims,
            free_space_epsilon_m=0.05,
        )
        self.assertIsNotNone(occ_pt)
        # Returned occluded point must lie inside the non-excluded left side-margin strip
        self.assertGreaterEqual(occ_pt.x, dims.x_rear - 1e-9)
        self.assertLessEqual(occ_pt.x, dims.x_front + 1e-9)
        self.assertGreater(occ_pt.y, dims.y_left)
        self.assertLessEqual(occ_pt.y, dims.y_left + 0.05 + 1e-9)

        # 2. Tangential / zero-length corner hit on a future pose outside initial chassis:
        # At pose (0.40, 0.0, 0.0) with margin=0.0, front-left corner is (0.710, 0.155).
        # A ray aimed from LiDAR (0.240, 0.0) directly at (0.710, 0.155) grazing the corner
        # (or passing tangentially along y=0.155 for a single-point touch at corner) with
        # a short return (d_m=0.30 m, epsilon=0.05 -> d_free=0.25 m < corner range 0.495 m)
        # must be detected conservatively.
        future_poses = [Pose2D(0.0, 0.0, 0.0), Pose2D(0.40, 0.0, 0.0)]
        corner_angle = math.degrees(math.atan2(0.155, 0.710 - 0.240)) % 360.0
        occ_corner = cv._find_analytical_ray_occlusion(
            poses=future_poses,
            margin=0.0,
            angles_deg=[corner_angle],
            min_ranges_m=[0.30],
            dims=dims,
            free_space_epsilon_m=0.05,
        )
        self.assertIsNotNone(occ_corner)
        self.assertGreater(occ_corner.x, dims.x_front)


if __name__ == "__main__":
    unittest.main()
