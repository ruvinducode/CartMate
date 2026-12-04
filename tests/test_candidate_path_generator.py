"""
CartMate Candidate Trajectory Generator Unit Tests (Phase 2.4)
==============================================================
Offline unit test suite for `navigation.candidate_path_generator`.
Verifies straight and curving candidate generation, explicit unverified
turning radius parameters, swept-path collision validation, and separation
of UNKNOWN_SPACE from COLLISION.
"""

import math
import unittest

from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
    EvaluatedCandidate,
)
from navigation.geometry import CartDimensions, Point2D, Pose2D
from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.swept_path_validator import SweptPathValidator


class TestCandidateTrajectoryGenerator(unittest.TestCase):
    """Test suite for candidate path generation and safety evaluation."""

    def setUp(self) -> None:
        self.generator = CandidateTrajectoryGenerator()
        # Unverified explicit hardware test radius
        self.test_turning_radius = 0.80

    def _create_clean_snapshot(
        self,
        points: int = 50,
        distance_mm: float = 3000.0,
        timestamp: float = 100.0,
    ) -> LidarScanSnapshot:
        """Helper to create a fresh, distant LiDAR snapshot with sufficient points."""
        raw_scan = [
            (15, float(i * (360.0 / points)), distance_mm)
            for i in range(points)
        ]
        return LidarScanSnapshot.from_raw_scan(
            raw_scan=raw_scan,
            sequence_number=1,
            timestamp_monotonic=timestamp,
        )

    def test_straight_candidate_generation(self) -> None:
        """Verifies forward straight trajectory generation across varied poses."""
        start = Pose2D(1.0, 2.0, math.pi / 2)  # Facing North
        traj = self.generator.generate_straight_candidate(start, distance_m=0.50)

        self.assertGreater(len(traj), 20)
        self.assertAlmostEqual(traj[0].x, 1.0)
        self.assertAlmostEqual(traj[0].y, 2.0)
        self.assertAlmostEqual(traj[-1].x, 1.0)
        self.assertAlmostEqual(traj[-1].y, 2.50)  # Moved +0.5m along Y
        for p in traj:
            self.assertAlmostEqual(p.theta, math.pi / 2)

    def test_left_and_right_curving_candidate_generation(self) -> None:
        """Verifies forward-curving arc generation for left (CCW) and right (CW)."""
        start = Pose2D(0.0, 0.0, 0.0)

        # Left turn (CCW)
        left_traj = self.generator.generate_curving_candidate(
            start, direction="left", turning_radius_m=self.test_turning_radius, arc_length_m=0.50
        )
        self.assertGreater(len(left_traj), 20)
        self.assertGreater(left_traj[-1].y, 0.0)  # Veers left (+Y)
        self.assertGreater(left_traj[-1].theta, 0.0)  # Positive CCW heading

        # Right turn (CW)
        right_traj = self.generator.generate_curving_candidate(
            start, direction="right", turning_radius_m=self.test_turning_radius, arc_length_m=0.50
        )
        self.assertGreater(len(right_traj), 20)
        self.assertLess(right_traj[-1].y, 0.0)  # Veers right (-Y)
        self.assertLess(right_traj[-1].theta, 0.0)  # Negative CW heading

    def test_explicit_turning_radius_validation(self) -> None:
        """Verifies turning radius cannot be omitted, negative, or zero."""
        start = Pose2D(0.0, 0.0, 0.0)

        # Missing radius
        with self.assertRaises(ValueError):
            self.generator.generate_curving_candidate(start, direction="left", turning_radius_m=None)

        # Non-positive radius
        with self.assertRaises(ValueError):
            self.generator.generate_curving_candidate(start, direction="left", turning_radius_m=0.0)
        with self.assertRaises(ValueError):
            self.generator.generate_curving_candidate(start, direction="left", turning_radius_m=-0.5)

        # Negative arc length
        with self.assertRaises(ValueError):
            self.generator.generate_curving_candidate(
                start, direction="left", turning_radius_m=0.8, arc_length_m=-0.1
            )

    def test_forward_only_constraint_rejects_negative_distance(self) -> None:
        """Verifies straight candidate generator strictly rejects reverse (negative distance)."""
        start = Pose2D(0.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            self.generator.generate_straight_candidate(start, distance_m=-0.50)

    def test_unknown_space_evaluated_on_missing_or_stale_snapshot(self) -> None:
        """
        Verifies that missing or stale snapshots evaluate to UNKNOWN_SPACE,
        never falsely returning GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS.
        """
        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.generator.generate_straight_candidate(start, distance_m=0.40)

        # 1. Missing snapshot (None)
        eval_missing = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=None,
        )
        self.assertEqual(eval_missing.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(eval_missing.is_geometrically_clear)
        self.assertIn("UNKNOWN_SPACE", eval_missing.reason)

        # 2. Stale snapshot (age > 1.5s)
        stale_snap = self._create_clean_snapshot(points=50, timestamp=100.0)
        eval_stale = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=stale_snap,
            now_monotonic=102.0,  # 2.0s age > 1.5s
        )
        self.assertEqual(eval_stale.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(eval_stale.is_geometrically_clear)
        self.assertIn("stale", eval_stale.reason)

        # 3. Sparse snapshot (< 10 points)
        sparse_snap = self._create_clean_snapshot(points=5, timestamp=100.0)
        eval_sparse = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=sparse_snap,
            now_monotonic=100.5,
        )
        self.assertEqual(eval_sparse.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(eval_sparse.is_geometrically_clear)
        self.assertIn("insufficient", eval_sparse.reason)

    def test_unknown_space_validation_result_is_not_safe(self) -> None:
        """Phase 2.4.2 regression: validation_result.is_safe must be False for all
        UNKNOWN_SPACE cases (None snapshot, stale snapshot, insufficient points).

        Issue 1.5 (Phase 2.4.1 audit): previously, the internal dummy_res had
        is_safe=True, which could mislead a caller reading validation_result.is_safe
        directly without also checking EvaluatedCandidate.is_geometrically_clear.

        This test asserts the corrected semantics: every UNKNOWN_SPACE result must
        carry validation_result.is_safe == False so no code path can misread it as
        a clearance authorization.
        """
        from navigation.swept_path_validator import ValidationStatus

        start = Pose2D(0.0, 0.0, 0.0)
        traj = self.generator.generate_straight_candidate(start, distance_m=0.40)

        # Case 1: No snapshot
        result_none = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=None,
        )
        self.assertEqual(result_none.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(
            result_none.validation_result.is_safe,
            "UNKNOWN_SPACE (no snapshot): validation_result.is_safe must be False.",
        )
        self.assertNotEqual(
            result_none.validation_result.status,
            ValidationStatus.SAFE,
            "UNKNOWN_SPACE (no snapshot): validation_result.status must not be SAFE.",
        )

        # Case 2: Stale snapshot
        stale_snap = self._create_clean_snapshot(points=50, timestamp=100.0)
        result_stale = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=stale_snap,
            now_monotonic=102.0,
        )
        self.assertEqual(result_stale.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(
            result_stale.validation_result.is_safe,
            "UNKNOWN_SPACE (stale snapshot): validation_result.is_safe must be False.",
        )
        self.assertNotEqual(
            result_stale.validation_result.status,
            ValidationStatus.SAFE,
            "UNKNOWN_SPACE (stale snapshot): validation_result.status must not be SAFE.",
        )

        # Case 3: Insufficient points
        sparse_snap = self._create_clean_snapshot(points=5, timestamp=100.0)
        result_sparse = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=traj,
            snapshot=sparse_snap,
            now_monotonic=100.5,
        )
        self.assertEqual(result_sparse.evaluation, CandidateSafetyEvaluation.UNKNOWN_SPACE)
        self.assertFalse(
            result_sparse.validation_result.is_safe,
            "UNKNOWN_SPACE (sparse snapshot): validation_result.is_safe must be False.",
        )
        self.assertNotEqual(
            result_sparse.validation_result.status,
            ValidationStatus.SAFE,
            "UNKNOWN_SPACE (sparse snapshot): validation_result.status must not be SAFE.",
        )

    def test_synthetic_obstacle_collision_detection(self) -> None:
        """
        Verifies that an obstacle placed directly in the candidate trajectory
        triggers CandidateSafetyEvaluation.COLLISION via the SweptPathValidator.
        """
        start = Pose2D(0.0, 0.0, 0.0)
        # Create fresh snapshot with distant points
        clean_snapshot = self._create_clean_snapshot(points=50, distance_mm=5000.0, timestamp=100.0)

        # Straight candidate moves along X from 0.0 to 0.40 m.
        # Front bumper extends to X = +0.310 m initially, reaching X = +0.710 m at destination.
        # Place synthetic obstacle at (0.50, 0.0) in cart axle frame
        obstacle_in_path = [Point2D(0.50, 0.0)]

        eval_res = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=self.generator.generate_straight_candidate(start, distance_m=0.40),
            snapshot=clean_snapshot,
            additional_obstacles=obstacle_in_path,
            now_monotonic=100.5,
        )

        self.assertEqual(eval_res.evaluation, CandidateSafetyEvaluation.COLLISION)
        self.assertFalse(eval_res.is_geometrically_clear)
        self.assertEqual(eval_res.validation_result.colliding_point, Point2D(0.50, 0.0))

    def test_geometrically_clear_candidate_evaluation(self) -> None:
        """
        When environment is clear and snapshot is fresh, candidate evaluates to
        GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS (explicitly not claimed as physical guarantee).
        """
        start = Pose2D(0.0, 0.0, 0.0)
        clean_snapshot = self._create_clean_snapshot(points=50, distance_mm=5000.0, timestamp=100.0)

        eval_res = self.generator.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=self.generator.generate_straight_candidate(start, distance_m=0.40),
            snapshot=clean_snapshot,
            now_monotonic=100.5,
        )

        self.assertEqual(
            eval_res.evaluation,
            CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
        )
        self.assertTrue(eval_res.is_geometrically_clear)
        self.assertGreater(eval_res.validation_result.minimum_clearance, 2.0)

    def test_generate_and_evaluate_all_candidates_suite(self) -> None:
        """
        Verifies batch evaluation of all 3 candidates (Straight, Left, Right).
        Places an obstacle blocking straight forward, verifying straight evaluates to COLLISION
        while left/right curving turns evaluate to GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS.
        """
        start = Pose2D(0.0, 0.0, 0.0)
        clean_snapshot = self._create_clean_snapshot(points=50, distance_mm=5000.0, timestamp=100.0)

        # Obstacle blocking forward straight path: (0.45, 0.0)
        # Note: In initial turn pose, front bumper is at X = +0.31m.
        # An obstacle at (0.70, 0.0) is hit by the straight candidate (traveling to X = 0.40m + 0.31m = 0.71m)
        # while left and right curving turns veer away before reaching X = 0.70m on centerline.
        obs = [Point2D(0.70, 0.0)]

        results = self.generator.generate_and_evaluate_all_candidates(
            start_pose=start,
            snapshot=clean_snapshot,
            turning_radius_m=self.test_turning_radius,
            straight_distance_m=0.40,
            turn_arc_length_m=0.45,
            additional_obstacles=obs,
            now_monotonic=100.5,
        )

        self.assertEqual(len(results), 3)

        straight_eval, left_eval, right_eval = results[0], results[1], results[2]

        self.assertEqual(straight_eval.path_type, CandidatePathType.STRAIGHT_FORWARD)
        self.assertEqual(straight_eval.evaluation, CandidateSafetyEvaluation.COLLISION)

        self.assertEqual(left_eval.path_type, CandidatePathType.CURVING_LEFT)
        self.assertEqual(left_eval.evaluation, CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS)

        self.assertEqual(right_eval.path_type, CandidatePathType.CURVING_RIGHT)
        self.assertEqual(right_eval.evaluation, CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS)


if __name__ == "__main__":
    unittest.main()
