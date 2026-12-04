"""
CartMate Phase 2.5.3.4 — Differential Parity & Optimization Verification Tests
==============================================================================
Verifies exact functional and numerical parity between the Phase 2.5.3.4
optimized implementations and reference unoptimized algorithms across:
1. Optimization 1: Static coverage geometry cache & snapshot ray-index reuse
   (`navigation/coverage_validator.py`).
2. Optimization 2: Single-pass swept-path validation with conservative pruning
   (`navigation/swept_path_validator.py`).
3. Optimization 3: Sequence deduplication before coercion for already-frozen
   `LidarScanRecord` instances (`navigation/shadow_evaluator.py`).

Strictly offline: synthetic scans and mocks only. Zero hardware access.
"""

from __future__ import annotations

import ast
import dataclasses
import gc
import math
import os
import unittest
import weakref
from typing import List, Optional, Sequence, Tuple, Union

from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
)
from navigation.coverage_validator import (
    CandidateCoverageValidator,
    CoverageStatus,
    CoverageValidationResult,
    DEFAULT_EDGE_ANGULAR_STEP_DEG,
    PointObservability,
)
from navigation.geometry import CartDimensions, CartFootprint, Point2D, Pose2D, local_to_lidar
from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.obstacle_detector import LidarScanRecord, ObstacleDetector
from navigation.shadow_evaluator import (
    RawScanRecord,
    ShadowEvaluationStatus,
    ShadowEvaluationWorker,
)
from navigation.swept_path_validator import (
    SweptPathValidator,
    ValidationResult,
    ValidationStatus,
)


def _reference_swept_validate(
    validator: SweptPathValidator,
    trajectory: Sequence[Pose2D],
    obstacles: Sequence[Union[Point2D, Tuple[float, float]]],
    margin: float,
    auto_densify: bool = True,
) -> ValidationResult:
    """Naive pre-optimization reference swept-path validation calling CartFootprint directly."""
    eval_poses = validator.densify_trajectory(trajectory) if auto_densify else list(trajectory)
    clean_obs = [
        o if isinstance(o, Point2D) else Point2D(float(o[0]), float(o[1]))
        for o in obstacles
    ]
    if not clean_obs:
        return ValidationResult(
            status=ValidationStatus.SAFE,
            is_safe=True,
            minimum_clearance=None,
            sampled_pose_count=len(eval_poses),
        )

    fp = validator.footprint
    overall_min = float("inf")
    for pose_idx, pose in enumerate(eval_poses):
        pose_min = float("inf")
        for pt in clean_obs:
            if fp.contains_point(pt, pose, margin=margin):
                return ValidationResult(
                    status=ValidationStatus.COLLISION,
                    is_safe=False,
                    collision_pose_index=pose_idx,
                    collision_pose=pose,
                    colliding_point=pt,
                    minimum_clearance=0.0,
                    sampled_pose_count=len(eval_poses),
                )
            d = fp.distance_to_point(pt, pose)
            if d < pose_min:
                pose_min = d
        if pose_min < overall_min:
            overall_min = pose_min

    return ValidationResult(
        status=ValidationStatus.SAFE,
        is_safe=True,
        minimum_clearance=overall_min if overall_min != float("inf") else None,
        sampled_pose_count=len(eval_poses),
    )


def _reference_coverage_validate(
    validator: CandidateCoverageValidator,
    trajectory: Sequence[Pose2D],
    snapshot: LidarScanSnapshot,
    margin: float = 0.0,
    max_angular_gap_deg: Optional[float] = None,
    free_space_epsilon_m: Optional[float] = None,
    auto_densify: bool = True,
) -> CoverageValidationResult:
    """Uncached pre-optimization reference coverage validator calling _classify_polar_point."""
    gap_limit = (
        float(max_angular_gap_deg)
        if max_angular_gap_deg is not None
        else validator.max_angular_gap_deg
    )
    epsilon = (
        float(free_space_epsilon_m)
        if free_space_epsilon_m is not None
        else validator.free_space_epsilon_m
    )
    eval_poses = (
        validator._swept_validator.densify_trajectory(trajectory)
        if auto_densify
        else list(trajectory)
    )
    edge_ang_step = min(DEFAULT_EDGE_ANGULAR_STEP_DEG, gap_limit * 0.25)
    sample_points = validator._sample_swept_footprint_points(
        eval_poses, margin=margin, edge_angular_step_deg=edge_ang_step
    )
    angles_deg, min_ranges_m = validator._build_conservative_ray_index(snapshot)
    dims = snapshot.dimensions

    observed_free = 0
    angular_gaps = 0
    occluded = 0
    missing_obs = 0
    max_gap_seen = 0.0
    first_uncovered_pt: Optional[Point2D] = None
    first_uncovered_cause: Optional[PointObservability] = None
    min_signed_bearing: Optional[float] = None
    max_signed_bearing: Optional[float] = None

    for pt in sample_points:
        sensor_pt = local_to_lidar(pt, dimensions=dims)
        r_m = math.hypot(sensor_pt.x, sensor_pt.y)
        signed_deg = math.degrees(math.atan2(sensor_pt.y, sensor_pt.x))
        phi_deg = signed_deg % 360.0

        if min_signed_bearing is None or signed_deg < min_signed_bearing:
            min_signed_bearing = signed_deg
        if max_signed_bearing is None or signed_deg > max_signed_bearing:
            max_signed_bearing = signed_deg

        obs_class, gap_deg = validator._classify_polar_point(
            phi_deg=phi_deg,
            r_m=r_m,
            angles_deg=angles_deg,
            min_ranges_m=min_ranges_m,
            max_angular_gap_deg=gap_limit,
            free_space_epsilon_m=epsilon,
        )
        if gap_deg > max_gap_seen:
            max_gap_seen = gap_deg

        if obs_class == PointObservability.OBSERVED_FREE:
            observed_free += 1
        else:
            if obs_class == PointObservability.ANGULAR_GAP:
                angular_gaps += 1
            elif obs_class == PointObservability.OCCLUDED_BEHIND_RETURN:
                occluded += 1
            else:
                missing_obs += 1
            if first_uncovered_pt is None:
                first_uncovered_pt = pt
                first_uncovered_cause = obs_class

    if occluded == 0 and angles_deg:
        analytical_occ_pt = validator._find_analytical_ray_occlusion(
            poses=eval_poses,
            margin=margin,
            angles_deg=angles_deg,
            min_ranges_m=min_ranges_m,
            dims=dims,
            free_space_epsilon_m=epsilon,
        )
        if analytical_occ_pt is not None:
            occluded += 1
            if first_uncovered_pt is None:
                first_uncovered_pt = analytical_occ_pt
                first_uncovered_cause = PointObservability.OCCLUDED_BEHIND_RETURN

    total_samples = len(sample_points)
    uncovered_total = angular_gaps + occluded + missing_obs
    status = (
        CoverageStatus.INSUFFICIENT_COVERAGE
        if uncovered_total > 0
        else CoverageStatus.ADEQUATE_PROVISIONAL_COVERAGE
    )
    return CoverageValidationResult(
        status=status,
        is_covered=(uncovered_total == 0),
        is_provisional=bool(snapshot.is_provisional),
        evaluated_sample_count=total_samples,
        observed_free_count=observed_free,
        angular_gap_count=angular_gaps,
        occluded_count=occluded,
        missing_observation_count=missing_obs,
        max_encountered_gap_deg=max_gap_seen,
        first_uncovered_point=first_uncovered_pt,
        first_uncovered_cause=first_uncovered_cause,
        required_bearing_min_deg=min_signed_bearing,
        required_bearing_max_deg=max_signed_bearing,
        free_space_epsilon_m=epsilon,
        max_angular_gap_deg=gap_limit,
    )


class TestOptimizationDifferentialParity(unittest.TestCase):
    """Differential parity tests comparing optimized implementations against references."""

    def setUp(self) -> None:
        self.start = Pose2D(0.0, 0.0, 0.0)
        self.gen = CandidateTrajectoryGenerator(default_margin=0.05)
        self.trajs = {
            CandidatePathType.STRAIGHT_FORWARD: self.gen.generate_straight_candidate(
                self.start, distance_m=0.40
            ),
            CandidatePathType.CURVING_LEFT: self.gen.generate_curving_candidate(
                self.start, direction="left", turning_radius_m=0.80, arc_length_m=0.45
            ),
            CandidatePathType.CURVING_RIGHT: self.gen.generate_curving_candidate(
                self.start, direction="right", turning_radius_m=0.80, arc_length_m=0.45
            ),
        }

    def _assert_coverage_exact_parity(
        self,
        opt: CoverageValidationResult,
        ref: CoverageValidationResult,
        label: str,
    ) -> None:
        self.assertEqual(opt.status, ref.status, label)
        self.assertEqual(opt.is_covered, ref.is_covered, label)
        self.assertEqual(opt.is_provisional, ref.is_provisional, label)
        self.assertEqual(opt.evaluated_sample_count, ref.evaluated_sample_count, label)
        self.assertEqual(opt.observed_free_count, ref.observed_free_count, label)
        self.assertEqual(opt.angular_gap_count, ref.angular_gap_count, label)
        self.assertEqual(opt.occluded_count, ref.occluded_count, label)
        self.assertEqual(opt.missing_observation_count, ref.missing_observation_count, label)
        self.assertAlmostEqual(opt.max_encountered_gap_deg, ref.max_encountered_gap_deg, places=12, msg=label)
        self.assertEqual(opt.first_uncovered_point, ref.first_uncovered_point, label)
        self.assertEqual(opt.first_uncovered_cause, ref.first_uncovered_cause, label)
        self.assertEqual(opt.required_bearing_min_deg, ref.required_bearing_min_deg, label)
        self.assertEqual(opt.required_bearing_max_deg, ref.required_bearing_max_deg, label)

    def _assert_swept_exact_parity(
        self,
        opt: ValidationResult,
        ref: ValidationResult,
        label: str,
    ) -> None:
        self.assertEqual(opt.status, ref.status, label)
        self.assertEqual(opt.is_safe, ref.is_safe, label)
        self.assertEqual(opt.collision_pose_index, ref.collision_pose_index, label)
        self.assertEqual(opt.collision_pose, ref.collision_pose, label)
        self.assertEqual(opt.colliding_point, ref.colliding_point, label)
        self.assertEqual(opt.sampled_pose_count, ref.sampled_pose_count, label)
        if ref.minimum_clearance is None:
            self.assertIsNone(opt.minimum_clearance, label)
        else:
            self.assertIsNotNone(opt.minimum_clearance, label)
            self.assertAlmostEqual(opt.minimum_clearance, ref.minimum_clearance, places=12, msg=label)

    # ------------------------------------------------------------------ #
    # 1. Coverage & Swept-Path Parity Across Rich Synthetic Fixtures      #
    # ------------------------------------------------------------------ #

    def test_differential_parity_across_all_scenarios(self) -> None:
        """Exact parity for clear, narrow-gap, occluded, rear-outswing, direct-collision, and degenerate scans."""
        fixtures: List[Tuple[str, List[Tuple[int, float, float]]]] = [
            # Clear paths (72, 360)
            ("clear_72", [(15, float(i * 5), 3000.0) for i in range(72)]),
            ("clear_360", [(15, float(i), 3000.0) for i in range(360)]),
            # Narrow angular gap > 10 deg in front-left sector (15..35 deg omitted)
            ("narrow_gap_front_left", [(15, float(i), 3000.0) for i in range(360) if not (15 <= i <= 35)]),
            # Wrap-around 0/360 seam gap (352..8 deg omitted -> 16 deg gap across 0 deg)
            ("seam_gap_0_360", [(15, float(i), 3000.0) for i in range(360) if 8 <= i <= 352]),
            # Duplicate rays at 0/360 seam with differing ranges (conservative min range)
            (
                "seam_duplicate_rays",
                [(15, 0.0, 3000.0), (15, 360.0, 500.0)]
                + [(15, float(i * 2), 3000.0) for i in range(1, 180)],
            ),
            # Occluded behind a close return (wall at 490 mm forward; within epsilon horizon)
            (
                "occluded_flat_front_wall",
                [
                    (15, float(deg), (490.0 / math.cos(math.radians(deg))) if abs(((deg + 180) % 360) - 180) <= 35 else 3000.0)
                    for deg in range(0, 360, 2)
                ],
            ),
            # Direct front-bumper collision (100 mm ahead of LiDAR -> x = 0.34 m inside padded front 0.36 m)
            ("direct_front_collision", [(15, 0.0, 100.0)] + [(15, float(i * 5), 3000.0) for i in range(1, 72)]),
            # Rear-outswing collision during right/left turn (close lateral rear point near y = +/-0.21m, x = -0.08m)
            (
                "rear_outswing_obstacle",
                [(15, 140.0, 390.0), (15, 220.0, 390.0)]
                + [(15, float(i * 3), 3000.0) for i in range(120)],
            ),
            # Single ray (angular gap = 360)
            ("single_ray", [(15, 0.0, 3000.0)]),
            # Empty scan (missing observations)
            ("empty_scan", []),
        ]

        cov_val = self.gen.coverage_validator
        swp_val = self.gen.validator

        for fname, raw_scan in fixtures:
            snap = LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=1, timestamp_monotonic=100.0)
            obs = list(snap.cart_local_points)

            for ptype, traj in self.trajs.items():
                label = f"{fname}/{ptype.value}"

                # Swept-path parity (margin=0.05 and margin=0.0)
                for margin in (0.05, 0.0):
                    opt_swp = swp_val.validate_trajectory(traj, obs, margin=margin, auto_densify=True)
                    ref_swp = _reference_swept_validate(swp_val, traj, obs, margin=margin, auto_densify=True)
                    self._assert_swept_exact_parity(opt_swp, ref_swp, f"{label}/m={margin}")

                # Coverage parity (both first cold call AND second cached call)
                ref_cov = _reference_coverage_validate(cov_val, traj, snap, margin=0.05)
                opt_cov_1 = cov_val.validate_trajectory_coverage(traj, snap, margin=0.05)
                opt_cov_2 = cov_val.validate_trajectory_coverage(traj, snap, margin=0.05)
                self._assert_coverage_exact_parity(opt_cov_1, ref_cov, f"{label}/cold")
                self._assert_coverage_exact_parity(opt_cov_2, ref_cov, f"{label}/cached")

                # Full CandidateTrajectoryGenerator outcome check (COLD vs WARM)
                eval_1 = self.gen.evaluate_candidate(ptype, traj, snap, margin=0.05, now_monotonic=100.2)
                eval_2 = self.gen.evaluate_candidate(ptype, traj, snap, margin=0.05, now_monotonic=100.2)
                self.assertEqual(eval_1.evaluation, eval_2.evaluation, label)
                self.assertEqual(eval_1.is_geometrically_clear, eval_2.is_geometrically_clear, label)

    def test_swept_exact_vertex_boundary_and_degenerate_trajectories(self) -> None:
        """Verifies single-pose degenerate trajectory and exact footprint vertex/margin boundary parity."""
        swp_val = SweptPathValidator(default_margin=0.05)
        # Exact nominal vertices and padded vertices
        boundary_obs = [
            Point2D(0.310, 0.155),   # Exact Front-Left nominal corner
            Point2D(-0.080, -0.155), # Exact Rear-Right nominal corner
            Point2D(0.360, 0.205),   # Exact padded Front-Left corner (margin=0.05)
            Point2D(0.361, 0.0),     # 1 mm outside padded front (SAFE under margin=0.05)
            Point2D(2.500, -1.750),  # Distant point (exercising conservative pruning)
        ]

        for traj in ([self.start], self.trajs[CandidatePathType.STRAIGHT_FORWARD], self.trajs[CandidatePathType.CURVING_LEFT]):
            for obs_subset in (
                [boundary_obs[0]],
                [boundary_obs[1]],
                [boundary_obs[2]],
                [boundary_obs[3], boundary_obs[4]],
                [boundary_obs[4], boundary_obs[3]],  # Reverse order to verify pruning independence
            ):
                for margin in (0.0, 0.05):
                    opt = swp_val.validate_trajectory(traj, obs_subset, margin=margin, auto_densify=True)
                    ref = _reference_swept_validate(swp_val, traj, obs_subset, margin=margin, auto_densify=True)
                    self._assert_swept_exact_parity(opt, ref, f"boundary/m={margin}/n={len(traj)}")

    # ------------------------------------------------------------------ #
    # 2. Coverage Cache-Key Completeness, Immutability & Bounds           #
    # ------------------------------------------------------------------ #

    def test_coverage_cache_key_distinguishes_all_geometry_and_sampling_configs(self) -> None:
        """Changing margin, max_angular_gap_deg, sample_step_m, auto_densify, or CartDimensions must never hit stale cache."""
        scan = [(15, float(i * 2), 3000.0) for i in range(180)]
        traj = self.trajs[CandidatePathType.CURVING_LEFT]

        # 2a. Margin & gap_limit (edge_ang_step) & sample_step_m & auto_densify variations on same validator
        cov = CandidateCoverageValidator()
        snap = LidarScanSnapshot.from_raw_scan(scan, sequence_number=1, timestamp_monotonic=100.0)

        configs = [
            (0.0, 10.0, 0.04, True),
            (0.05, 10.0, 0.04, True),
            (0.05, 4.0, 0.04, True),    # gap_limit*0.25 = 1.0 deg < DEFAULT_EDGE_ANGULAR_STEP_DEG (2.0)
            (0.05, 10.0, 0.08, True),   # coarser sample_step_m
            (0.05, 10.0, 0.04, False),  # auto_densify=False
        ]
        seen_keys = len(cov._geometry_cache)
        for margin, gap_lim, step_m, auto_d in configs:
            cov.sample_step_m = step_m
            opt = cov.validate_trajectory_coverage(
                traj, snap, margin=margin, max_angular_gap_deg=gap_lim, auto_densify=auto_d
            )
            ref = _reference_coverage_validate(
                cov, traj, snap, margin=margin, max_angular_gap_deg=gap_lim, auto_densify=auto_d
            )
            self._assert_coverage_exact_parity(opt, ref, f"cfg=({margin},{gap_lim},{step_m},{auto_d})")
            self.assertGreater(len(cov._geometry_cache), seen_keys)
            seen_keys = len(cov._geometry_cache)

        # 2b. Non-default CartDimensions (including non-zero lidar_yaw_offset)
        custom_dims = CartDimensions(
            cart_width=0.36,
            front_overhang=0.34,
            rear_overhang=0.10,
            lidar_x_offset=0.20,
            lidar_y_offset=0.02,
            lidar_yaw_offset=0.15,
        )
        cov_custom = CandidateCoverageValidator(geometry=custom_dims)
        snap_custom = LidarScanSnapshot.from_raw_scan(
            scan, sequence_number=2, timestamp_monotonic=100.0, dimensions=custom_dims
        )
        opt_c = cov_custom.validate_trajectory_coverage(traj, snap_custom, margin=0.05)
        ref_c = _reference_coverage_validate(cov_custom, traj, snap_custom, margin=0.05)
        self._assert_coverage_exact_parity(opt_c, ref_c, "custom_dims_with_yaw")

    def test_coverage_cache_immutability_lru_bound_and_weakref_release(self) -> None:
        """Cached geometry & ray index are deeply immutable, LRU-bounded, and never retain snapshots after GC."""
        cov = CandidateCoverageValidator()
        scan = [(15, float(i * 5), 3000.0) for i in range(72)]
        snap = LidarScanSnapshot.from_raw_scan(scan, sequence_number=1, timestamp_monotonic=100.0)

        # Populate geometry cache beyond max size -> LRU bound enforced
        for idx in range(cov._geometry_cache_max_size + 5):
            tr = self.gen.generate_straight_candidate(self.start, distance_m=0.10 + idx * 0.02)
            cov.validate_trajectory_coverage(tr, snap, margin=0.05)
        self.assertLessEqual(len(cov._geometry_cache), cov._geometry_cache_max_size)

        # Verify cached entries are frozen & tuple-backed (unmutable)
        cached_geom = next(iter(cov._geometry_cache.values()))
        self.assertIsInstance(cached_geom.eval_poses, tuple)
        self.assertIsInstance(cached_geom.polar_samples, tuple)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            cached_geom.eval_poses = ()  # type: ignore[misc]
        with self.assertRaises(TypeError):
            cached_geom.polar_samples[0] = (Point2D(0.0, 0.0), 0.0, 0.0)  # type: ignore[index]

        ray_idx = cov._ray_index_cache
        self.assertIsNotNone(ray_idx)
        self.assertIsInstance(ray_idx.angles_deg, tuple)
        self.assertIsInstance(ray_idx.wedge_chord_bases_m, tuple)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            ray_idx.angles_deg = ()  # type: ignore[misc]

        # Weakref release: deleting snapshot must allow GC without retention
        snap_weak = weakref.ref(snap)
        del snap
        gc.collect()
        self.assertIsNone(snap_weak())

    # ------------------------------------------------------------------ #
    # 3. Optimization 3: Sequence Deduplication Before Coercion           #
    # ------------------------------------------------------------------ #

    def test_duplicate_lidar_scan_record_skips_coercion_while_preserving_validation(self) -> None:
        """Already-frozen duplicate LidarScanRecord skips _coerce_scan_record; legacy/invalid tuples still validate."""
        det = ObstacleDetector(port=None, safe_distance_m=0.20)
        scan = [(15, float(i * 5), 3000.0) for i in range(72)]
        self.assertTrue(det._publish_completed_scan(scan))

        clk = [det.get_latest_scan_record().timestamp_monotonic + 0.1]
        worker = ShadowEvaluationWorker(
            scan_provider=det.get_latest_scan_record,
            clock=lambda: clk[0],
        )

        # Spy on _coerce_scan_record to verify coercion count
        coerce_calls = [0]
        orig_coerce = ShadowEvaluationWorker._coerce_scan_record

        def spy_coerce(raw_record):
            coerce_calls[0] += 1
            return orig_coerce(raw_record)

        worker._coerce_scan_record = spy_coerce  # type: ignore[method-assign]

        # First scan (seq=1): new -> must coerce and complete
        r1 = worker.evaluate_once()
        self.assertEqual(r1.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(r1.sequence_number, 1)
        self.assertEqual(coerce_calls[0], 1)

        # Duplicate LidarScanRecord (seq=1) after rate-limit window -> skips coercion!
        clk[0] += 1.5
        r2 = worker.evaluate_once()
        self.assertEqual(r2.status, ShadowEvaluationStatus.SKIPPED_DUPLICATE_SEQUENCE)
        self.assertEqual(r2.sequence_number, 1)
        self.assertEqual(coerce_calls[0], 1, "Duplicate LidarScanRecord must skip _coerce_scan_record")

        # Publish new scan (seq=2) -> must coerce and complete
        self.assertTrue(det._publish_completed_scan(scan))
        clk[0] = det.get_latest_scan_record().timestamp_monotonic + 1.5
        r3 = worker.evaluate_once()
        self.assertEqual(r3.status, ShadowEvaluationStatus.COMPLETED)
        self.assertEqual(r3.sequence_number, 2)
        self.assertEqual(coerce_calls[0], 2)

    def test_legacy_and_malformed_records_with_duplicate_sequence_still_validate(self) -> None:
        """Untrusted legacy tuples with malformed payloads must still fail closed with ERROR even if seq matches."""
        clk = [100.0]
        valid_scan = [(15, float(i * 5), 3000.0) for i in range(72)]
        current = [RawScanRecord(valid_scan, 99.9, sequence_number=5)]

        worker = ShadowEvaluationWorker(
            scan_provider=lambda: current[0],
            clock=lambda: clk[0],
        )

        # Complete seq=5
        r1 = worker.evaluate_once()
        self.assertEqual(r1.status, ShadowEvaluationStatus.COMPLETED)

        # Valid legacy tuple with duplicate seq=5 -> SKIPPED_DUPLICATE_SEQUENCE
        clk[0] += 1.5
        current[0] = (valid_scan, 101.4, 5)
        r2 = worker.evaluate_once()
        self.assertEqual(r2.status, ShadowEvaluationStatus.SKIPPED_DUPLICATE_SEQUENCE)

        # Malformed legacy tuple with matching seq=5 -> MUST still return ERROR (fail closed!)
        clk[0] += 1.5
        current[0] = ([("bad", "tuple")], 102.9, 5)
        r3 = worker.evaluate_once()
        self.assertEqual(r3.status, ShadowEvaluationStatus.ERROR)

        # Invalid container type -> ERROR
        clk[0] += 1.5
        current[0] = {"raw_points": valid_scan, "sequence_number": 5}  # type: ignore[assignment]
        r4 = worker.evaluate_once()
        self.assertEqual(r4.status, ShadowEvaluationStatus.ERROR)

        # Latest completed result remains untouched (still seq=5 COMPLETED)
        self.assertIs(worker.get_latest_result(), r1)

    def test_shadow_evaluator_preserves_zero_forbidden_imports(self) -> None:
        """AST check: Optimization 3 must not introduce any import of obstacle_detector or hardware modules."""
        path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "navigation",
            "shadow_evaluator.py",
        )
        with open(path, "r", encoding="utf-8") as fh:
            tree = ast.parse(fh.read(), filename=path)

        imported = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    imported.add(alias.name)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.add(node.module)

        forbidden = (
            "obstacle_detector",
            "rplidar",
            "arduino_bridge",
            "navigation_controller",
            "path_planner",
            "serial",
        )
        for mod in imported:
            for bad in forbidden:
                self.assertNotIn(bad, mod, f"Forbidden import {mod!r} found in shadow_evaluator.py")

    def test_randomized_asymmetric_geometry_and_extreme_coords_swept_parity(self) -> None:
        """Seeded 120-trial fuzz parity across asymmetric footprints and extreme coordinates."""
        import random

        rng = random.Random(2535)
        dim_sets = (
            CartDimensions(),
            CartDimensions(cart_width=0.42, front_overhang=0.55, rear_overhang=0.02),
            CartDimensions(cart_width=0.20, front_overhang=0.10, rear_overhang=0.35),
        )
        for dims in dim_sets:
            swp = SweptPathValidator(geometry=dims)
            for trial in range(40):
                margin = rng.choice((0.0, 0.01, 0.05, 0.15))
                poses = [
                    Pose2D(rng.uniform(-2.0, 2.0), rng.uniform(-2.0, 2.0), rng.uniform(-math.pi, math.pi))
                    for _ in range(rng.randint(1, 8))
                ]
                obs = [
                    Point2D(rng.uniform(-3.0, 3.0), rng.uniform(-3.0, 3.0))
                    for _ in range(rng.randint(1, 60))
                ]
                if trial % 10 == 0:
                    obs.append(Point2D(1e180, -1e180))
                elif trial % 10 == 5:
                    obs.append(Point2D(1e8, 0.0))

                opt = swp.validate_trajectory(poses, obs, margin=margin, auto_densify=False)
                ref = _reference_swept_validate(swp, poses, obs, margin=margin, auto_densify=False)
                self._assert_swept_exact_parity(opt, ref, f"fuzz/trial={trial}/m={margin}")

    def test_concurrent_coverage_cache_thread_safety(self) -> None:
        """Multi-threaded concurrent coverage validation maintains LRU bounds without errors."""
        import threading

        cov = CandidateCoverageValidator()
        swp = cov._swept_validator
        trajs = [
            tuple(swp.generate_straight_trajectory(Pose2D(0.0, 0.0, 0.0), 0.20 + i * 0.05))
            for i in range(6)
        ]
        snaps = [
            LidarScanSnapshot.from_raw_scan(
                [(15, float(a * 3), 2500.0 + s * 100.0) for a in range(120)],
                sequence_number=s + 1,
                timestamp_monotonic=100.0 + s,
            )
            for s in range(4)
        ]
        errors: List[Exception] = []

        def worker_fn(tid: int) -> None:
            try:
                for k in range(10):
                    tr = trajs[(tid + k) % len(trajs)]
                    sn = snaps[(tid + k) % len(snaps)]
                    res = cov.validate_trajectory_coverage(tr, sn, margin=0.05)
                    if not res.is_covered:
                        raise AssertionError(f"Expected covered result, got {res.status}")
            except Exception as exc:
                errors.append(exc)

        threads = [threading.Thread(target=worker_fn, args=(i,)) for i in range(6)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=10.0)

        self.assertEqual(errors, [])
        self.assertLessEqual(len(cov._geometry_cache), cov._geometry_cache_max_size)


if __name__ == "__main__":
    unittest.main()
