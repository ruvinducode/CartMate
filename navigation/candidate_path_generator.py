"""
CartMate Candidate Trajectory Generator Module (Phase 2.4)
==========================================================
Provides standalone offline candidate path generation and safety evaluation for
the CartMate differential-drive mobile base.

Generates three deterministic forward-only candidate motions:
1. Short Straight-Forward Trajectory
2. Forward-Curving Left Trajectory (CCW arc)
3. Forward-Curving Right Trajectory (CW arc)

Separation of Safety Concepts:
------------------------------
A candidate path must NOT be labelled physically SAFE merely because its footprint
does not intersect any supplied discrete obstacle points!
This module rigorously distinguishes:
- COLLISION: Supplied obstacle points penetrate the cart footprint (with safety margin).
- UNKNOWN_SPACE: Required observation coverage cannot be established (e.g. unobserved
  angular gaps, occluded sectors, or stale/sparse sensor snapshots).
- GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS: No supplied obstacle points penetrate the
  candidate footprint. (This is NOT equated with real-world physical safety).

Important Hardware Decoupling Constraints:
------------------------------------------
1. Forward-Only Movement:
   Reverse motion remains strictly disabled on CartMate hardware due to the lack
   of rear-facing sensors. Candidate trajectories are strictly forward-moving.
2. Unverified Turning Radius:
   Turning radius (`turning_radius_m`) is an explicit, required parameter. It is
   NEVER inferred from motor PWM and is documented as UNVERIFIED on physical hardware.
3. Hardware Isolation:
   This module contains zero hardware imports, zero Arduino serial commands, and
   zero motor actuation interfaces.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from navigation.coverage_validator import (
    CandidateCoverageValidator,
    CoverageStatus,
    CoverageValidationResult,
    DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
)
from navigation.geometry import (
    CartDimensions,
    CartFootprint,
    CartGeometry,
    Point2D,
    Pose2D,
    local_to_lidar,
)
from navigation.lidar_scan_snapshot import LidarScanSnapshot, is_chassis_self_return
from navigation.swept_path_validator import (
    SweptPathValidator,
    ValidationResult,
    ValidationStatus,
)


class CandidatePathType(str, enum.Enum):
    """Categorization of generated candidate trajectory."""
    STRAIGHT_FORWARD = "STRAIGHT_FORWARD"
    CURVING_LEFT = "CURVING_LEFT"
    CURVING_RIGHT = "CURVING_RIGHT"
    STRAIGHT_REVERSE = "STRAIGHT_REVERSE"


class CandidateSafetyEvaluation(str, enum.Enum):
    """
    Rigorously separated safety classification for evaluated candidate paths.
    """
    COLLISION = "COLLISION"
    UNKNOWN_SPACE = "UNKNOWN_SPACE"
    GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS = "GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS"
    INVALID_CONFIGURATION = "INVALID_CONFIGURATION"


@dataclass(frozen=True)
class EvaluatedCandidate:
    """
    Complete evaluation record for a single candidate trajectory.

    Attributes:
        path_type: CandidatePathType enum.
        trajectory: Tuple of densely sampled Pose2D poses along the trajectory.
        evaluation: CandidateSafetyEvaluation classification.
        is_geometrically_clear: True ONLY if evaluation is GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS.
                                (Note: This does NOT equate to guaranteed real-world physical safety).
        validation_result: Detailed ValidationResult from SweptPathValidator.
        arc_length_m: Trajectory path distance in meters.
        turning_radius_m: Explicit turning radius (None for straight forward).
        reason: Human-readable diagnostic rationale.
        coverage_result: Optional candidate-specific CoverageValidationResult
                         from CandidateCoverageValidator (PROVISIONAL).
    """
    path_type: CandidatePathType
    trajectory: Tuple[Pose2D, ...]
    evaluation: CandidateSafetyEvaluation
    is_geometrically_clear: bool
    validation_result: ValidationResult
    arc_length_m: float
    turning_radius_m: Optional[float] = None
    reason: str = ""
    coverage_result: Optional[CoverageValidationResult] = None

    def as_dict(self) -> Dict[str, Any]:
        """Serializes candidate evaluation to dictionary."""
        return {
            "path_type": self.path_type.value,
            "evaluation": self.evaluation.value,
            "is_geometrically_clear": self.is_geometrically_clear,
            "pose_count": len(self.trajectory),
            "arc_length_m": round(self.arc_length_m, 3),
            "turning_radius_m": round(self.turning_radius_m, 3) if self.turning_radius_m else None,
            "minimum_clearance": self.validation_result.minimum_clearance,
            "coverage_result": self.coverage_result.as_dict() if self.coverage_result else None,
            "reason": self.reason,
        }


class CandidateTrajectoryGenerator:
    """
    Generates and evaluates candidate forward trajectories against stationary
    LiDAR scan snapshots and obstacle point clouds using swept-path validation.
    """

    # Default trajectory distance limits (configurable software parameters)
    DEFAULT_STRAIGHT_DISTANCE_M: float = 0.40  # 400 mm forward probe
    DEFAULT_TURN_ARC_LENGTH_M: float = 0.45    # 450 mm curving arc length
    DEFAULT_REVERSE_DISTANCE_M: float = 0.35   # 350 mm reverse probe (when explicitly evaluated)

    def __init__(
        self,
        validator: Optional[SweptPathValidator] = None,
        geometry: Optional[CartGeometry] = None,
        default_turning_radius_m: Optional[float] = None,
        default_margin: float = 0.05,
        coverage_validator: Optional[CandidateCoverageValidator] = None,
        straight_forward_sector_deg: Optional[float] = None,
    ) -> None:
        """
        Initializes the CandidateTrajectoryGenerator.

        Args:
            validator: SweptPathValidator instance. If None, instantiates a default.
            geometry: CartGeometry instance. If None, reuses validator's geometry.
            default_turning_radius_m: Explicit turning radius (meters). Marked UNVERIFIED.
            default_margin: Safety margin (meters) passed to swept-path validator.
            coverage_validator: Optional CandidateCoverageValidator for candidate-specific
                                ray-level observation coverage validation.
            straight_forward_sector_deg: Optional forward half-angle (degrees in (0, 180])
                                         applied STRICTLY to `STRAIGHT_FORWARD` candidates.
                                         Curving/turning candidates NEVER use forward-only
                                         coverage and ALWAYS evaluate their full swept path.
        """
        if validator is not None:
            self._validator = validator
        else:
            self._validator = SweptPathValidator(geometry=geometry, default_margin=default_margin)

        if coverage_validator is not None:
            self._coverage_validator = coverage_validator
        else:
            self._coverage_validator = CandidateCoverageValidator(
                swept_validator=self._validator,
            )

        if straight_forward_sector_deg is not None:
            if (
                not isinstance(straight_forward_sector_deg, (int, float))
                or isinstance(straight_forward_sector_deg, bool)
                or math.isnan(straight_forward_sector_deg)
                or math.isinf(straight_forward_sector_deg)
                or straight_forward_sector_deg <= 0.0
                or straight_forward_sector_deg > 180.0
            ):
                raise ValueError(
                    f"straight_forward_sector_deg must be in (0, 180] degrees, got {straight_forward_sector_deg}"
                )
            self.straight_forward_sector_deg: Optional[float] = float(straight_forward_sector_deg)
        else:
            self.straight_forward_sector_deg = None

        self.default_turning_radius_m = default_turning_radius_m
        self.default_margin = default_margin

    @property
    def validator(self) -> SweptPathValidator:
        """Underlying SweptPathValidator instance."""
        return self._validator

    @property
    def coverage_validator(self) -> CandidateCoverageValidator:
        """Underlying CandidateCoverageValidator instance."""
        return self._coverage_validator

    @property
    def footprint(self) -> CartFootprint:
        """CartFootprint representation."""
        return self._validator.footprint

    # -------------------------------------------------------------------------
    # Candidate Generation Methods
    # -------------------------------------------------------------------------

    def generate_straight_candidate(
        self,
        start_pose: Pose2D,
        distance_m: float = DEFAULT_STRAIGHT_DISTANCE_M,
    ) -> Tuple[Pose2D, ...]:
        """
        Generates a forward straight-line trajectory along the cart's heading.

        Args:
            start_pose: Current Pose2D (vehicle or map frame).
            distance_m: Forward travel distance in meters (must be non-negative).

        Returns:
            Tuple of densely sampled Pose2D poses.
        """
        if not isinstance(start_pose, Pose2D):
            raise TypeError(f"start_pose must be Pose2D, got {type(start_pose)}")
        if not isinstance(distance_m, (int, float)) or math.isnan(distance_m) or math.isinf(distance_m):
            raise ValueError(f"distance_m must be finite real number, got {distance_m}")
        if distance_m < 0.0:
            raise ValueError(f"Forward trajectory distance cannot be negative (reverse disabled): {distance_m}")

        poses = self._validator.generate_straight_trajectory(start_pose, distance_m=distance_m)
        return tuple(poses)

    def generate_reverse_candidate(
        self,
        start_pose: Pose2D,
        distance_m: float = DEFAULT_REVERSE_DISTANCE_M,
    ) -> Tuple[Pose2D, ...]:
        """
        Generates a straight reverse trajectory (`-distance_m` along current heading)
        for explicit rear swept-path collision and rear LiDAR coverage validation.

        Args:
            start_pose: Current Pose2D (cart-local origin Pose2D(0, 0, 0)).
            distance_m: Positive reverse travel magnitude in meters (`>= 0`).
        """
        if not isinstance(start_pose, Pose2D):
            raise TypeError(f"start_pose must be Pose2D, got {type(start_pose)}")
        if (
            isinstance(distance_m, bool)
            or not isinstance(distance_m, (int, float))
            or math.isnan(distance_m)
            or math.isinf(distance_m)
            or distance_m < 0.0
        ):
            raise ValueError(f"Reverse trajectory distance magnitude must be non-negative finite, got {distance_m}")

        poses = self._validator.generate_straight_trajectory(start_pose, distance_m=-float(distance_m))
        return tuple(poses)

    def generate_curving_candidate(
        self,
        start_pose: Pose2D,
        direction: str,
        turning_radius_m: Optional[float] = None,
        arc_length_m: float = DEFAULT_TURN_ARC_LENGTH_M,
    ) -> Tuple[Pose2D, ...]:
        """
        Generates a forward-curving circular arc trajectory.

        Args:
            start_pose: Current Pose2D.
            direction: 'left' or 'right'.
            turning_radius_m: Radius of axle trajectory curve (must be strictly positive).
                              UNVERIFIED on physical hardware.
            arc_length_m: Travel distance along the arc (must be non-negative).

        Returns:
            Tuple of densely sampled Pose2D poses along the forward-curving turn.
        """
        if not isinstance(start_pose, Pose2D):
            raise TypeError(f"start_pose must be Pose2D, got {type(start_pose)}")

        radius = turning_radius_m if turning_radius_m is not None else self.default_turning_radius_m
        if radius is None:
            raise ValueError(
                "turning_radius_m must be explicitly provided. "
                "Turning radius is an unverified hardware parameter and cannot be defaulted."
            )
        if not isinstance(radius, (int, float)) or math.isnan(radius) or math.isinf(radius) or radius <= 0.0:
            raise ValueError(f"turning_radius_m must be strictly positive finite number, got {radius}")

        if not isinstance(arc_length_m, (int, float)) or math.isnan(arc_length_m) or math.isinf(arc_length_m) or arc_length_m < 0.0:
            raise ValueError(f"arc_length_m must be non-negative finite number, got {arc_length_m}")

        norm_dir = direction.strip().lower()
        if norm_dir not in ("left", "right"):
            raise ValueError(f"direction must be 'left' or 'right', got {direction}")

        poses = self._validator.generate_forward_curving_trajectory(
            start_pose=start_pose,
            arc_length_m=arc_length_m,
            turning_radius_m=radius,
            direction=norm_dir,
        )
        return tuple(poses)

    # -------------------------------------------------------------------------
    # Candidate Evaluation Against Sensor Snapshots
    # -------------------------------------------------------------------------

    def evaluate_candidate(
        self,
        path_type: CandidatePathType,
        trajectory: Sequence[Pose2D],
        snapshot: Optional[LidarScanSnapshot],
        additional_obstacles: Optional[Sequence[Union[Point2D, Tuple[float, float]]]] = None,
        margin: Optional[float] = None,
        turning_radius_m: Optional[float] = None,
        now_monotonic: Optional[float] = None,
        forward_only_sector_deg: Optional[float] = None,
    ) -> EvaluatedCandidate:
        """
        Evaluates a candidate trajectory against sensor data, separating
        COLLISION from UNKNOWN_SPACE and GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS.

        Args:
            path_type: CandidatePathType enum.
            trajectory: Sequence of Pose2D poses.
            snapshot: LidarScanSnapshot. If None or stale, flags UNKNOWN_SPACE.
            additional_obstacles: Optional extra obstacle points (e.g. ultrasonic points).
            margin: Safety padding margin in meters.
            turning_radius_m: Turning radius for record keeping.
            now_monotonic: Monotonic timestamp override for testing.
            forward_only_sector_deg: Optional forward coverage half-angle (deg).
                                     Applied STRICTLY to `STRAIGHT_FORWARD` only;
                                     explicitly ignored for `CURVING_LEFT` / `CURVING_RIGHT`
                                     so turning paths ALWAYS validate their full swept path.

        Returns:
            EvaluatedCandidate containing evaluation classification and diagnostic rationale.
        """
        val_margin = margin if margin is not None else self.default_margin

        # Forward-only rules apply STRICTLY to STRAIGHT_FORWARD motion — NEVER turning paths.
        effective_forward_sector_deg: Optional[float] = None
        if path_type == CandidatePathType.STRAIGHT_FORWARD:
            effective_forward_sector_deg = (
                forward_only_sector_deg
                if forward_only_sector_deg is not None
                else self.straight_forward_sector_deg
            )

        if not trajectory:
            dummy_res = ValidationResult(
                status=ValidationStatus.INVALID_INPUT,
                is_safe=False,
                reason="Trajectory sequence is empty.",
            )
            return EvaluatedCandidate(
                path_type=path_type,
                trajectory=(),
                evaluation=CandidateSafetyEvaluation.INVALID_CONFIGURATION,
                is_geometrically_clear=False,
                validation_result=dummy_res,
                arc_length_m=0.0,
                turning_radius_m=turning_radius_m,
                reason="Trajectory sequence is empty.",
            )

        traj_tuple = tuple(trajectory)

        # 1. Check Sensor Snapshot Availability & Freshness
        if snapshot is None:
            # Sensor data absent: observability cannot be established.
            # is_safe=False because UNKNOWN_SPACE must never be interpreted as clearance.
            dummy_res = ValidationResult(
                status=ValidationStatus.INVALID_INPUT,
                is_safe=False,
                reason="No LiDAR snapshot provided; sensor coverage cannot be verified.",
            )
            return EvaluatedCandidate(
                path_type=path_type,
                trajectory=traj_tuple,
                evaluation=CandidateSafetyEvaluation.UNKNOWN_SPACE,
                is_geometrically_clear=False,
                validation_result=dummy_res,
                arc_length_m=self._compute_path_length(traj_tuple),
                turning_radius_m=turning_radius_m,
                reason="UNKNOWN_SPACE: No LiDAR scan snapshot provided. Observability unverified.",
            )

        if not snapshot.is_fresh(now_monotonic=now_monotonic):
            # Stale sensor data: observations are too old to authorise forward motion.
            # is_safe=False because UNKNOWN_SPACE must never be interpreted as clearance.
            dummy_res = ValidationResult(
                status=ValidationStatus.INVALID_INPUT,
                is_safe=False,
                reason="LiDAR snapshot is stale; sensor data has expired.",
            )
            return EvaluatedCandidate(
                path_type=path_type,
                trajectory=traj_tuple,
                evaluation=CandidateSafetyEvaluation.UNKNOWN_SPACE,
                is_geometrically_clear=False,
                validation_result=dummy_res,
                arc_length_m=self._compute_path_length(traj_tuple),
                turning_radius_m=turning_radius_m,
                reason=(
                    f"UNKNOWN_SPACE: LiDAR snapshot is stale "
                    f"(timestamp {snapshot.timestamp_monotonic:.2f}). Movement unauthorized."
                ),
            )

        # 2. Gather External Obstacle Points in Cart Frame
        # Geometric chassis self-returns (`is_chassis_self_return == True`, i.e. inside
        # `[x_rear, x_front] x [y_right, y_left]` at capture time) are excluded from
        # external collision obstacles so the cart never collides with its own rear
        # brackets/chassis at Pose 0, while genuine external obstacles even millimetres
        # outside any bumper remain active. Self-return rays STILL remain in
        # `snapshot.valid_rays` at their true stopping range so occluded unknown space
        # behind cart components is NEVER converted into free space in Step 4 below.
        dims = snapshot.dimensions
        if snapshot.external_obstacle_points or snapshot.self_chassis_points:
            base_external_points = snapshot.external_obstacle_points
        else:
            base_external_points = tuple(
                pt for pt in snapshot.cart_local_points
                if not is_chassis_self_return(pt, dimensions=dims)
            )

        if effective_forward_sector_deg is not None:
            combined_obstacles: List[Point2D] = []
            for pt in base_external_points:
                if pt.x <= dims.x_front + 1e-9:
                    sensor_pt = local_to_lidar(pt, dimensions=dims)
                    signed_deg = math.degrees(math.atan2(sensor_pt.y, sensor_pt.x))
                    if abs(signed_deg) > effective_forward_sector_deg + 1e-9:
                        continue
                combined_obstacles.append(pt)
        elif path_type == CandidatePathType.STRAIGHT_REVERSE:
            # Straight reverse moves strictly backward (-X):
            # - Obstacles ahead of the front bumper (`pt.x > dims.x_front`) recede away.
            # - Obstacles alongside the front half (`pt.x > 0.05` and outside physical
            #   width `|pt.y| > dims.y_left + 0.01`) stay laterally clear and recede past
            #   the front bumper without blocking escape from a close (<5cm) front-corner wall.
            # - All rear and rear-flank obstacles (`pt.x <= 0.05` or inside physical width)
            #   remain strictly enforced with full `val_margin`.
            combined_obstacles = [
                pt
                for pt in base_external_points
                if pt.x <= dims.x_front + 1e-6
                and not (pt.x > 0.05 and abs(pt.y) > dims.y_left + 0.01)
            ]
        else:
            combined_obstacles = list(base_external_points)

        if additional_obstacles:
            for obs in additional_obstacles:
                pt_obs: Optional[Point2D] = None
                if isinstance(obs, Point2D):
                    pt_obs = obs
                elif isinstance(obs, (tuple, list)) and len(obs) >= 2:
                    pt_obs = Point2D(float(obs[0]), float(obs[1]))
                if pt_obs is not None:
                    if (
                        path_type == CandidatePathType.STRAIGHT_REVERSE
                        and pt_obs.x > dims.x_front + 1e-6
                    ):
                        continue
                    combined_obstacles.append(pt_obs)

        # 3. Swept-Path Collision Validation (evaluated before coverage so a confirmed
        #    obstacle collision is always classified as COLLISION, not UNKNOWN_SPACE,
        #    even when space behind that obstacle is occluded).
        val_res = self._validator.validate_trajectory(
            trajectory=traj_tuple,
            obstacles=combined_obstacles,
            margin=val_margin,
            auto_densify=True,
        )

        arc_len = self._compute_path_length(traj_tuple)

        if val_res.status == ValidationStatus.COLLISION:
            return EvaluatedCandidate(
                path_type=path_type,
                trajectory=traj_tuple,
                evaluation=CandidateSafetyEvaluation.COLLISION,
                is_geometrically_clear=False,
                validation_result=val_res,
                arc_length_m=arc_len,
                turning_radius_m=turning_radius_m,
                reason=val_res.reason,
            )
        elif val_res.status == ValidationStatus.INVALID_INPUT:
            return EvaluatedCandidate(
                path_type=path_type,
                trajectory=traj_tuple,
                evaluation=CandidateSafetyEvaluation.INVALID_CONFIGURATION,
                is_geometrically_clear=False,
                validation_result=val_res,
                arc_length_m=arc_len,
                turning_radius_m=turning_radius_m,
                reason=val_res.reason,
            )

        # 4. Candidate-Specific Ray-Level Observation Coverage Validation
        #    Does NOT rely on scalar point count as a substitute for coverage.
        #    Rejects angular gaps, missing/invalid measurements, and space occluded
        #    behind measured returns as UNKNOWN_SPACE with is_safe=False.
        coverage_res = self._coverage_validator.validate_trajectory_coverage(
            trajectory=traj_tuple,
            snapshot=snapshot,
            margin=val_margin,
            auto_densify=True,
            forward_only_sector_deg=effective_forward_sector_deg,
        )

        if coverage_res.status == CoverageStatus.INVALID_INPUT:
            dummy_res = ValidationResult(
                status=ValidationStatus.INVALID_INPUT,
                is_safe=False,
                reason=coverage_res.reason,
            )
            return EvaluatedCandidate(
                path_type=path_type,
                trajectory=traj_tuple,
                evaluation=CandidateSafetyEvaluation.INVALID_CONFIGURATION,
                is_geometrically_clear=False,
                validation_result=dummy_res,
                arc_length_m=arc_len,
                turning_radius_m=turning_radius_m,
                reason=coverage_res.reason,
                coverage_result=coverage_res,
            )

        if not coverage_res.is_covered:
            dummy_res = ValidationResult(
                status=ValidationStatus.INVALID_INPUT,
                is_safe=False,
                reason=coverage_res.reason,
            )
            return EvaluatedCandidate(
                path_type=path_type,
                trajectory=traj_tuple,
                evaluation=CandidateSafetyEvaluation.UNKNOWN_SPACE,
                is_geometrically_clear=False,
                validation_result=dummy_res,
                arc_length_m=arc_len,
                turning_radius_m=turning_radius_m,
                reason=f"UNKNOWN_SPACE: {coverage_res.reason}",
                coverage_result=coverage_res,
            )

        # 5. Reached here: No collision with supplied discrete points AND provisional
        #    candidate-specific coverage criteria satisfied.
        #    NOTE: Still PROVISIONAL (uncalibrated LiDAR) — NOT physical movement authorization.
        min_clr_str = (
            f"{val_res.minimum_clearance:.3f}m"
            if val_res.minimum_clearance is not None
            else "N/A"
        )
        return EvaluatedCandidate(
            path_type=path_type,
            trajectory=traj_tuple,
            evaluation=CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS,
            is_geometrically_clear=True,
            validation_result=val_res,
            arc_length_m=arc_len,
            turning_radius_m=turning_radius_m,
            reason=(
                f"GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS: No collision detected with "
                f"{len(combined_obstacles)} evaluated obstacle points across {val_res.sampled_pose_count} "
                f"sampled poses (min clearance: {min_clr_str}); provisional candidate-specific "
                f"coverage satisfied ({coverage_res.evaluated_sample_count} samples). "
                f"Note: PROVISIONAL (uncalibrated LiDAR) — this does not guarantee unobserved "
                f"space is clear and does not authorize physical movement."
            ),
            coverage_result=coverage_res,
        )

    def generate_and_evaluate_all_candidates(
        self,
        start_pose: Pose2D,
        snapshot: Optional[LidarScanSnapshot],
        turning_radius_m: float,
        straight_distance_m: float = DEFAULT_STRAIGHT_DISTANCE_M,
        turn_arc_length_m: float = DEFAULT_TURN_ARC_LENGTH_M,
        additional_obstacles: Optional[Sequence[Union[Point2D, Tuple[float, float]]]] = None,
        margin: Optional[float] = None,
        now_monotonic: Optional[float] = None,
    ) -> List[EvaluatedCandidate]:
        """
        Generates and evaluates all three standard forward candidates:
        1. Straight Forward
        2. Curving Left
        3. Curving Right

        Returns:
            List of 3 EvaluatedCandidate objects.
        """
        # 1. Straight Forward
        straight_traj = self.generate_straight_candidate(start_pose, distance_m=straight_distance_m)
        eval_straight = self.evaluate_candidate(
            path_type=CandidatePathType.STRAIGHT_FORWARD,
            trajectory=straight_traj,
            snapshot=snapshot,
            additional_obstacles=additional_obstacles,
            margin=margin,
            turning_radius_m=None,
            now_monotonic=now_monotonic,
        )

        # 2. Curving Left
        left_traj = self.generate_curving_candidate(
            start_pose, direction="left", turning_radius_m=turning_radius_m, arc_length_m=turn_arc_length_m
        )
        eval_left = self.evaluate_candidate(
            path_type=CandidatePathType.CURVING_LEFT,
            trajectory=left_traj,
            snapshot=snapshot,
            additional_obstacles=additional_obstacles,
            margin=margin,
            turning_radius_m=turning_radius_m,
            now_monotonic=now_monotonic,
        )

        # 3. Curving Right
        right_traj = self.generate_curving_candidate(
            start_pose, direction="right", turning_radius_m=turning_radius_m, arc_length_m=turn_arc_length_m
        )
        eval_right = self.evaluate_candidate(
            path_type=CandidatePathType.CURVING_RIGHT,
            trajectory=right_traj,
            snapshot=snapshot,
            additional_obstacles=additional_obstacles,
            margin=margin,
            turning_radius_m=turning_radius_m,
            now_monotonic=now_monotonic,
        )

        return [eval_straight, eval_left, eval_right]

    @staticmethod
    def _compute_path_length(trajectory: Sequence[Pose2D]) -> float:
        """Computes cumulative path length along a sequence of poses."""
        if len(trajectory) < 2:
            return 0.0
        total_len = 0.0
        for i in range(len(trajectory) - 1):
            p1 = trajectory[i]
            p2 = trajectory[i + 1]
            total_len += math.hypot(p2.x - p1.x, p2.y - p1.y)
        return total_len
