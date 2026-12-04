"""
CartMate Opt-In Active Shadow Path Planner Integration Module (Stage F / Stage G)
=================================================================================
Bridges the validated offline Shadow path-planning stack:
- `CandidateTrajectoryGenerator`
- `SweptPathValidator`
- `CandidateCoverageValidator`
- `LidarScanSnapshot`
into an explicit, strictly gated, opt-in active navigation planner and motor-command
authorization interface.

Architecture & Safety Invariants:
---------------------------------
1. Reuse Without Duplication:
   Directly reuses `CandidateTrajectoryGenerator`, `SweptPathValidator`,
   `CandidateCoverageValidator`, and `LidarScanSnapshot`.
   `ShadowEvaluationWorker` / Shadow Mode remains strictly observational-only.
2. Disabled by Default (`enabled=False`):
   Does NOT authorize motor commands unless explicitly enabled after offline and
   hardware validation prerequisites pass.
3. Unknown Space Is NEVER Free Space:
   Any candidate classified as `UNKNOWN_SPACE` or with `coverage_result.is_covered
   == False` is rejected. When no candidate is both geometrically collision-free
   AND coverage-verified, the planner commands `STOP` with `authorizes_movement=False`.
4. Fresh Sensor Data Barrier:
   Requires both a fresh `LidarScanSnapshot` (monotonic age <= `max_lidar_age_s`,
   usable points >= `min_usable_points`) and fresh 4-channel front ultrasonic
   telemetry (`is_fresh == True`, all 4 front channels > `ultrasonic_stop_cm`).
5. Immutable Original Destination & Temporary Alternative Waypoints:
   Preserves the original MQTT destination `(target_x, target_y)` unchanged throughout
   obstacle avoidance. Avoidance maneuvers establish temporary alternative waypoints
   that automatically clear once reached or once the direct route to the original
   destination is clear and covered.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
    EvaluatedCandidate,
)
from navigation.coverage_validator import (
    CandidateCoverageValidator,
    DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
)
from navigation.geometry import CartDimensions, CartGeometry, Point2D, Pose2D
from navigation.lidar_scan_snapshot import (
    DEFAULT_LIDAR_STALE_TIMEOUT_S,
    LidarScanSnapshot,
)
from navigation.shadow_evaluator import DEFAULT_SHADOW_TURNING_RADIUS_M
from navigation.swept_path_validator import SweptPathValidator


def _normalize_angle_deg(angle_deg: float) -> float:
    """Normalizes an angle in degrees to `[-180.0, 180.0]`."""
    a = (angle_deg + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


@dataclass(frozen=True)
class OriginalDestination:
    """Immutable final destination received from MQTT."""
    x: float
    y: float
    shelf_id: str = "TARGET"
    order_id: str = "ORD_0001"

    def __post_init__(self) -> None:
        if (
            isinstance(self.x, bool)
            or isinstance(self.y, bool)
            or not isinstance(self.x, (int, float))
            or not isinstance(self.y, (int, float))
            or not math.isfinite(float(self.x))
            or not math.isfinite(float(self.y))
        ):
            raise ValueError(f"OriginalDestination coordinates must be finite numbers, got ({self.x!r}, {self.y!r})")


@dataclass(frozen=True)
class TemporaryAlternativeWaypoint:
    """Temporary local avoidance waypoint that never replaces OriginalDestination."""
    x: float
    y: float
    path_type: CandidatePathType
    created_at_monotonic: float
    reach_radius_m: float = 0.18
    max_lifetime_s: float = 4.0


@dataclass(frozen=True)
class ActivePlannerDecision:
    """
    Immutable decision and motor-command authorization record for one control cycle.
    """
    command: str
    action_tag: str
    authorizes_movement: bool
    reason: str
    selected_candidate: Optional[CandidatePathType]
    original_destination: Optional[OriginalDestination]
    temporary_waypoint: Optional[TemporaryAlternativeWaypoint]
    active_target_xy: Optional[Tuple[float, float]]
    distance_to_original_m: Optional[float]
    heading_error_to_active_deg: Optional[float]
    candidates: Tuple[EvaluatedCandidate, ...] = ()
    rejected_reasons: Dict[str, str] = None  # type: ignore[assignment]
    is_provisional: bool = True
    turning_radius_verified: bool = False

    def __post_init__(self) -> None:
        if self.rejected_reasons is None:
            object.__setattr__(self, "rejected_reasons", {})
        else:
            object.__setattr__(self, "rejected_reasons", dict(self.rejected_reasons))
        if self.command in ("STOP", "REACHED", "EMERGENCY_STOP") and self.authorizes_movement:
            raise ValueError(f"Non-moving command {self.command} must never set authorizes_movement=True.")


class ActiveShadowPathPlanner:
    """
    Opt-in active navigation planner and motor-command authorization gateway
    reusing `CandidateTrajectoryGenerator`, `SweptPathValidator`, and
    `CandidateCoverageValidator`.
    """

    def __init__(
        self,
        *,
        enabled: bool = False,
        generator: Optional[CandidateTrajectoryGenerator] = None,
        dimensions: Optional[CartDimensions] = None,
        turning_radius_m: float = DEFAULT_SHADOW_TURNING_RADIUS_M,
        straight_distance_m: float = CandidateTrajectoryGenerator.DEFAULT_STRAIGHT_DISTANCE_M,
        turn_arc_length_m: float = CandidateTrajectoryGenerator.DEFAULT_TURN_ARC_LENGTH_M,
        safety_margin_m: float = 0.05,
        max_angular_gap_deg: float = 10.0,
        max_lidar_age_s: float = DEFAULT_LIDAR_STALE_TIMEOUT_S,
        min_usable_points: int = 10,
        ultrasonic_stop_cm: float = 20.0,
        reach_tolerance_m: float = 0.25,
        angle_tolerance_deg: float = 18.0,
        bypass_reach_radius_m: float = 0.18,
        bypass_max_lifetime_s: float = 4.0,
        straight_forward_coverage_half_angle_deg: Optional[float] = DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
    ) -> None:
        self.enabled = bool(enabled)
        self.dimensions = dimensions if dimensions is not None else CartDimensions()
        self.turning_radius_m = float(turning_radius_m)
        self.straight_distance_m = float(straight_distance_m)
        self.turn_arc_length_m = float(turn_arc_length_m)
        self.safety_margin_m = float(safety_margin_m)
        self.max_lidar_age_s = float(max_lidar_age_s)
        self.min_usable_points = int(min_usable_points)
        self.ultrasonic_stop_cm = float(ultrasonic_stop_cm)
        self.reach_tolerance_m = float(reach_tolerance_m)
        self.angle_tolerance_deg = float(angle_tolerance_deg)
        self.bypass_reach_radius_m = float(bypass_reach_radius_m)
        self.bypass_max_lifetime_s = float(bypass_max_lifetime_s)
        self.straight_forward_coverage_half_angle_deg = (
            float(straight_forward_coverage_half_angle_deg)
            if straight_forward_coverage_half_angle_deg is not None
            else None
        )

        if generator is not None:
            self.generator = generator
        else:
            geom = CartGeometry(self.dimensions)
            swept = SweptPathValidator(geometry=geom, default_margin=self.safety_margin_m)
            cov = CandidateCoverageValidator(
                swept_validator=swept,
                max_angular_gap_deg=max_angular_gap_deg,
            )
            self.generator = CandidateTrajectoryGenerator(
                validator=swept,
                geometry=geom,
                default_turning_radius_m=self.turning_radius_m,
                default_margin=self.safety_margin_m,
                coverage_validator=cov,
                straight_forward_sector_deg=self.straight_forward_coverage_half_angle_deg,
            )

        self._original_destination: Optional[OriginalDestination] = None
        self._temporary_waypoint: Optional[TemporaryAlternativeWaypoint] = None
        self._arrival_reached: bool = False

    @property
    def original_destination(self) -> Optional[OriginalDestination]:
        return self._original_destination

    @property
    def temporary_waypoint(self) -> Optional[TemporaryAlternativeWaypoint]:
        return self._temporary_waypoint

    @property
    def arrival_reached(self) -> bool:
        return self._arrival_reached

    def set_destination(
        self,
        target_x: float,
        target_y: float,
        *,
        shelf_id: str = "TARGET",
        order_id: str = "ORD_0001",
    ) -> OriginalDestination:
        """Sets a new immutable final destination and resets temporary avoidance state."""
        dest = OriginalDestination(
            x=float(target_x),
            y=float(target_y),
            shelf_id=str(shelf_id),
            order_id=str(order_id),
        )
        self._original_destination = dest
        self._temporary_waypoint = None
        self._arrival_reached = False
        return dest

    def clear_destination(self) -> None:
        """Clears destination and temporary avoidance state."""
        self._original_destination = None
        self._temporary_waypoint = None
        self._arrival_reached = False

    @staticmethod
    def _is_candidate_eligible(candidate: EvaluatedCandidate) -> bool:
        return bool(
            candidate.evaluation == CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS
            and candidate.is_geometrically_clear
            and candidate.validation_result.is_safe
            and candidate.coverage_result is not None
            and candidate.coverage_result.is_covered
        )

    @staticmethod
    def _check_front_ultrasonic(
        us_data: Optional[Dict[str, Any]],
        stop_threshold_cm: float,
    ) -> Tuple[bool, bool, Optional[float], str]:
        """Returns `(is_ready, is_blocked, min_cm, reason)`."""
        if not isinstance(us_data, dict) or us_data.get("is_fresh") is not True:
            return False, False, None, "ultrasonic_telemetry_stale_or_missing"

        vals: List[float] = []
        for k in ("F", "B", "L", "R"):
            v = us_data.get(k)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) < 0.0:
                return False, False, None, f"ultrasonic_channel_{k}_invalid"
            vals.append(float(v))

        min_cm = min(vals)
        if min_cm <= stop_threshold_cm:
            return True, True, min_cm, f"ultrasonic_front_obstacle ({min_cm:.1f}cm <= {stop_threshold_cm:.1f}cm)"
        return True, False, min_cm, "ok"

    def _update_temporary_waypoint_lifecycle(
        self,
        cart_x: float,
        cart_y: float,
        now_mono: float,
    ) -> None:
        if self._temporary_waypoint is None:
            return
        wp = self._temporary_waypoint
        dist_to_temp = math.hypot(wp.x - cart_x, wp.y - cart_y)
        expired = (now_mono - wp.created_at_monotonic) >= wp.max_lifetime_s
        if dist_to_temp <= wp.reach_radius_m or expired:
            self._temporary_waypoint = None

    def _create_temporary_waypoint_from_candidate(
        self,
        candidate: EvaluatedCandidate,
        cart_x: float,
        cart_y: float,
        cart_theta_deg: float,
        now_mono: float,
    ) -> TemporaryAlternativeWaypoint:
        end_pose = candidate.trajectory[-1] if candidate.trajectory else Pose2D(0.0, 0.0, 0.0)
        rad = math.radians(cart_theta_deg)
        wx = cart_x + (end_pose.x * math.cos(rad) - end_pose.y * math.sin(rad))
        wy = cart_y + (end_pose.x * math.sin(rad) + end_pose.y * math.cos(rad))
        return TemporaryAlternativeWaypoint(
            x=round(wx, 4),
            y=round(wy, 4),
            path_type=candidate.path_type,
            created_at_monotonic=now_mono,
            reach_radius_m=self.bypass_reach_radius_m,
            max_lifetime_s=self.bypass_max_lifetime_s,
        )

    def evaluate_step(
        self,
        *,
        snapshot: Optional[LidarScanSnapshot],
        us_data: Optional[Dict[str, Any]],
        cart_pose: Optional[Dict[str, float]],
        has_localization_uncertainty: bool = False,
        is_emergency_stop: bool = False,
        is_cancelled: bool = False,
        now_monotonic: Optional[float] = None,
    ) -> ActivePlannerDecision:
        """
        Evaluates one active navigation step and returns an `ActivePlannerDecision`.
        Never mutates `self.original_destination`.
        """
        now_mono = time.monotonic() if now_monotonic is None else float(now_monotonic)

        if is_emergency_stop:
            self._temporary_waypoint = None
            return ActivePlannerDecision(
                command="EMERGENCY_STOP",
                action_tag="EMERGENCY_STOP",
                authorizes_movement=False,
                reason="Emergency stop active.",
                selected_candidate=None,
                original_destination=self._original_destination,
                temporary_waypoint=None,
                active_target_xy=None,
                distance_to_original_m=None,
                heading_error_to_active_deg=None,
            )

        if is_cancelled:
            self._temporary_waypoint = None
            return ActivePlannerDecision(
                command="STOP",
                action_tag="CANCELLED",
                authorizes_movement=False,
                reason="Navigation cancelled.",
                selected_candidate=None,
                original_destination=self._original_destination,
                temporary_waypoint=None,
                active_target_xy=None,
                distance_to_original_m=None,
                heading_error_to_active_deg=None,
            )

        if not self.enabled:
            return ActivePlannerDecision(
                command="STOP",
                action_tag="PLANNER_DISABLED",
                authorizes_movement=False,
                reason="ActiveShadowPathPlanner is disabled (opt-in required).",
                selected_candidate=None,
                original_destination=self._original_destination,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=None,
                distance_to_original_m=None,
                heading_error_to_active_deg=None,
            )

        if self._original_destination is None:
            return ActivePlannerDecision(
                command="STOP",
                action_tag="WAITING_FOR_WAYPOINTS",
                authorizes_movement=False,
                reason="No destination assigned.",
                selected_candidate=None,
                original_destination=None,
                temporary_waypoint=None,
                active_target_xy=None,
                distance_to_original_m=None,
                heading_error_to_active_deg=None,
            )

        if (
            not isinstance(cart_pose, dict)
            or any(k not in cart_pose for k in ("x", "y", "theta"))
            or any(
                isinstance(cart_pose[k], bool)
                or not isinstance(cart_pose[k], (int, float))
                or not math.isfinite(float(cart_pose[k]))
                for k in ("x", "y", "theta")
            )
        ):
            return ActivePlannerDecision(
                command="STOP",
                action_tag="INVALID_POSE",
                authorizes_movement=False,
                reason="Current cart pose is missing or non-finite.",
                selected_candidate=None,
                original_destination=self._original_destination,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=None,
                distance_to_original_m=None,
                heading_error_to_active_deg=None,
            )

        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        ctheta_deg = float(cart_pose["theta"])

        orig = self._original_destination
        dist_to_orig = math.hypot(orig.x - cx, orig.y - cy)

        if has_localization_uncertainty:
            return ActivePlannerDecision(
                command="STOP",
                action_tag="LOCALIZATION_UNCERTAINTY",
                authorizes_movement=False,
                reason="Longitudinal localization uncertainty active; holding position safely.",
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=(orig.x, orig.y),
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=None,
            )

        if self._arrival_reached or dist_to_orig <= self.reach_tolerance_m:
            self._arrival_reached = True
            self._temporary_waypoint = None
            return ActivePlannerDecision(
                command="REACHED",
                action_tag="TARGET_REACHED",
                authorizes_movement=False,
                reason=f"Reached original destination ({orig.x:.2f}, {orig.y:.2f}) within {self.reach_tolerance_m:.2f}m.",
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=None,
                active_target_xy=(orig.x, orig.y),
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=0.0,
            )

        # Validate LiDAR snapshot freshness and density
        if (
            snapshot is None
            or not isinstance(snapshot, LidarScanSnapshot)
            or not snapshot.is_fresh(max_age_s=self.max_lidar_age_s, now_monotonic=now_mono)
            or not snapshot.has_sufficient_points(min_points=self.min_usable_points)
        ):
            return ActivePlannerDecision(
                command="STOP",
                action_tag="WAITING_FOR_SENSORS",
                authorizes_movement=False,
                reason="LiDAR snapshot missing, stale, or below minimum point density.",
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=(orig.x, orig.y),
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=None,
            )

        # Validate ultrasonic telemetry freshness and front proximity barrier
        us_ready, us_blocked, _, us_reason = self._check_front_ultrasonic(
            us_data, self.ultrasonic_stop_cm
        )
        if not us_ready:
            return ActivePlannerDecision(
                command="STOP",
                action_tag="WAITING_FOR_SENSORS",
                authorizes_movement=False,
                reason=us_reason,
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=(orig.x, orig.y),
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=None,
            )

        if us_blocked:
            return ActivePlannerDecision(
                command="STOP",
                action_tag="ULTRASONIC_OBSTACLE_STOP",
                authorizes_movement=False,
                reason=us_reason,
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=(orig.x, orig.y),
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=None,
            )

        # Update temporary waypoint lifecycle (clear if reached or expired)
        self._update_temporary_waypoint_lifecycle(cx, cy, now_mono)

        # Evaluate all 3 forward candidates using the shared Shadow planner stack
        candidates_list = self.generator.generate_and_evaluate_all_candidates(
            start_pose=Pose2D(0.0, 0.0, 0.0),
            snapshot=snapshot,
            turning_radius_m=self.turning_radius_m,
            straight_distance_m=self.straight_distance_m,
            turn_arc_length_m=self.turn_arc_length_m,
            margin=self.safety_margin_m,
            now_monotonic=now_mono,
        )
        candidates = tuple(candidates_list)
        by_type: Dict[CandidatePathType, EvaluatedCandidate] = {
            c.path_type: c for c in candidates
        }
        eligible: Dict[CandidatePathType, EvaluatedCandidate] = {
            c.path_type: c for c in candidates if self._is_candidate_eligible(c)
        }
        rejected_reasons: Dict[str, str] = {
            c.path_type.value: f"{c.evaluation.value}: {c.reason}"
            for c in candidates
            if c.path_type not in eligible
        }

        if not eligible:
            all_unknown = all(
                c.evaluation == CandidateSafetyEvaluation.UNKNOWN_SPACE for c in candidates
            )
            tag = "UNKNOWN_SPACE_STOP" if all_unknown else "OBSTACLE_BLOCKED"
            return ActivePlannerDecision(
                command="STOP",
                action_tag=tag,
                authorizes_movement=False,
                reason="No candidate trajectory is both collision-free and coverage-verified.",
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=(orig.x, orig.y),
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=None,
                candidates=candidates,
                rejected_reasons=rejected_reasons,
            )

        # Heading error toward original destination
        orig_bearing_deg = math.degrees(math.atan2(orig.y - cy, orig.x - cx))
        err_to_orig_deg = _normalize_angle_deg(orig_bearing_deg - ctheta_deg)

        # If a temporary waypoint is active, check if direct straight path to original
        # destination is now aligned and eligible -> return to original route immediately!
        if (
            self._temporary_waypoint is not None
            and CandidatePathType.STRAIGHT_FORWARD in eligible
            and abs(err_to_orig_deg) <= self.angle_tolerance_deg
        ):
            self._temporary_waypoint = None

        active_xy = (
            (self._temporary_waypoint.x, self._temporary_waypoint.y)
            if self._temporary_waypoint is not None
            else (orig.x, orig.y)
        )
        active_bearing_deg = math.degrees(math.atan2(active_xy[1] - cy, active_xy[0] - cx))
        err_to_active_deg = _normalize_angle_deg(active_bearing_deg - ctheta_deg)

        # Case 1: Well-aligned with active target and STRAIGHT_FORWARD is eligible
        if (
            abs(err_to_active_deg) <= self.angle_tolerance_deg
            and CandidatePathType.STRAIGHT_FORWARD in eligible
        ):
            tag = (
                "FOLLOWING_ALTERNATIVE_PATH"
                if self._temporary_waypoint is not None
                else "DRIVING_FORWARD"
            )
            return ActivePlannerDecision(
                command="MOVE_FORWARD",
                action_tag=tag,
                authorizes_movement=True,
                reason=f"STRAIGHT_FORWARD verified clear and covered toward {active_xy}.",
                selected_candidate=CandidatePathType.STRAIGHT_FORWARD,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=active_xy,
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=round(err_to_active_deg, 2),
                candidates=candidates,
                rejected_reasons=rejected_reasons,
            )

        # Case 2: Need heading alignment toward active target (no front collision)
        if CandidatePathType.STRAIGHT_FORWARD in eligible and abs(err_to_active_deg) > self.angle_tolerance_deg:
            preferred_turn = (
                CandidatePathType.CURVING_LEFT
                if err_to_active_deg > 0.0
                else CandidatePathType.CURVING_RIGHT
            )
            if preferred_turn in eligible:
                cmd = "TURN_LEFT" if preferred_turn == CandidatePathType.CURVING_LEFT else "TURN_RIGHT"
                return ActivePlannerDecision(
                    command=cmd,
                    action_tag="ALIGNING_HEADING",
                    authorizes_movement=True,
                    reason=f"{preferred_turn.value} verified clear and covered for heading alignment ({err_to_active_deg:.1f} deg).",
                    selected_candidate=preferred_turn,
                    original_destination=orig,
                    temporary_waypoint=self._temporary_waypoint,
                    active_target_xy=active_xy,
                    distance_to_original_m=round(dist_to_orig, 4),
                    heading_error_to_active_deg=round(err_to_active_deg, 2),
                    candidates=candidates,
                    rejected_reasons=rejected_reasons,
                )
            # Preferred turn direction is blocked/uncovered -> hold safely rather than turning blind
            return ActivePlannerDecision(
                command="STOP",
                action_tag="TURN_BLOCKED_OR_UNCOVERED",
                authorizes_movement=False,
                reason=f"Required alignment turn {preferred_turn.value} is not clear/covered.",
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=active_xy,
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=round(err_to_active_deg, 2),
                candidates=candidates,
                rejected_reasons=rejected_reasons,
            )

        # Case 3: STRAIGHT_FORWARD is blocked/uncovered -> select best eligible curving alternative
        turn_candidates = [
            eligible[pt]
            for pt in (CandidatePathType.CURVING_LEFT, CandidatePathType.CURVING_RIGHT)
            if pt in eligible
        ]
        if not turn_candidates:
            return ActivePlannerDecision(
                command="STOP",
                action_tag="OBSTACLE_BLOCKED",
                authorizes_movement=False,
                reason="Forward path blocked/uncovered and no curved alternative is eligible.",
                selected_candidate=None,
                original_destination=orig,
                temporary_waypoint=self._temporary_waypoint,
                active_target_xy=active_xy,
                distance_to_original_m=round(dist_to_orig, 4),
                heading_error_to_active_deg=round(err_to_active_deg, 2),
                candidates=candidates,
                rejected_reasons=rejected_reasons,
            )

        def _score_turn(c: EvaluatedCandidate) -> Tuple[float, float]:
            # Prefer turn direction closer to original destination bearing, then larger clearance
            end_theta_deg = ctheta_deg + (
                math.degrees(c.trajectory[-1].theta) if c.trajectory else 0.0
            )
            heading_diff = abs(_normalize_angle_deg(orig_bearing_deg - end_theta_deg))
            clearance = (
                c.validation_result.minimum_clearance
                if c.validation_result.minimum_clearance is not None
                else 9.99
            )
            return (-heading_diff, clearance)

        best_turn = max(turn_candidates, key=_score_turn)
        self._temporary_waypoint = self._create_temporary_waypoint_from_candidate(
            best_turn, cx, cy, ctheta_deg, now_mono
        )
        active_xy = (self._temporary_waypoint.x, self._temporary_waypoint.y)
        cmd = "TURN_LEFT" if best_turn.path_type == CandidatePathType.CURVING_LEFT else "TURN_RIGHT"

        return ActivePlannerDecision(
            command=cmd,
            action_tag="AVOIDING_OBSTACLE_ALTERNATIVE_PATH",
            authorizes_movement=True,
            reason=(
                f"Forward path obstructed; selected {best_turn.path_type.value} via temporary "
                f"waypoint ({active_xy[0]:.2f}, {active_xy[1]:.2f}) while preserving original "
                f"destination ({orig.x:.2f}, {orig.y:.2f})."
            ),
            selected_candidate=best_turn.path_type,
            original_destination=orig,
            temporary_waypoint=self._temporary_waypoint,
            active_target_xy=active_xy,
            distance_to_original_m=round(dist_to_orig, 4),
            heading_error_to_active_deg=round(err_to_active_deg, 2),
            candidates=candidates,
            rejected_reasons=rejected_reasons,
        )
