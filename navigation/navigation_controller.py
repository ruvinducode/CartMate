"""
Navigation Controller Module (CartMate Subsystem)
==================================================
Coordinates real-time autonomous closed-loop navigation decisions with strict
fail-closed safety guarantees (ORD_0110 corrective hardening):
1. Emergency-stop absolute precedence over every state (including faults/aborts).
2. Validated startup & runtime sensor readiness:
   - LiDAR freshness + complete-revolution quality (points, angular span, max gap, front cone)
     + candidate-specific ray-level coverage (`CandidateCoverageValidator`, thresholds unchanged).
   - Ultrasonic sensor/communication health separated from front obstacle detection
     (`UltrasonicHealthMonitor`): stale telemetry, Arduino disconnection, malformed
     readings, or missing/faulted channels block movement fail-closed; valid fresh
     `NO_ECHO` (250.0 cm) means no obstacle detected within effective range without
     fabricating a measured distance, while any valid reading `<= 20.0 cm` stops immediately.
3. Bounded stationary localization recovery & mission abort (eliminates permanent
   `LOCALIZATION_UNCERTAINTY` STOP deadlock without blind movement or silent clearing).
4. Heading-aligned goal-directed steering via `PathPlanner` (unconditional heading-blind
   `INITIAL_FORWARD` launch bypass removed).
5. Exact command-specific Arduino ACK verification (rejects unrelated, delayed, STOP, or
   motor-test ACKs) and duplicate LiDAR scan-sequence deduplication.
6. Configurable zero-progress / stall watchdog measuring net pose change from window start
   (immune to duplicate scans and stationary LiDAR jitter).
   Default rationale: `stall_timeout_s=3.5` s (~26 LiDAR revolutions at 7.63 Hz, >2x the
   1.5 s Arduino watchdog) with `stall_min_progress_m=0.03` m (6x ICP 5 mm deadband, 15x
   stationary Phase 2.7 jitter) and `stall_min_turn_deg=3.0` deg (15x 0.2 deg deadband).
7. Ultrasonic <= 20 cm front obstacle protection with bounded fault (never spams
   forward-advancing `TURN_LEFT`/`TURN_RIGHT` commands that Arduino firmware rejects).
"""

import time
import math
import logging
from dataclasses import dataclass
from typing import Dict, Tuple, Optional, Any, List

from safety.ultrasonic_health import (
    DEFAULT_MIN_VERIFICATION_ECHOES,
    DEFAULT_VERIFICATION_TIMEOUT_S,
    ULTRASONIC_PROXIMITY_STOP_CM,
    UltrasonicHealthMonitor,
    classify_ultrasonic_telemetry,
)
from navigation.active_path_planner import TemporaryAlternativeWaypoint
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
from navigation.geometry import CartDimensions, Point2D, Pose2D
from navigation.grid_path_planner import GridPathPlanner
from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.path_planner import PathPlanner
from navigation.obstacle_detector import (
    DEFAULT_MAX_COMPLETE_CIRCULAR_GAP_DEG,
    DEFAULT_MIN_COMPLETE_ANGULAR_SPAN_DEG,
    DEFAULT_MIN_COMPLETE_POSITIVE_POINTS,
    ObstacleDetector,
)
from navigation.odometry import LidarOdometryTracker

logger = logging.getLogger("CartMate.NavigationController")

MOVEMENT_COMMANDS = frozenset({
    "MOVE_FORWARD",
    "MOVE_BACKWARD",
    "TURN_LEFT",
    "TURN_RIGHT",
})

# Exact accepted normalized ACK payloads (after stripping "ACK:" prefix and whitespace)
# for each command. Rejects unrelated, STOP, emergency-stop, sensor-status, or motor-test ACKs.
EXPECTED_ACK_TOKENS: Dict[str, frozenset] = {
    "MOVE_FORWARD": frozenset({"EXECUTING_MOVE_FORWARD", "MOVE_FORWARD"}),
    "MOVE_BACKWARD": frozenset({"EXECUTING_MOVE_BACKWARD", "MOVE_BACKWARD"}),
    "TURN_LEFT": frozenset({"EXECUTING_TURN_LEFT", "TURN_LEFT"}),
    "TURN_RIGHT": frozenset({"EXECUTING_TURN_RIGHT", "TURN_RIGHT"}),
    "STOP": frozenset({"STOP"}),
    "REACHED": frozenset({"STOP", "REACHED"}),
    "EMERGENCY_STOP": frozenset({"EMERGENCY_STOP_ACTIVE"}),
}


def validate_command_ack(cmd: str, ack: Optional[str]) -> bool:
    """
    Validates an Arduino response strictly against the exact command that was issued.
    Returns True ONLY when `ack` is an explicit `ACK:` confirmation matching `cmd`.
    """
    if not isinstance(cmd, str) or not isinstance(ack, str):
        return False
    stripped = ack.strip()
    if not stripped.startswith("ACK:"):
        return False
    payload = stripped[4:].strip()
    allowed = EXPECTED_ACK_TOKENS.get(cmd)
    if allowed is None:
        return False
    return payload in allowed


def _angle_diff_deg(a_deg: float, b_deg: float) -> float:
    """Shortest signed angular difference (a - b) in [-180, 180]."""
    diff = (a_deg - b_deg + 180.0) % 360.0 - 180.0
    return diff


# Short validated straight segment used to level out inside a corridor bypass lane when the
# full 0.60 m forward lookahead is limited only by a side wall / obstacle beyond it.
CORRIDOR_SHORT_STRAIGHT_M: float = 0.30


# Confirmed front-bumper physical mounting geometry for all 4 HC-SR04 channels
# in CartMate rear-axle coordinates (+X forward, +Y left; front bumper at +0.310m,
# half-width = 0.155m):
#   F = Left Front inner, B = Left Corner outer,
#   L = Right Front inner, R = Right Corner outer.
FRONT_ULTRASONIC_SENSOR_MOUNTS: Dict[str, Tuple[float, float, float]] = {
    "F": (0.310, +0.085, +6.0),
    "B": (0.310, +0.145, +5.0),
    "L": (0.310, -0.085, -6.0),
    "R": (0.310, -0.145, -5.0),
}


@dataclass(frozen=True)
class VirtualUltrasonicObstacle:
    """
    Short-term world-frame obstacle point synthesized from a valid front ultrasonic echo.
    Ensures low/glass/dark obstacles unseen by the 2D LiDAR plane remain collision-checked
    by CandidateTrajectoryGenerator while bypassing or after backing away.
    """
    wx: float
    wy: float
    created_at: float
    expires_at: float
    source_channel: str


class NavigationController:
    """
    Stateful closed-loop navigation controller for CartMate autonomous navigation.
    """

    def __init__(
        self,
        path_planner: PathPlanner,
        obstacle_detector: ObstacleDetector,
        odometry_tracker: LidarOdometryTracker,
        reach_tolerance: float = 0.25,
        angle_tolerance: float = 18.0,
        *,
        enforce_candidate_coverage: bool = True,
        turning_radius_m: float = 0.65,
        straight_distance_m: float = 0.60,
        turn_arc_length_m: float = 0.60,
        coverage_margin_m: float = 0.05,
        max_localization_recovery_attempts: int = 5,
        localization_recovery_timeout_s: float = 4.0,
        stall_timeout_s: float = 3.5,
        stall_min_progress_m: float = 0.03,
        stall_min_turn_deg: float = 3.0,
        max_consecutive_ack_timeouts: int = 3,
        max_obstacle_block_duration_s: float = 8.0,
        bypass_reach_radius_m: float = 0.18,
        bypass_max_lifetime_s: float = 4.0,
        enable_reverse_navigation: bool = False,
        reverse_distance_m: float = CandidateTrajectoryGenerator.DEFAULT_REVERSE_DISTANCE_M,
        enable_ultrasonic_avoidance: bool = True,
        ultrasonic_stop_dist_cm: float = ULTRASONIC_PROXIMITY_STOP_CM,
        ultrasonic_avoid_dist_cm: float = 45.0,
        ultrasonic_corner_avoid_dist_cm: Optional[float] = None,
        ultrasonic_virtual_obstacle_ttl_s: float = 8.0,
        enable_ultrasonic_reverse_escape: bool = True,
        ultrasonic_reverse_clear_cm: float = 35.0,
        ultrasonic_max_reverse_m: float = 0.50,
        normal_reverse_min_m: float = 0.50,
        normal_reverse_max_m: float = 1.00,
        hard_max_reverse_m: float = 2.00,
        ultrasonic_close_settle_s: float = 0.20,
        auto_resume_on_total_trap: bool = False,
        gentle_drift_steering: bool = False,
        runtime_straight_max_coverage_gap_deg: Optional[float] = None,
        runtime_turn_max_coverage_gap_deg: Optional[float] = None,
        filter_self_return_pins: bool = False,
        enable_corridor_bypass: bool = False,
        corridor_lane_offset_m: float = 0.42,
        corridor_max_offset_m: float = 0.65,
        corridor_max_heading_deg: float = 60.0,
        corridor_avoid_commit_s: float = 0.80,
        enable_global_path_planner: bool = False,
        initial_plan_min_scans: int = 3,
        initial_plan_timeout_s: float = 1.8,
        global_lookahead_m: float = 0.55,
        global_replan_interval_s: float = 1.2,
        global_off_path_replan_m: float = 0.22,
        min_scan_positive_points: int = DEFAULT_MIN_COMPLETE_POSITIVE_POINTS,
        min_scan_angular_span_deg: float = DEFAULT_MIN_COMPLETE_ANGULAR_SPAN_DEG,
        max_scan_circular_gap_deg: float = DEFAULT_MAX_COMPLETE_CIRCULAR_GAP_DEG,
        straight_forward_coverage_half_angle_deg: Optional[float] = DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
        ultrasonic_health_monitor: Optional[UltrasonicHealthMonitor] = None,
        ultrasonic_min_verification_echoes: int = DEFAULT_MIN_VERIFICATION_ECHOES,
        ultrasonic_verification_timeout_s: float = DEFAULT_VERIFICATION_TIMEOUT_S,
    ):
        self.planner = path_planner
        self.detector = obstacle_detector
        self.tracker = odometry_tracker
        self.reach_tolerance = float(reach_tolerance)
        self.angle_tolerance = float(angle_tolerance)

        # Per-channel ultrasonic health & startup verification monitor
        self.ultrasonic_stop_dist_cm = max(2.0, float(ultrasonic_stop_dist_cm))
        self._us_health_monitor: UltrasonicHealthMonitor = (
            ultrasonic_health_monitor
            if ultrasonic_health_monitor is not None
            else UltrasonicHealthMonitor(
                min_verification_echoes=ultrasonic_min_verification_echoes,
                verification_timeout_s=ultrasonic_verification_timeout_s,
                proximity_stop_cm=self.ultrasonic_stop_dist_cm,
            )
        )

        # Coverage validation (uses CandidateCoverageValidator with ALL default thresholds unchanged:
        # max_angular_gap_deg=10.0, free_space_epsilon_m=0.05).
        # `straight_forward_coverage_half_angle_deg` (default 60.0 deg) is applied STRICTLY to
        # MOVE_FORWARD so side metal-bar and rear Raspberry Pi blind spots do not block straight
        # travel; TURN_LEFT and TURN_RIGHT ALWAYS validate their full swept path (sector=None).
        self.enforce_candidate_coverage = bool(enforce_candidate_coverage)
        self.turning_radius_m = float(turning_radius_m)
        self.straight_distance_m = float(straight_distance_m)
        self.turn_arc_length_m = float(turn_arc_length_m)
        self.coverage_margin_m = float(coverage_margin_m)
        self.bypass_reach_radius_m = float(bypass_reach_radius_m)
        self.bypass_max_lifetime_s = float(bypass_max_lifetime_s)
        self.enable_reverse_navigation = bool(enable_reverse_navigation)
        self.reverse_distance_m = float(reverse_distance_m)

        # 3-Zone Ultrasonic + LiDAR Smart Obstacle Recovery configuration
        self.enable_ultrasonic_avoidance = bool(enable_ultrasonic_avoidance)
        self.ultrasonic_avoid_dist_cm = max(
            self.ultrasonic_stop_dist_cm + 1.0, float(ultrasonic_avoid_dist_cm)
        )
        self.ultrasonic_corner_avoid_dist_cm = (
            max(self.ultrasonic_stop_dist_cm + 1.0, float(ultrasonic_corner_avoid_dist_cm))
            if ultrasonic_corner_avoid_dist_cm is not None
            else self.ultrasonic_avoid_dist_cm
        )
        self.ultrasonic_virtual_obstacle_ttl_s = max(1.0, float(ultrasonic_virtual_obstacle_ttl_s))
        self.enable_ultrasonic_reverse_escape = bool(enable_ultrasonic_reverse_escape)
        self.ultrasonic_reverse_clear_cm = max(
            self.ultrasonic_stop_dist_cm + 2.0, float(ultrasonic_reverse_clear_cm)
        )
        self.ultrasonic_max_reverse_m = max(0.05, min(0.50, float(ultrasonic_max_reverse_m)))
        self.normal_reverse_min_m = max(0.15, min(1.00, float(normal_reverse_min_m)))
        self.normal_reverse_max_m = max(self.normal_reverse_min_m, min(1.50, float(normal_reverse_max_m)))
        self.hard_max_reverse_m = max(self.normal_reverse_max_m, min(2.00, float(hard_max_reverse_m)))
        self.ultrasonic_close_settle_s = max(0.0, float(ultrasonic_close_settle_s))
        self.auto_resume_on_total_trap = bool(auto_resume_on_total_trap)
        self.gentle_drift_steering = bool(gentle_drift_steering)
        self.filter_self_return_pins = bool(filter_self_return_pins)
        self.enable_corridor_bypass = bool(enable_corridor_bypass)
        self.corridor_lane_offset_m = max(0.25, float(corridor_lane_offset_m))
        self.corridor_max_offset_m = max(self.corridor_lane_offset_m + 0.05, float(corridor_max_offset_m))
        self.corridor_max_heading_deg = max(35.0, min(85.0, float(corridor_max_heading_deg)))
        self.corridor_avoid_commit_s = max(0.0, float(corridor_avoid_commit_s))
        self.runtime_straight_max_coverage_gap_deg: Optional[float] = (
            float(runtime_straight_max_coverage_gap_deg)
            if runtime_straight_max_coverage_gap_deg is not None
            else None
        )
        self.runtime_turn_max_coverage_gap_deg: Optional[float] = (
            float(runtime_turn_max_coverage_gap_deg)
            if runtime_turn_max_coverage_gap_deg is not None
            else None
        )
        self.consecutive_drift_turn_steps: int = 0
        self._cart_dims = CartDimensions()
        self.straight_forward_coverage_half_angle_deg: Optional[float] = (
            float(straight_forward_coverage_half_angle_deg)
            if straight_forward_coverage_half_angle_deg is not None
            else None
        )
        self._coverage_validator = (
            CandidateCoverageValidator(max_angular_gap_deg=self.runtime_straight_max_coverage_gap_deg)
            if self.runtime_straight_max_coverage_gap_deg is not None
            else CandidateCoverageValidator()
        )
        self._traj_generator = CandidateTrajectoryGenerator(
            default_turning_radius_m=self.turning_radius_m,
            default_margin=self.coverage_margin_m,
            coverage_validator=self._coverage_validator,
            straight_forward_sector_deg=self.straight_forward_coverage_half_angle_deg,
        )
        # Optional runtime turning/reverse coverage validator (e.g. 15.0 deg to accommodate
        # CartMate's ~11.8-13.7 deg vertical support-rod shadow while keeping 10.0 deg on
        # straight-forward travel and preserving >15.0 deg fail-closed blind-sector rejection).
        if self.runtime_turn_max_coverage_gap_deg is not None:
            self._turn_reverse_coverage_validator = CandidateCoverageValidator(
                max_angular_gap_deg=self.runtime_turn_max_coverage_gap_deg
            )
            self._turn_reverse_traj_generator = CandidateTrajectoryGenerator(
                default_turning_radius_m=self.turning_radius_m,
                default_margin=self.coverage_margin_m,
                coverage_validator=self._turn_reverse_coverage_validator,
                straight_forward_sector_deg=self.straight_forward_coverage_half_angle_deg,
            )
        else:
            self._turn_reverse_coverage_validator = self._coverage_validator
            self._turn_reverse_traj_generator = self._traj_generator

        # Scan completeness policy (aligned with Phase 2.6.B.1 / 2.7)
        self.min_scan_positive_points = int(min_scan_positive_points)
        self.min_scan_angular_span_deg = float(min_scan_angular_span_deg)
        self.max_scan_circular_gap_deg = float(max_scan_circular_gap_deg)

        # Bounded localization recovery policy
        self.max_localization_recovery_attempts = int(max_localization_recovery_attempts)
        self.localization_recovery_timeout_s = float(localization_recovery_timeout_s)

        # Zero-progress / stall watchdog policy (configurable, documented in module docstring)
        self.stall_timeout_s = float(stall_timeout_s)
        self.stall_min_progress_m = float(stall_min_progress_m)
        self.stall_min_turn_deg = float(stall_min_turn_deg)

        # Bounded consecutive movement-command ACK timeout fault policy (P0)
        self.max_consecutive_ack_timeouts = max(1, int(max_consecutive_ack_timeouts))

        # Bounded persistent obstacle block fault timeout
        self.max_obstacle_block_duration_s = float(max_obstacle_block_duration_s)

        # Navigation state machine
        self.obstacle_state: str = "IDLE"  # "IDLE", "STOPPED", "REVERSING", "AVOIDING"
        self.state_timer: float = 0.0
        self.avoid_cmd: str = "TURN_LEFT"
        self.command_in_progress: str = "IDLE"

        # Retained attribute for compatibility; heading-blind launch is permanently disabled.
        self.is_initial_forward: bool = False
        self.initial_forward_accum: float = 0.0
        self.initial_forward_timeout: float = 0.0

        # Arrival state
        self.arrival_reached: bool = False
        self.frozen_target_x: Optional[float] = None
        self.frozen_target_y: Optional[float] = None

        # Localization recovery & mission abort state
        self.loc_recovery_attempts: int = 0
        self.loc_recovery_start_time: Optional[float] = None
        self.loc_recovery_last_reason: str = ""
        self.mission_aborted: bool = False
        self.mission_abort_action: Optional[str] = None
        self.abort_reason: str = ""

        # Obstacle persistent-block timer, temporary bypass waypoint & ultrasonic recovery state
        self.obstacle_block_start_time: Optional[float] = None
        self.ultrasonic_blocked_latch: bool = False
        self.ultrasonic_close_settle_until: Optional[float] = None
        self.ultrasonic_reversing_active: bool = False
        self.lidar_reversing_active: bool = False
        self.non_reverse_step_streak: int = 0
        self.reverse_escape_start_pose: Optional[Tuple[float, float]] = None
        self.reverse_escape_start_theta: Optional[float] = None
        self.last_reverse_escape_disp_m: float = 0.0
        self.reverse_hw_blocked_until: float = 0.0
        self.avoid_commit_cmd: Optional[str] = None
        self.avoid_commit_until: float = 0.0
        self.virtual_obstacles: List[VirtualUltrasonicObstacle] = []
        self.total_trap_pause_since: Optional[float] = None
        self.temporary_bypass_waypoint: Optional[TemporaryAlternativeWaypoint] = None
        # M-Line / Parallel Lane-Shift Corridor state
        self.mline_start_x: float = 0.0
        self.mline_start_y: float = 0.0
        self.mline_target_x: Optional[float] = None
        self.mline_target_y: Optional[float] = None
        self.mline_initialized: bool = False
        self.active_bypass_lane_offset_m: Optional[float] = None
        self.bypass_clear_s_m: float = 0.0
        # Dead-end pocket trap-breaker state (prevents ORD_0173 repeated same-side pocket loops)
        self.deadend_trap_side: Optional[str] = None
        self.deadend_trap_count: int = 0
        self.deadend_trap_best_s_m: float = -1e9
        self.banned_avoid_side: Optional[str] = None
        self.banned_avoid_until: float = 0.0
        self.deadend_reverse_target_m: float = 0.30

        # Global LiDAR + Ultrasonic Occupancy-Grid A* Path Planner state
        self.enable_global_path_planner: bool = bool(enable_global_path_planner)
        self.initial_plan_min_scans: int = max(1, int(initial_plan_min_scans))
        self.initial_plan_timeout_s: float = max(0.3, float(initial_plan_timeout_s))
        self.global_lookahead_m: float = max(0.25, float(global_lookahead_m))
        self.global_replan_interval_s: float = max(0.3, float(global_replan_interval_s))
        self.global_off_path_replan_m: float = max(0.10, float(global_off_path_replan_m))
        self._grid_planner: Optional[GridPathPlanner] = (
            GridPathPlanner() if self.enable_global_path_planner else None
        )
        self.initial_plan_ready: bool = not self.enable_global_path_planner
        self.initial_plan_start_time: Optional[float] = None
        self.global_replan_requested: bool = False
        self.last_grid_scan_seq: Optional[int] = None
        # Heading-rate PD lead damping state (prevents rotational-inertia overturns)
        self._last_steer_theta_deg: Optional[float] = None
        self._last_steer_scan_seq: Optional[int] = None
        self._heading_rate_deg_per_step: float = 0.0
        # 3-Phase L-Shaped (X -> Corner Turn -> Y) Navigation State
        # ("SINGLE_LEG" for standard straight/direct waypoints; "LEG_X" -> "CORNER_TURN" -> "LEG_Y" for turn waypoints)
        self.active_leg_phase: str = "SINGLE_LEG"
        self._leg_plan: Optional[Dict[str, Any]] = None

        # Stall watchdog state (net displacement/rotation from window start)
        self.stall_window_start: Optional[float] = None
        self.stall_ref_x: float = 0.0
        self.stall_ref_y: float = 0.0
        self.stall_ref_theta: float = 0.0
        self.stall_last_net_disp_m: float = 0.0
        self.stall_last_net_turn_deg: float = 0.0
        self.stall_elapsed_s: float = 0.0
        self.stall_active_cmd: Optional[str] = None
        self.stall_fault_triggered: bool = False
        self.localization_unavailable_triggered: bool = False
        self.fault_category: Optional[str] = None
        self.stall_odometry_updates: int = 0
        self.stall_ack_timeouts: int = 0
        self.stall_match_attempts: int = 0
        self.stall_valid_matches: int = 0
        self.stall_invalid_matches: int = 0

        # Latest ACK & diagnostic state
        self.last_cmd_ack: Optional[str] = None
        self.last_cmd_ack_valid: bool = False
        self.consecutive_ack_timeouts: int = 0
        self.comm_fault_triggered: bool = False
        self.last_diagnostics: Dict[str, Any] = {}

    def reset_target(
        self,
        target_x: float,
        target_y: float,
        now: Optional[float] = None,
        waypoint: Optional[Dict[str, Any]] = None,
    ) -> None:
        """Resets navigation state machine cleanly for a newly assigned waypoint/order."""
        if now is None:
            now = time.time()
        # Heading-blind initial forward launch is disabled (Phase 4)
        self.is_initial_forward = False
        self.initial_forward_accum = 0.0
        self.initial_forward_timeout = 0.0

        self.obstacle_state = "IDLE"
        self.state_timer = 0.0
        self.command_in_progress = "IDLE"
        self.arrival_reached = False
        self.frozen_target_x = None
        self.frozen_target_y = None

        self.loc_recovery_attempts = 0
        self.loc_recovery_start_time = None
        self.loc_recovery_last_reason = ""
        self.mission_aborted = False
        self.mission_abort_action = None
        self.abort_reason = ""

        self.obstacle_block_start_time = None
        self.ultrasonic_blocked_latch = False
        self.ultrasonic_close_settle_until = None
        self.ultrasonic_reversing_active = False
        self.lidar_reversing_active = False
        self.non_reverse_step_streak = 0
        self.reverse_escape_start_pose = None
        self.reverse_escape_start_theta = None
        self.last_reverse_escape_disp_m = 0.0
        self.reverse_hw_blocked_until = 0.0
        self.avoid_commit_cmd = None
        self.avoid_commit_until = 0.0
        self.deadend_trap_side = None
        self.deadend_trap_count = 0
        self.deadend_trap_best_s_m = -1e9
        self.banned_avoid_side = None
        self.banned_avoid_until = 0.0
        self.deadend_reverse_target_m = 0.30
        self.initial_plan_ready = not self.enable_global_path_planner
        self.initial_plan_start_time = None
        self.global_replan_requested = False
        self.last_grid_scan_seq = None
        self._last_steer_theta_deg = None
        self._last_steer_scan_seq = None
        self._heading_rate_deg_per_step = 0.0
        self.virtual_obstacles = []
        self.total_trap_pause_since = None
        self.consecutive_drift_turn_steps = 0
        self.temporary_bypass_waypoint = None
        start_pose = self.tracker.get_pose()
        sx = float(start_pose.get("x", 0.0))
        sy = float(start_pose.get("y", 0.0))
        sth = float(start_pose.get("theta", 0.0))

        # Configure 3-phase L-shaped navigation (X straight -> Corner Turn -> Y straight):
        # 1. Explicit turn_direction (LEFT/RIGHT): if turn_angle is None or <= 1 deg (e.g. ORD_0230
        #    where backend sends `"turn_angle": null`), default to |target_theta| (if 15..180) else 90.0 deg!
        # 2. Implicit L-shape fallback: if waypoint has non-zero X and Y (`|dx| > 0.25m` & `|dy| > 0.25m`)
        #    without explicit turn_direction (and not explicitly DIRECT/NONE), auto-route X -> 90 deg -> Y
        #    instead of cutting diagonally across aisles!
        self.active_leg_phase = "SINGLE_LEG"
        self._leg_plan = None
        eff_init_tx = float(target_x)
        eff_init_ty = float(target_y)
        if isinstance(waypoint, dict):
            raw_td = waypoint.get("turn_direction")
            td_norm = str(raw_td).strip().upper() if isinstance(raw_td, str) else ""
            if td_norm in ("L", "TURN_LEFT", "LEFT_SIDE"):
                td_norm = "LEFT"
            elif td_norm in ("R", "TURN_RIGHT", "RIGHT_SIDE"):
                td_norm = "RIGHT"
            raw_seq = waypoint.get("turn_sequence_position")
            turn_seq = str(raw_seq).strip().upper() if isinstance(raw_seq, str) and raw_seq.strip() else "AFTER_X_BEFORE_Y"
            raw_ta = waypoint.get("turn_angle")
            turn_angle_deg = float(raw_ta) if isinstance(raw_ta, (int, float)) and not isinstance(raw_ta, bool) else 0.0
            raw_tth = waypoint.get("target_theta", waypoint.get("orientation_theta", 0.0))
            wp_theta_deg = float(raw_tth) if isinstance(raw_tth, (int, float)) and not isinstance(raw_tth, bool) else 0.0
            if td_norm in ("LEFT", "RIGHT") and turn_angle_deg <= 1.0:
                turn_angle_deg = abs(wp_theta_deg) if (15.0 <= abs(wp_theta_deg) <= 180.0) else 90.0
            elif (
                td_norm == ""
                and turn_seq not in ("NONE", "DIRECT")
                and abs(float(target_x) - sx) > self.reach_tolerance
                and abs(float(target_y) - sy) > self.reach_tolerance
            ):
                td_norm = "LEFT" if (float(target_y) - sy) > 0.0 else "RIGHT"
                turn_angle_deg = 90.0
            if td_norm in ("LEFT", "RIGHT") and turn_angle_deg > 1.0:
                raw_fwd = waypoint.get("forward_distance_m")
                raw_lat = waypoint.get("lateral_distance_m")
                x_dist = (
                    float(raw_fwd)
                    if (isinstance(raw_fwd, (int, float)) and not isinstance(raw_fwd, bool) and float(raw_fwd) >= 0.0)
                    else abs(float(target_x) - sx)
                )
                y_dist = (
                    float(raw_lat)
                    if (isinstance(raw_lat, (int, float)) and not isinstance(raw_lat, bool) and float(raw_lat) >= 0.0)
                    else abs(float(target_y) - sy)
                )
                turn_sign = -1.0 if td_norm == "RIGHT" else 1.0
                x_heading_deg = sth
                rad_x = math.radians(x_heading_deg)
                u_x = (math.cos(rad_x), math.sin(rad_x))
                y_heading_deg = _angle_diff_deg(x_heading_deg + turn_sign * turn_angle_deg, 0.0)
                rad_y = math.radians(y_heading_deg)
                u_y = (math.cos(rad_y), math.sin(rad_y))
                leg1_x = sx + x_dist * u_x[0]
                leg1_y = sy + x_dist * u_x[1]
                self._leg_plan = {
                    "turn_direction": td_norm,
                    "turn_angle_deg": turn_angle_deg,
                    "turn_sequence_position": turn_seq,
                    "x_dist_m": x_dist,
                    "y_dist_m": y_dist,
                    "x_heading_deg": x_heading_deg,
                    "y_heading_deg": y_heading_deg,
                    "u_x": u_x,
                    "u_y": u_y,
                    "leg1_x": leg1_x,
                    "leg1_y": leg1_y,
                    "corner_start_x": leg1_x,
                    "corner_start_y": leg1_y,
                    "leg2_x": None,
                    "leg2_y": None,
                    "original_mqtt_x": float(target_x),
                    "original_mqtt_y": float(target_y),
                }
                if turn_seq == "BEFORE_X" or x_dist <= self.reach_tolerance:
                    self.active_leg_phase = "CORNER_TURN"
                    self._leg_plan["corner_start_x"] = sx
                    self._leg_plan["corner_start_y"] = sy
                    self._leg_plan["leg1_x"] = sx
                    self._leg_plan["leg1_y"] = sy
                    if turn_seq == "BEFORE_X" and y_dist <= 1e-6 and x_dist > 1e-6:
                        self._leg_plan["y_dist_m"] = x_dist
                    eff_init_tx = sx + self._leg_plan["y_dist_m"] * u_y[0]
                    eff_init_ty = sy + self._leg_plan["y_dist_m"] * u_y[1]
                else:
                    self.active_leg_phase = "LEG_X"
                    eff_init_tx = leg1_x
                    eff_init_ty = leg1_y

        if self._grid_planner is not None:
            self._grid_planner.reset_for_order(sx, sy, eff_init_tx, eff_init_ty)
        self.mline_start_x = sx
        self.mline_start_y = sy
        self.mline_target_x = eff_init_tx
        self.mline_target_y = eff_init_ty
        self.mline_initialized = True
        self.active_bypass_lane_offset_m = None
        self.bypass_clear_s_m = 0.0
        self._reset_stall_watchdog()
        self.stall_fault_triggered = False
        self.localization_unavailable_triggered = False
        self.fault_category = None
        self.last_cmd_ack = None
        self.last_cmd_ack_valid = False
        self.consecutive_ack_timeouts = 0
        self.comm_fault_triggered = False

    def is_on_final_leg(self) -> bool:
        """True only when completing the final destination leg (never during LEG_X or CORNER_TURN)."""
        return self.active_leg_phase in ("SINGLE_LEG", "LEG_Y")

    def get_active_leg_target(self, default_x: float, default_y: float) -> Tuple[float, float]:
        """Returns the active leg's (target_x, target_y) for 3-phase X -> Turn -> Y navigation."""
        if self._leg_plan is None or self.active_leg_phase == "SINGLE_LEG":
            return float(default_x), float(default_y)
        if self.active_leg_phase in ("LEG_X", "CORNER_TURN"):
            return float(self._leg_plan["leg1_x"]), float(self._leg_plan["leg1_y"])
        if (
            self.active_leg_phase == "LEG_Y"
            and self._leg_plan.get("leg2_x") is not None
            and self._leg_plan.get("leg2_y") is not None
        ):
            return float(self._leg_plan["leg2_x"]), float(self._leg_plan["leg2_y"])
        return float(default_x), float(default_y)

    def _transition_leg_x_to_corner_turn(self, cart_pose: Dict[str, float]) -> None:
        """Transitions cleanly from completed X-axis leg into the corner turn phase."""
        if self._leg_plan is None:
            return
        self.active_leg_phase = "CORNER_TURN"
        self._leg_plan["corner_start_x"] = float(cart_pose["x"])
        self._leg_plan["corner_start_y"] = float(cart_pose["y"])
        self.obstacle_state = "IDLE"
        self.active_bypass_lane_offset_m = None
        self.temporary_bypass_waypoint = None
        self.bypass_clear_s_m = 0.0
        self.avoid_commit_cmd = None
        self.avoid_commit_until = 0.0
        self.reverse_escape_start_pose = None
        self.reverse_escape_start_theta = None
        self.last_reverse_escape_disp_m = 0.0
        self.lidar_reversing_active = False
        self.deadend_trap_side = None
        self.deadend_trap_count = 0
        self.banned_avoid_side = None
        self.banned_avoid_until = 0.0
        self.consecutive_drift_turn_steps = 0
        self._last_steer_theta_deg = float(cart_pose["theta"])
        self._heading_rate_deg_per_step = 0.0
        self._reset_stall_watchdog()
        logger.info(
            f"[MultiLeg] LEG_X reached corner at ({cart_pose['x']:.2f}, {cart_pose['y']:.2f}, {cart_pose['theta']:.1f}°); "
            f"starting CORNER_TURN {self._leg_plan['turn_direction']} {self._leg_plan['turn_angle_deg']:.1f}° "
            f"-> target heading {self._leg_plan['y_heading_deg']:.1f}°"
        )

    def _transition_corner_turn_to_leg_y(
        self,
        cart_pose: Dict[str, float],
        now: float,
        *,
        scan: Optional[List[Tuple[int, float, float]]] = None,
        scan_sequence: Optional[int] = None,
        scan_timestamp_monotonic: Optional[float] = None,
    ) -> Tuple[float, float, float]:
        """
        Transitions from completed CORNER_TURN into LEG_Y (straight along Y-axis).
        Measures total Y distance from the corner line (including the ~0.45m curved turn arc)
        and anchors the Y-axis M-Line at the post-turn pose so obstacle avoidance and return-to-path
        work identically to the X-axis leg!
        """
        px = float(cart_pose["x"])
        py = float(cart_pose["y"])
        u_y = self._leg_plan["u_y"]
        y_dist = float(self._leg_plan["y_dist_m"])
        turn_angle = float(self._leg_plan["turn_angle_deg"])
        if abs(turn_angle - 90.0) < 1.0:
            ref_x = float(self._leg_plan["leg1_x"])
            ref_y = float(self._leg_plan["leg1_y"])
        else:
            ref_x = float(self._leg_plan["corner_start_x"])
            ref_y = float(self._leg_plan["corner_start_y"])
        y_traveled_in_turn = (px - ref_x) * u_y[0] + (py - ref_y) * u_y[1]
        y_remaining = max(0.0, y_dist - max(0.0, y_traveled_in_turn))
        leg2_x = px + y_remaining * u_y[0]
        leg2_y = py + y_remaining * u_y[1]

        self._leg_plan["leg2_x"] = leg2_x
        self._leg_plan["leg2_y"] = leg2_y
        self.active_leg_phase = "LEG_Y"

        self.mline_start_x = px
        self.mline_start_y = py
        self.mline_target_x = leg2_x
        self.mline_target_y = leg2_y
        self.mline_initialized = True

        self.obstacle_state = "IDLE"
        self.active_bypass_lane_offset_m = None
        self.temporary_bypass_waypoint = None
        self.bypass_clear_s_m = 0.0
        self.avoid_commit_cmd = None
        self.avoid_commit_until = 0.0
        self.reverse_escape_start_pose = None
        self.reverse_escape_start_theta = None
        self.last_reverse_escape_disp_m = 0.0
        self.lidar_reversing_active = False
        self.deadend_trap_side = None
        self.deadend_trap_count = 0
        self.deadend_trap_best_s_m = -1e9
        self.banned_avoid_side = None
        self.banned_avoid_until = 0.0
        self.consecutive_drift_turn_steps = 0
        # Preserve measured angular momentum (`_heading_rate_deg_per_step`) across the
        # CORNER_TURN -> LEG_Y handoff so LEG_Y does not command extra same-side turns while
        # motor inertia is still carrying the cart into ±90 deg (fixes ORD_0232/ORD_0233 -127 deg overturn!).
        self._last_steer_theta_deg = float(cart_pose["theta"])
        # Clear stale corner-wall virtual ultrasonic memory collected while swinging past the
        # X-aisle front wall; live ultrasonic sensors stay 100% active on every LEG_Y cycle.
        self.virtual_obstacles = []
        self._leg_plan["leg_y_settle_until"] = now + 0.65
        self._leg_plan["corner_turn_cmd"] = (
            "TURN_RIGHT" if self._leg_plan["turn_direction"] == "RIGHT" else "TURN_LEFT"
        )
        self.command_in_progress = "MOVE_FORWARD"
        self._reset_stall_watchdog()

        if self._grid_planner is not None:
            self._grid_planner.reset_for_order(px, py, leg2_x, leg2_y)
            now_grid_t = scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now
            if scan is not None and len(scan) > 0:
                snap_y = self._build_aligned_snapshot(
                    scan,
                    scan_sequence=scan_sequence,
                    now_monotonic=scan_timestamp_monotonic,
                )
                self._grid_planner.update_from_lidar(
                    snap_y,
                    cart_pose,
                    filter_self_return_pins=self.filter_self_return_pins,
                )
            self._grid_planner.plan_path(
                px,
                py,
                leg2_x,
                leg2_y,
                now_time=now_grid_t,
                reach_tolerance_m=self.reach_tolerance,
            )
            self.initial_plan_ready = True
            self.global_replan_requested = False

        logger.info(
            f"[MultiLeg] CORNER_TURN complete at ({px:.2f}, {py:.2f}, {cart_pose['theta']:.1f}°); "
            f"traveled_in_turn={y_traveled_in_turn:.2f}m, y_remaining={y_remaining:.2f}m -> "
            f"starting LEG_Y target=({leg2_x:.2f}, {leg2_y:.2f})"
        )
        return leg2_x, leg2_y, y_remaining

    def _reset_stall_window_counters(self) -> None:
        self.stall_odometry_updates = 0
        self.stall_ack_timeouts = 0
        self.stall_match_attempts = 0
        self.stall_valid_matches = 0
        self.stall_invalid_matches = 0

    def _reset_stall_watchdog(self) -> None:
        self.stall_window_start = None
        self.stall_active_cmd = None
        self.stall_last_net_disp_m = 0.0
        self.stall_last_net_turn_deg = 0.0
        self.stall_elapsed_s = 0.0
        self._reset_stall_window_counters()

    def _update_stall_watchdog(
        self,
        cmd: str,
        now: float,
        cart_pose: Dict[str, float],
        *,
        is_new_scan: bool,
    ) -> Tuple[bool, str]:
        """
        Tracks net displacement/rotation while movement is commanded.
        Immune to duplicate scans and stationary oscillation noise because progress
        is measured as net Euclidean displacement / net heading delta from the
        window start pose and only advances on verified pose changes from new scans.
        """
        if cmd not in MOVEMENT_COMMANDS:
            self._reset_stall_watchdog()
            return False, "IDLE"

        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        cth = float(cart_pose["theta"])

        if self.stall_window_start is None or self.stall_active_cmd != cmd:
            self.stall_window_start = now
            self.stall_active_cmd = cmd
            self.stall_ref_x = cx
            self.stall_ref_y = cy
            self.stall_ref_theta = cth
            self.stall_last_net_disp_m = 0.0
            self.stall_last_net_turn_deg = 0.0
            self.stall_elapsed_s = 0.0
            self._reset_stall_window_counters()
            return False, "ARMED"

        net_disp = math.hypot(cx - self.stall_ref_x, cy - self.stall_ref_y)
        net_turn = abs(_angle_diff_deg(cth, self.stall_ref_theta))
        self.stall_last_net_disp_m = net_disp
        self.stall_last_net_turn_deg = net_turn
        self.stall_elapsed_s = max(0.0, now - self.stall_window_start)

        is_turn_cmd = cmd in ("TURN_LEFT", "TURN_RIGHT")
        progressed = (
            (net_turn >= self.stall_min_turn_deg)
            if is_turn_cmd
            else (net_disp >= self.stall_min_progress_m)
        )

        if is_new_scan and progressed:
            # Verified progress achieved — slide watchdog anchor forward
            self.stall_window_start = now
            self.stall_ref_x = cx
            self.stall_ref_y = cy
            self.stall_ref_theta = cth
            self.stall_elapsed_s = 0.0
            self._reset_stall_window_counters()
            return False, "PROGRESSING"

        if self.stall_elapsed_s >= self.stall_timeout_s:
            # Fail-closed STOP deadline preserved unchanged (`stall_timeout_s`, default 3.5s).
            # Classify honestly among Arduino communication failure, localization unavailability,
            # and confirmed mechanical stall based on observed window evidence (P3).
            self.mission_aborted = True
            self.command_in_progress = "STOP"

            if self.stall_odometry_updates > 0 and self.stall_valid_matches == 0 and self.stall_ack_timeouts > 0:
                self.comm_fault_triggered = True
                self.mission_abort_action = "ARDUINO_COMM_FAULT"
                self.fault_category = "ARDUINO_COMM_FAULT"
                msg = (
                    f"Arduino communication fault watchdog triggered after {self.stall_elapsed_s:.2f}s "
                    f"commanding {cmd}: {self.stall_ack_timeouts} ACK timeout(s) prevented verified pose "
                    f"tracking (valid_matches=0, odometry_updates={self.stall_odometry_updates}, "
                    f"net_disp={net_disp:.3f}m, net_turn={net_turn:.1f}deg)."
                )
            elif self.stall_odometry_updates > 0 and self.stall_valid_matches == 0:
                self.localization_unavailable_triggered = True
                self.mission_abort_action = "LOCALIZATION_UNAVAILABLE_FAULT"
                self.fault_category = "LOCALIZATION_UNAVAILABLE_FAULT"
                msg = (
                    f"Localization unavailable watchdog triggered after {self.stall_elapsed_s:.2f}s "
                    f"commanding {cmd}: 0 valid LiDAR scan matches "
                    f"(odometry_updates={self.stall_odometry_updates}, "
                    f"match_attempts={self.stall_match_attempts}, "
                    f"invalid_matches={self.stall_invalid_matches}, "
                    f"ack_timeouts={self.stall_ack_timeouts}); halted fail-closed without claiming "
                    f"confirmed mechanical stall."
                )
            else:
                self.stall_fault_triggered = True
                self.mission_abort_action = "STALL_FAULT"
                self.fault_category = "CONFIRMED_MECHANICAL_STALL"
                verified_part = (
                    f"valid_matches={self.stall_valid_matches}, "
                    if self.stall_odometry_updates > 0
                    else ""
                )
                msg = (
                    f"Zero-progress stall watchdog triggered after {self.stall_elapsed_s:.2f}s "
                    f"commanding {cmd} ({verified_part}net_disp={net_disp:.3f}m < "
                    f"{self.stall_min_progress_m:.3f}m, net_turn={net_turn:.1f}deg < "
                    f"{self.stall_min_turn_deg:.1f}deg)."
                )

            self.abort_reason = msg
            return True, msg

        return False, f"MONITORING({self.stall_elapsed_s:.1f}s/{self.stall_timeout_s:.1f}s)"

    def _begin_or_update_reverse_escape(self, cart_pose: Dict[str, float]) -> float:
        """
        Anchors `reverse_escape_start_pose` on first reverse step and returns net Euclidean
        reverse displacement (m). If forward momentum coasts the cart forward on the initial
        reverse ticks before actual rearward motion begins, re-anchors the start pose at the
        furthest forward coast point so rearward clearance is measured accurately. Shared across
        ALL reverse paths (Zone 3 ultrasonic, Step 9 LiDAR close block, Step 10 hysteresis,
        Step 11 blocked forward/turn) so chained reverses can NEVER bypass the maximum reverse cap.
        """
        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        cth = float(cart_pose.get("theta", 0.0))
        if self.reverse_escape_start_pose is None:
            self.reverse_escape_start_pose = (cx, cy)
            self.reverse_escape_start_theta = cth
            self.last_reverse_escape_disp_m = 0.0
        else:
            dx = cx - self.reverse_escape_start_pose[0]
            dy = cy - self.reverse_escape_start_pose[1]
            rad = math.radians(cth)
            fwd_proj = dx * math.cos(rad) + dy * math.sin(rad)
            if fwd_proj > 0.02 and self.last_reverse_escape_disp_m < 0.06:
                self.reverse_escape_start_pose = (cx, cy)
                self.reverse_escape_start_theta = cth
                self.last_reverse_escape_disp_m = 0.0
            else:
                self.last_reverse_escape_disp_m = math.hypot(dx, dy)
        return self.last_reverse_escape_disp_m

    def _effective_max_reverse_m(self, *, emergency_moving_obs: bool = False) -> float:
        """
        Returns the active reverse escape limit (m):
        - Bare/legacy mode (`enable_corridor_bypass=False`): `ultrasonic_max_reverse_m` (0.50 m).
        - Corridor runtime mode (`enable_corridor_bypass=True`):
          * Normal obstacle escape: `normal_reverse_max_m` (1.00 m; average 50-100 cm).
          * Emergency / approaching obstacle (<= 20 cm): `hard_max_reverse_m` (2.00 m absolute cap).
        """
        if not self.enable_corridor_bypass:
            return self.ultrasonic_max_reverse_m
        return self.hard_max_reverse_m if emergency_moving_obs else self.normal_reverse_max_m

    def _is_reverse_hw_blocked(self, now_time: float) -> bool:
        """True while cooling down after Arduino rejected MOVE_BACKWARD with ERROR:REAR_OBSTACLE_TOO_CLOSE."""
        return bool(self.reverse_hw_blocked_until > 0.0 and now_time < self.reverse_hw_blocked_until)

    def _register_reverse_trap(
        self,
        e_lat: float,
        s_cur: float,
        now_time: float,
        cart_pose: Optional[Dict[str, float]] = None,
    ) -> None:
        """
        Detects repeated dead-end pocket traps on the same side of the M-Line (ORD_0173 / ORD_0181):
        when the cart gets forced to reverse twice on the same side without advancing >= 0.40m
        along the M-Line, expands reverse clearance to 0.70m, drops the trapped bypass lane,
        stamps the blocked pocket into the A* occupancy grid, and bans turning back into that
        dead-end side for 5.0s so A* immediately routes around the opposite open side.
        """
        if (
            self._grid_planner is not None
            and cart_pose is not None
            and self.deadend_trap_count >= 2
            and s_cur < (self._grid_planner.mline_len_m - 0.45)
        ):
            rad_t = math.radians(float(cart_pose.get("theta", 0.0)))
            bx = float(cart_pose["x"]) + 0.45 * math.cos(rad_t)
            by = float(cart_pose["y"]) + 0.45 * math.sin(rad_t)
            self._grid_planner.add_ultrasonic_obstacles([(bx, by)], now_time)
            self.global_replan_requested = True
        if not self.enable_corridor_bypass:
            return
        if s_cur > self.deadend_trap_best_s_m + 0.40:
            self.deadend_trap_count = 0
            self.deadend_trap_side = None
            self.deadend_trap_best_s_m = s_cur

        side: Optional[str] = None
        if e_lat < -0.15:
            side = "RIGHT"
        elif e_lat > 0.15:
            side = "LEFT"
        elif self.active_bypass_lane_offset_m is not None:
            side = "RIGHT" if self.active_bypass_lane_offset_m < 0.0 else "LEFT"

        if side is None:
            self.deadend_reverse_target_m = 0.20
            return

        if side == self.deadend_trap_side:
            self.deadend_trap_count += 1
        else:
            self.deadend_trap_side = side
            self.deadend_trap_count = 1
            self.deadend_trap_best_s_m = max(self.deadend_trap_best_s_m, s_cur)

        if self.deadend_trap_count >= 2:
            max_norm = self._effective_max_reverse_m(emergency_moving_obs=False)
            trap_target_m = 0.40 if self.enable_global_path_planner else 0.65
            self.deadend_reverse_target_m = min(trap_target_m, max_norm)
            self.banned_avoid_side = side
            self.banned_avoid_until = now_time + 5.0
            self.active_bypass_lane_offset_m = None
            self.temporary_bypass_waypoint = None
            self.bypass_clear_s_m = 0.0
            self.avoid_commit_cmd = None
            self.avoid_commit_until = 0.0
        else:
            self.deadend_reverse_target_m = 0.20

    def _pick_last_resort_safe_turn(
        self,
        ev_left: Optional[EvaluatedCandidate],
        ev_right: Optional[EvaluatedCandidate],
        *,
        psi_rel_deg: float,
        e_lat: float,
        s_cur: float,
        mline_len_m: float,
        now_monotonic: Optional[float],
        preferred_astar_cmd: Optional[str] = None,
    ) -> Optional[EvaluatedCandidate]:
        """
        Necessary-only reverse guard (ORD_0239 / ORD_0244):
        When soft corridor heuristics filter out `best_alt` (e.g. `cur_rel >= 34 deg`
        or `|e_lat| >= 0.35m`), check whether a physically `SAFE_CLEAR` curved turn
        exists BEFORE ever falling back to `MOVE_BACKWARD`.

        - Inward turns (reducing `|psi_rel_deg|` or steering back toward `e_lat = 0`)
          are always preferred when physically safe and not diving into a banned side.
        - A*-backed turns (matching Global A*'s verified obstacle-free carrot direction)
          are allowed up to `|psi_rel_deg| < 75 deg` and `|e_lat| <= 0.85m` while
          `s_cur < mline_len_m - 0.15m`, so the cart can cleanly round wide obstacles
          without looping in reverse (fixes ORD_0244!).
        - Blind reactive outward turns (not backed by Global A*) remain strictly capped
          at `|psi_rel_deg| < 42 deg` and `|e_lat| <= 0.35m` (preserving ORD_0241 wall protection).
        """
        banned_active = bool(
            self.banned_avoid_side is not None
            and now_monotonic is not None
            and now_monotonic < self.banned_avoid_until
        )
        scored: List[Tuple[int, float, EvaluatedCandidate]] = []
        for cand in (ev_left, ev_right):
            if cand is None or not self._is_candidate_eligible(cand):
                continue
            is_left = cand.path_type == CandidatePathType.CURVING_LEFT
            cmd_c = "TURN_LEFT" if is_left else "TURN_RIGHT"
            matches_astar = bool(
                self.enable_global_path_planner
                and preferred_astar_cmd is not None
                and cmd_c == preferred_astar_cmd
            )
            is_inward = bool(
                (is_left and (psi_rel_deg < -5.0 or (e_lat < -0.10 and psi_rel_deg < 15.0)))
                or ((not is_left) and (psi_rel_deg > 5.0 or (e_lat > 0.10 and psi_rel_deg > -15.0)))
            )
            into_banned = bool(
                banned_active
                and (
                    (self.banned_avoid_side == "LEFT" and is_left and (not is_inward or e_lat >= -0.05))
                    or (self.banned_avoid_side == "RIGHT" and (not is_left) and (not is_inward or e_lat <= 0.05))
                )
            )
            if into_banned:
                continue
            if not is_inward:
                if matches_astar:
                    if s_cur >= (mline_len_m - 0.15):
                        continue
                    if abs(psi_rel_deg) >= 75.0:
                        continue
                    if abs(e_lat) > 0.85:
                        continue
                else:
                    if s_cur >= (mline_len_m - 0.35):
                        continue
                    max_outward_deg = (
                        42.0
                        if self.enable_global_path_planner
                        else max(30.0, self.corridor_max_heading_deg - 2.0)
                    )
                    if abs(psi_rel_deg) >= max_outward_deg:
                        continue
                    if abs(e_lat) > 0.35:
                        continue
            priority = 2 if matches_astar else (1 if is_inward else 0)
            vr = cand.validation_result
            clearance = float(vr.minimum_clearance) if (vr is not None and vr.minimum_clearance is not None) else 9.99
            scored.append((priority, clearance, cand))
        if not scored:
            return None
        scored.sort(key=lambda item: (item[0], item[1]), reverse=True)
        return scored[0][2]

    def _channel_avoid_threshold_cm(self, ch: str) -> float:
        """
        Returns per-channel Zone 2 avoidance distance threshold (cm):
        - Inner center-front channels (`F`, `L`): `self.ultrasonic_avoid_dist_cm`
        - Outer corner channels (`B`, `R`): `self.ultrasonic_corner_avoid_dist_cm`
        """
        if ch in ("B", "R"):
            return self.ultrasonic_corner_avoid_dist_cm
        return self.ultrasonic_avoid_dist_cm

    def _record_ultrasonic_virtual_obstacles(
        self,
        us_data: Optional[Dict[str, Any]],
        us_info: Dict[str, Any],
        cart_pose: Dict[str, float],
        now_time: float,
    ) -> None:
        """
        Synthesizes short-term world-frame virtual obstacle points whenever any valid
        front ultrasonic sensor (`F`, `B`, `L`, `R`) measures an obstacle within its
        channel-specific avoidance threshold (`ultrasonic_avoid_dist_cm` for `F`/`L`,
        `ultrasonic_corner_avoid_dist_cm` for outer corners `B`/`R`).
        """
        # Prune expired entries first
        self.virtual_obstacles = [
            vo for vo in self.virtual_obstacles if vo.expires_at > now_time
        ]
        if not self.enable_ultrasonic_avoidance:
            return
        if not isinstance(us_data, dict) or not us_info.get("is_fresh") or not us_info.get("sensors_healthy"):
            return

        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        rad = math.radians(float(cart_pose["theta"]))
        cos_th = math.cos(rad)
        sin_th = math.sin(rad)

        ch_status = us_info.get("channel_status", {})
        for ch, (sx, sy, beam_deg) in FRONT_ULTRASONIC_SENSOR_MOUNTS.items():
            if ch_status.get(ch) != "VALID":
                continue
            raw_cm = us_data.get(ch)
            if not isinstance(raw_cm, (int, float)) or isinstance(raw_cm, bool) or not math.isfinite(raw_cm):
                continue
            d_cm = float(raw_cm)
            if d_cm > self._channel_avoid_threshold_cm(ch):
                continue
            # Prevent HC-SR04 wide-cone (~30 deg) rotational smearing during an active curve:
            # while actively curving right (`TURN_RIGHT`), trailing left sensors (`F`,`B`) still
            # catch the wide-beam edge of the already-recorded left obstacle and would otherwise
            # project its range onto the new rotated bore axis across the right turn path
            # (unless <= 20cm proximity guard, where Zone 3 stops immediately anyway).
            if d_cm > self.ultrasonic_stop_dist_cm:
                curving_right_active = bool(
                    self.command_in_progress == "TURN_RIGHT"
                    or (
                        self.temporary_bypass_waypoint is not None
                        and self.temporary_bypass_waypoint.path_type == CandidatePathType.CURVING_RIGHT
                    )
                )
                curving_left_active = bool(
                    self.command_in_progress == "TURN_LEFT"
                    or (
                        self.temporary_bypass_waypoint is not None
                        and self.temporary_bypass_waypoint.path_type == CandidatePathType.CURVING_LEFT
                    )
                )
                if curving_right_active and ch in ("F", "B"):
                    continue
                if curving_left_active and ch in ("L", "R"):
                    continue

            # Keep point outside Pose-0 stationary +5cm front margin (+0.360m) once not actively
            # touching bumper so turning/reversing evaluations never self-lock at Pose 0;
            # live <=20cm proximity is enforced directly by Zone 3.
            d_m = max(0.08, d_cm / 100.0)
            is_corner_non_emergency = bool(ch in ("B", "R") and d_cm > self.ultrasonic_stop_dist_cm)
            if d_cm <= self.ultrasonic_stop_dist_cm:
                ttl = max(self.ultrasonic_virtual_obstacle_ttl_s, 10.0)
            elif is_corner_non_emergency:
                # Corner-only grazing hits stay ultra-short-lived so they never trigger big detours
                ttl = min(0.35, self.ultrasonic_virtual_obstacle_ttl_s)
            else:
                ttl = self.ultrasonic_virtual_obstacle_ttl_s
            beam_rad = math.radians(beam_deg)
            lx_c = sx + d_m * math.cos(beam_rad)
            ly_c = sy + d_m * math.sin(beam_rad)
            perp_x = -math.sin(beam_rad)
            perp_y = math.cos(beam_rad)

            lat_offsets = (0.0,) if is_corner_non_emergency else (-0.025, 0.0, +0.025)
            for lat_off in lat_offsets:
                lx = lx_c + lat_off * perp_x
                ly = ly_c + lat_off * perp_y
                wx = cx + (lx * cos_th - ly * sin_th)
                wy = cy + (lx * sin_th + ly * cos_th)

                # Refresh existing nearby virtual obstacle within 0.02 m instead of duplicating
                replaced = False
                for idx, existing in enumerate(self.virtual_obstacles):
                    if math.hypot(existing.wx - wx, existing.wy - wy) <= 0.02:
                        if now_time + ttl > existing.expires_at:
                            self.virtual_obstacles[idx] = VirtualUltrasonicObstacle(
                                wx=round(wx, 4),
                                wy=round(wy, 4),
                                created_at=existing.created_at,
                                expires_at=now_time + ttl,
                                source_channel=ch,
                            )
                        replaced = True
                        break
                if not replaced:
                    self.virtual_obstacles.append(
                        VirtualUltrasonicObstacle(
                            wx=round(wx, 4),
                            wy=round(wy, 4),
                            created_at=now_time,
                            expires_at=now_time + ttl,
                            source_channel=ch,
                        )
                    )

        # Bound memory size deterministically
        if len(self.virtual_obstacles) > 72:
            self.virtual_obstacles = self.virtual_obstacles[-72:]

    def _get_local_virtual_obstacles(
        self,
        cart_pose: Dict[str, float],
        now_time: float,
        *,
        include_corner_channels: bool = True,
    ) -> Tuple[Point2D, ...]:
        """
        Projects unexpired world-frame virtual ultrasonic obstacles into the current
        cart-local rear-axle frame, excluding points inside Pose 0's padded stationary
        footprint so odometry/beam uncertainty never causes a stationary Pose-0 lock.
        """
        if not self.enable_ultrasonic_avoidance or not self.virtual_obstacles:
            return ()
        self.virtual_obstacles = [
            vo for vo in self.virtual_obstacles if vo.expires_at > now_time
        ]
        if not self.virtual_obstacles:
            return ()

        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        rad = math.radians(float(cart_pose["theta"]))
        cos_th = math.cos(rad)
        sin_th = math.sin(rad)

        pad = self.coverage_margin_m + 0.005
        x_min_pad = self._cart_dims.x_rear - pad
        x_max_pad = self._cart_dims.x_front + pad
        y_min_pad = self._cart_dims.y_right - pad
        y_max_pad = self._cart_dims.y_left + pad

        local_pts: List[Point2D] = []
        for vo in self.virtual_obstacles:
            if (not include_corner_channels) and vo.source_channel in ("B", "R"):
                continue
            dx = vo.wx - cx
            dy = vo.wy - cy
            lx = dx * cos_th + dy * sin_th
            ly = -dx * sin_th + dy * cos_th
            if (x_min_pad <= lx <= x_max_pad) and (y_min_pad <= ly <= y_max_pad):
                continue
            local_pts.append(Point2D(lx, ly))
        return tuple(local_pts)

    def _detect_corner_only_us_nudge(
        self,
        us_data: Optional[Dict[str, Any]],
        us_info: Dict[str, Any],
    ) -> Optional[str]:
        """
        Returns `'TURN_RIGHT'` when ONLY left outer corner (`B`) detects a grazing obstacle
        within `ultrasonic_corner_avoid_dist_cm` (above the <=7cm emergency stop threshold)
        while both center-front sensors (`F`, `L`) are clear; `'TURN_LEFT'` when ONLY right
        outer corner (`R`) triggers while `F` and `L` are clear; otherwise `None`.
        """
        if not self.enable_ultrasonic_avoidance or not isinstance(us_data, dict) or not us_info.get("is_fresh"):
            return None
        if not us_info.get("sensors_healthy"):
            return None
        ch_status = us_info.get("channel_status", {})
        # If either front-center channel (`F` or `L`) sees an obstacle, use FULL front avoidance!
        for center_ch in ("F", "L"):
            if (
                ch_status.get(center_ch) == "VALID"
                and isinstance(us_data.get(center_ch), (int, float))
                and float(us_data[center_ch]) <= self.ultrasonic_avoid_dist_cm
            ):
                return None
        b_hit = (
            ch_status.get("B") == "VALID"
            and isinstance(us_data.get("B"), (int, float))
            and self.ultrasonic_stop_dist_cm < float(us_data["B"]) <= self.ultrasonic_corner_avoid_dist_cm
        )
        r_hit = (
            ch_status.get("R") == "VALID"
            and isinstance(us_data.get("R"), (int, float))
            and self.ultrasonic_stop_dist_cm < float(us_data["R"]) <= self.ultrasonic_corner_avoid_dist_cm
        )
        if b_hit and not r_hit:
            return "TURN_RIGHT"
        if r_hit and not b_hit:
            return "TURN_LEFT"
        if b_hit and r_hit:
            b_val = float(us_data["B"])
            r_val = float(us_data["R"])
            if abs(b_val - r_val) >= 2.0:
                return "TURN_RIGHT" if b_val < r_val else "TURN_LEFT"
        return None

    def _ultrasonic_side_preference(
        self,
        us_data: Optional[Dict[str, Any]],
        us_info: Dict[str, Any],
    ) -> Optional[str]:
        """
        Returns `'TURN_RIGHT'` when left front-center ultrasonic (`F`) detects a closer
        obstacle within `ultrasonic_avoid_dist_cm`, `'TURN_LEFT'` when right front-center (`L`)
        is closer, or `None` when symmetric / clear. Outer corners (`B`, `R`) are handled
        separately via gentle corner nudges so they never force full bypass turns.
        """
        if not isinstance(us_data, dict) or not us_info.get("is_fresh"):
            return None
        ch_status = us_info.get("channel_status", {})
        left_vals = [
            float(us_data[ch])
            for ch in ("F",)
            if ch_status.get(ch) == "VALID"
            and isinstance(us_data.get(ch), (int, float))
            and float(us_data[ch]) <= self._channel_avoid_threshold_cm(ch)
        ]
        right_vals = [
            float(us_data[ch])
            for ch in ("L",)
            if ch_status.get(ch) == "VALID"
            and isinstance(us_data.get(ch), (int, float))
            and float(us_data[ch]) <= self._channel_avoid_threshold_cm(ch)
        ]
        min_l = min(left_vals) if left_vals else None
        min_r = min(right_vals) if right_vals else None
        if min_l is not None and min_r is None:
            return "TURN_RIGHT"
        if min_r is not None and min_l is None:
            return "TURN_LEFT"
        if min_l is not None and min_r is not None and abs(min_l - min_r) >= 3.0:
            return "TURN_RIGHT" if min_l < min_r else "TURN_LEFT"
        return None

    def _build_aligned_snapshot(
        self,
        scan: List[Tuple[int, float, float]],
        *,
        scan_sequence: Optional[int],
        now_monotonic: Optional[float],
        virtual_local_points: Tuple[Point2D, ...] = (),
    ) -> LidarScanSnapshot:
        """Builds an offset-aligned immutable `LidarScanSnapshot` with geometric self-return tags."""
        ts_mono = now_monotonic if now_monotonic is not None else time.monotonic()
        seq = scan_sequence if (scan_sequence is not None and scan_sequence >= 0) else 0
        angle_offset = float(getattr(self.detector, "lidar_angle_offset", 0.0) or 0.0)
        if angle_offset != 0.0 and scan:
            aligned_scan = []
            for pt in scan:
                if (
                    isinstance(pt, (tuple, list))
                    and len(pt) >= 3
                    and isinstance(pt[1], (int, float))
                    and not isinstance(pt[1], bool)
                    and math.isfinite(pt[1])
                    and pt[1] >= 0.0
                ):
                    aligned_scan.append((pt[0], (float(pt[1]) + angle_offset) % 360.0, pt[2]))
                else:
                    aligned_scan.append(pt)
            coverage_scan = aligned_scan
        else:
            coverage_scan = scan

        snap = LidarScanSnapshot.from_raw_scan(
            raw_scan=coverage_scan,
            sequence_number=seq,
            timestamp_monotonic=ts_mono,
        )
        if virtual_local_points:
            snap = snap.with_virtual_obstacles(virtual_local_points)
        return snap

    @staticmethod
    def _is_candidate_eligible(candidate: EvaluatedCandidate) -> bool:
        return bool(
            candidate.evaluation == CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS
            and candidate.is_geometrically_clear
            and candidate.validation_result.is_safe
            and candidate.coverage_result is not None
            and candidate.coverage_result.is_covered
        )

    def _compute_mline_frame(
        self,
        cart_pose: Dict[str, float],
        target_x: float,
        target_y: float,
    ) -> Tuple[float, float, float, float, Tuple[float, float], Tuple[float, float]]:
        """
        Computes the start-to-destination M-Line reference frame (`P_0 -> P_goal`):
        Returns `(s_cur, e_lat, psi_ref_deg, mline_len_m, u_fwd, u_lat)`.
        """
        tx = float(target_x)
        ty = float(target_y)
        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        if (
            not self.mline_initialized
            or self.mline_target_x is None
            or self.mline_target_y is None
            or math.hypot(tx - self.mline_target_x, ty - self.mline_target_y) > 1e-3
        ):
            self.mline_start_x = cx
            self.mline_start_y = cy
            self.mline_target_x = tx
            self.mline_target_y = ty
            self.mline_initialized = True
            self.active_bypass_lane_offset_m = None
            self.bypass_clear_s_m = 0.0
            if self._grid_planner is not None:
                self._grid_planner.reset_for_order(cx, cy, tx, ty)
                self.initial_plan_ready = False
                self.initial_plan_start_time = None
                self.global_replan_requested = False
                self.last_grid_scan_seq = None

        dx = tx - self.mline_start_x
        dy = ty - self.mline_start_y
        mline_len_m = math.hypot(dx, dy)
        if mline_len_m < 1e-6:
            psi_ref_deg = float(cart_pose["theta"])
            rad = math.radians(psi_ref_deg)
            u_fwd = (math.cos(rad), math.sin(rad))
        else:
            psi_ref_deg = math.degrees(math.atan2(dy, dx))
            u_fwd = (dx / mline_len_m, dy / mline_len_m)
        u_lat = (-u_fwd[1], u_fwd[0])
        rel_x = cx - self.mline_start_x
        rel_y = cy - self.mline_start_y
        s_cur = rel_x * u_fwd[0] + rel_y * u_fwd[1]
        e_lat = rel_x * u_lat[0] + rel_y * u_lat[1]
        return s_cur, e_lat, psi_ref_deg, mline_len_m, u_fwd, u_lat

    def _activate_corridor_bypass_lane(
        self,
        candidate: EvaluatedCandidate,
        snapshot: Optional[LidarScanSnapshot],
        cart_pose: Dict[str, float],
        target_x: float,
        target_y: float,
        now_time: float,
    ) -> None:
        """
        Activates or updates the M-Line parallel lane-shift offset (`active_bypass_lane_offset_m`)
        and obstacle-clearing station (`bypass_clear_s_m`) while synchronizing HUD diagnostics.
        """
        if not self.enable_corridor_bypass:
            return
        s_cur, e_lat, psi_ref_deg, mline_len_m, u_fwd, u_lat = self._compute_mline_frame(
            cart_pose, target_x, target_y
        )
        cur_rel = _angle_diff_deg(float(cart_pose["theta"]), psi_ref_deg)
        is_left_curve = candidate.path_type == CandidatePathType.CURVING_LEFT

        leveling_in_same_lane = False
        returning_directly_to_mline = False

        def _is_mline_ahead_clear() -> bool:
            if snapshot is None:
                return True
            snap_pts = (
                snapshot.without_self_return_rays().external_obstacle_points
                if self.filter_self_return_pins
                else snapshot.external_obstacle_points
            )
            cx_m = float(cart_pose["x"])
            cy_m = float(cart_pose["y"])
            rad_m = math.radians(float(cart_pose["theta"]))
            cos_m = math.cos(rad_m)
            sin_m = math.sin(rad_m)
            s_hi = min(max(s_cur + 0.20, mline_len_m - self.reach_tolerance - 0.05), s_cur + 0.90)
            for pt in snap_pts:
                wx = cx_m + (pt.x * cos_m - pt.y * sin_m)
                wy = cy_m + (pt.x * sin_m + pt.y * cos_m)
                rx = wx - self.mline_start_x
                ry = wy - self.mline_start_y
                ps = rx * u_fwd[0] + ry * u_fwd[1]
                pel = rx * u_lat[0] + ry * u_lat[1]
                if (s_cur - 0.12) <= ps <= s_hi and abs(pel) <= 0.25:
                    return False
            return True

        # Check if this turn is steering INWARD back toward the original M-Line (y = 0):
        # e.g. cart avoided right (`e_lat < -0.05`) and selected `CURVING_LEFT` (or vice versa)!
        turning_inward_to_mline = bool(
            (e_lat < -0.05 and is_left_curve)
            or (e_lat > 0.05 and (not is_left_curve))
        )

        # Near the destination (final 0.65m), NEVER launch a new ±0.30m side bypass lane
        # (which aimed at `(target_x, ±lane)` and pulled the cart off `y = 0` in ORD_0170 i=71..78).
        # Clear the turn and immediately steer straight back to `(target_x, target_y)`!
        if (mline_len_m - s_cur) <= 0.65:
            self.active_bypass_lane_offset_m = None
            self.temporary_bypass_waypoint = None
            self.bypass_clear_s_m = 0.0
            return

        if self.active_bypass_lane_offset_m is not None:
            if turning_inward_to_mline and _is_mline_ahead_clear():
                # Original straight path (`y = 0`) ahead is clear: return DIRECTLY onto M-Line
                # immediately (never stay trapped in a side lane due to a stale `bypass_clear_s_m`!).
                self.active_bypass_lane_offset_m = None
                self.temporary_bypass_waypoint = None
                self.bypass_clear_s_m = 0.0
                returning_directly_to_mline = True
            elif self.active_bypass_lane_offset_m > 0.0 and (not is_left_curve) and cur_rel > 3.0:
                target_off = max(0.32, min(self.corridor_lane_offset_m, self.active_bypass_lane_offset_m))
                self.active_bypass_lane_offset_m = round(target_off, 4)
                leveling_in_same_lane = True
            elif self.active_bypass_lane_offset_m < 0.0 and is_left_curve and cur_rel < -3.0:
                target_off = max(0.32, min(self.corridor_lane_offset_m, -self.active_bypass_lane_offset_m))
                self.active_bypass_lane_offset_m = round(-target_off, 4)
                leveling_in_same_lane = True
            elif (
                (self.active_bypass_lane_offset_m > 0.0 and is_left_curve)
                or (self.active_bypass_lane_offset_m < 0.0 and (not is_left_curve))
            ):
                # Never ratchet the bypass lane further outward toward a side wall (e.g. -0.38 -> -0.55m
                # in ORD_0169); keep it tightly bounded to ±corridor_lane_offset_m so the cart always
                # stays close to the initial path (`y = 0`) and returns quickly.
                sign_same = 1.0 if self.active_bypass_lane_offset_m > 0.0 else -1.0
                self.active_bypass_lane_offset_m = round(sign_same * self.corridor_lane_offset_m, 4)
                leveling_in_same_lane = True
            else:
                # Turning inward across an occupied M-Line (rare double-obstacle): target at most
                # ±corridor_lane_offset_m on the clear side without overshooting to corridor_max_offset_m.
                if is_left_curve:
                    new_off = min(self.corridor_lane_offset_m, max(0.0, e_lat + self.corridor_lane_offset_m))
                else:
                    new_off = -min(self.corridor_lane_offset_m, max(0.0, -e_lat + self.corridor_lane_offset_m))
                if abs(new_off) < 0.12:
                    self.active_bypass_lane_offset_m = None
                    self.temporary_bypass_waypoint = None
                    self.bypass_clear_s_m = 0.0
                    returning_directly_to_mline = True
                else:
                    self.active_bypass_lane_offset_m = round(new_off, 4)
        else:
            if turning_inward_to_mline and _is_mline_ahead_clear():
                # Already off the M-Line without an active lane and turning back toward clear M-Line:
                # merge directly back onto `y = 0`!
                self.active_bypass_lane_offset_m = None
                self.temporary_bypass_waypoint = None
                self.bypass_clear_s_m = 0.0
                returning_directly_to_mline = True
            else:
                sign = 1.0 if is_left_curve else -1.0
                self.active_bypass_lane_offset_m = round(sign * self.corridor_lane_offset_m, 4)

        if returning_directly_to_mline:
            return

        if not leveling_in_same_lane:
            # Compute `bypass_clear_s_m` STRICTLY from obstacles actually ON the initial M-Line
            # (`|pel| <= 0.25m`), NEVER from side-lane obstacles (`|pel - e_lat|`), so a side
            # obstacle can NEVER poison `bypass_clear_s_m` and trap the cart away from `y = 0`!
            obs_clear_s = s_cur + 0.35
            if snapshot is not None:
                snap_pts = (
                    snapshot.without_self_return_rays().external_obstacle_points
                    if self.filter_self_return_pins
                    else snapshot.external_obstacle_points
                )
                cx = float(cart_pose["x"])
                cy = float(cart_pose["y"])
                rad = math.radians(float(cart_pose["theta"]))
                cos_th = math.cos(rad)
                sin_th = math.sin(rad)
                blocking_s_vals: List[float] = []
                for pt in snap_pts:
                    wx = cx + (pt.x * cos_th - pt.y * sin_th)
                    wy = cy + (pt.x * sin_th + pt.y * cos_th)
                    rx = wx - self.mline_start_x
                    ry = wy - self.mline_start_y
                    ps = rx * u_fwd[0] + ry * u_fwd[1]
                    pel = rx * u_lat[0] + ry * u_lat[1]
                    if s_cur < ps <= (s_cur + 0.90) and abs(pel) <= 0.25:
                        blocking_s_vals.append(ps)
                if blocking_s_vals:
                    obs_clear_s = max(blocking_s_vals) + 0.20

            max_clear_s = max(s_cur + 0.15, min(s_cur + 0.85, mline_len_m - 0.25))
            self.bypass_clear_s_m = min(max_clear_s, obs_clear_s)

        # Keep diagnostic `temporary_bypass_waypoint` synchronized with the live parallel lane point
        s_look = min(mline_len_m, max(0.0, s_cur) + 0.58)
        lane_wx = self.mline_start_x + s_look * u_fwd[0] + self.active_bypass_lane_offset_m * u_lat[0]
        lane_wy = self.mline_start_y + s_look * u_fwd[1] + self.active_bypass_lane_offset_m * u_lat[1]
        self.temporary_bypass_waypoint = TemporaryAlternativeWaypoint(
            x=round(lane_wx, 4),
            y=round(lane_wy, 4),
            path_type=candidate.path_type,
            created_at_monotonic=now_time,
            reach_radius_m=self.bypass_reach_radius_m,
            max_lifetime_s=self.bypass_max_lifetime_s,
        )

    def _can_merge_back_to_mline(
        self,
        snapshot: Optional[LidarScanSnapshot],
        cart_pose: Dict[str, float],
        s_cur: float,
        mline_len_m: float,
        u_fwd: Tuple[float, float],
        u_lat: Tuple[float, float],
        now_monotonic: Optional[float],
        straight_is_clear: bool = False,
    ) -> bool:
        """
        Verifies via LIVE LiDAR that the initial M-Line (`e_lat = 0`) alongside and ahead of
        the cart AND the diagonal merge-back corridor from the cart to `y = 0` are obstacle-free
        and ray-covered. Never stays locked in a side lane due to a stale `bypass_clear_s_m`
        once live LiDAR confirms `y = 0` is clear.
        """
        if (mline_len_m - s_cur) <= 0.60:
            return True
        if snapshot is None:
            return bool(s_cur >= self.bypass_clear_s_m)

        snap_clean = (
            snapshot.without_self_return_rays()
            if self.filter_self_return_pins
            else snapshot
        )
        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        rad = math.radians(float(cart_pose["theta"]))
        cos_th = math.cos(rad)
        sin_th = math.sin(rad)

        rejoin_s = min(max(0.0, mline_len_m - 0.10), max(0.0, s_cur) + 0.50)
        rx = self.mline_start_x + rejoin_s * u_fwd[0]
        ry = self.mline_start_y + rejoin_s * u_fwd[1]
        seg_dx = rx - cx
        seg_dy = ry - cy
        seg_len = math.hypot(seg_dx, seg_dy)

        s_check_max = min(max(s_cur + 0.15, mline_len_m - self.reach_tolerance - 0.05), s_cur + 0.58)
        for pt in snap_clean.external_obstacle_points:
            wx = cx + (pt.x * cos_th - pt.y * sin_th)
            wy = cy + (pt.x * sin_th + pt.y * cos_th)
            rel_x = wx - self.mline_start_x
            rel_y = wy - self.mline_start_y
            ps = rel_x * u_fwd[0] + rel_y * u_fwd[1]
            pel = rel_x * u_lat[0] + rel_y * u_lat[1]
            if (s_cur - 0.12) <= ps <= s_check_max and abs(pel) <= 0.22:
                return False
            if seg_len > 1e-3:
                proj = ((wx - cx) * seg_dx + (wy - cy) * seg_dy) / seg_len
                if -0.08 <= proj <= (seg_len + 0.08):
                    perp = abs((wx - cx) * (-seg_dy / seg_len) + (wy - cy) * (seg_dx / seg_len))
                    if perp <= 0.22:
                        return False

        rejoin_bearing = math.degrees(math.atan2(seg_dy, seg_dx)) if seg_len > 1e-3 else float(cart_pose["theta"])
        rejoin_err = _angle_diff_deg(rejoin_bearing, float(cart_pose["theta"]))
        if straight_is_clear and abs(rejoin_err) <= 18.0:
            # Cart is already aimed inward back toward `y = 0` with clear straight travel:
            # merge directly back onto the initial path without waiting for an extra turn gate!
            return True
        if abs(rejoin_err) > 10.0:
            turn_dir = "left" if rejoin_err > 0.0 else "right"
            turn_ptype = (
                CandidatePathType.CURVING_LEFT
                if rejoin_err > 0.0
                else CandidatePathType.CURVING_RIGHT
            )
            turn_traj = self._turn_reverse_traj_generator.generate_curving_candidate(
                Pose2D(0.0, 0.0, 0.0),
                direction=turn_dir,
                turning_radius_m=self.turning_radius_m,
                arc_length_m=self.turn_arc_length_m,
            )
            turn_ev = self._turn_reverse_traj_generator.evaluate_candidate(
                turn_ptype,
                turn_traj,
                snap_clean,
                margin=self.coverage_margin_m,
                turning_radius_m=self.turning_radius_m,
                now_monotonic=now_monotonic,
            )
            if not self._is_candidate_eligible(turn_ev):
                return False
        return True

    def _create_bypass_waypoint_from_candidate(
        self,
        candidate: EvaluatedCandidate,
        cart_pose: Dict[str, float],
        now_time: float,
    ) -> TemporaryAlternativeWaypoint:
        """Projects the local curved trajectory endpoint into world coordinates without mutating destination."""
        end_pose = candidate.trajectory[-1] if candidate.trajectory else Pose2D(0.0, 0.0, 0.0)
        rad = math.radians(float(cart_pose["theta"]))
        wx = float(cart_pose["x"]) + (end_pose.x * math.cos(rad) - end_pose.y * math.sin(rad))
        wy = float(cart_pose["y"]) + (end_pose.x * math.sin(rad) + end_pose.y * math.cos(rad))
        return TemporaryAlternativeWaypoint(
            x=round(wx, 4),
            y=round(wy, 4),
            path_type=candidate.path_type,
            created_at_monotonic=now_time,
            reach_radius_m=self.bypass_reach_radius_m,
            max_lifetime_s=self.bypass_max_lifetime_s,
        )

    def _evaluate_turn_alternatives(
        self,
        snapshot: LidarScanSnapshot,
        *,
        now_monotonic: Optional[float],
        orig_bearing_deg: float,
        cart_theta_deg: float,
        preferred_turn_cmd: Optional[str] = None,
        mline_heading_deg: Optional[float] = None,
        mline_e_lat_m: float = 0.0,
        mline_s_cur_m: Optional[float] = None,
        mline_len_m: Optional[float] = None,
    ) -> Tuple[Optional[EvaluatedCandidate], Tuple[EvaluatedCandidate, EvaluatedCandidate]]:
        """
        Evaluates CURVING_LEFT and CURVING_RIGHT using the shared CandidateTrajectoryGenerator
        (full swept-path collision against external + virtual obstacles + full ray coverage).
        When `enable_corridor_bypass` is active, enforces hard outward heading (`±corridor_max_heading_deg`)
        and lateral corridor width (`±corridor_max_offset_m`) guards so avoidance turns never chain
        into 90-180 deg backward loops.
        Returns `(best_eligible_candidate_or_None, (eval_left, eval_right))`.
        """
        snap_eval = snapshot.without_self_return_rays() if self.filter_self_return_pins else snapshot
        start = Pose2D(0.0, 0.0, 0.0)
        left_traj = self._turn_reverse_traj_generator.generate_curving_candidate(
            start, direction="left", turning_radius_m=self.turning_radius_m, arc_length_m=self.turn_arc_length_m
        )
        right_traj = self._turn_reverse_traj_generator.generate_curving_candidate(
            start, direction="right", turning_radius_m=self.turning_radius_m, arc_length_m=self.turn_arc_length_m
        )
        eval_left = self._turn_reverse_traj_generator.evaluate_candidate(
            CandidatePathType.CURVING_LEFT,
            left_traj,
            snap_eval,
            margin=self.coverage_margin_m,
            turning_radius_m=self.turning_radius_m,
            now_monotonic=now_monotonic,
        )
        eval_right = self._turn_reverse_traj_generator.evaluate_candidate(
            CandidatePathType.CURVING_RIGHT,
            right_traj,
            snap_eval,
            margin=self.coverage_margin_m,
            turning_radius_m=self.turning_radius_m,
            now_monotonic=now_monotonic,
        )
        eligible = [c for c in (eval_left, eval_right) if self._is_candidate_eligible(c)]
        if self.enable_corridor_bypass and mline_heading_deg is not None and eligible:
            cur_rel = _angle_diff_deg(cart_theta_deg, mline_heading_deg)
            next_step_limit_deg = max(30.0, self.corridor_max_heading_deg - 6.0)
            corridor_eligible: List[EvaluatedCandidate] = []
            for c in eligible:
                # 1. Forbid rotating further outward once current heading reaches ±(corridor_max_heading_deg - 6°)
                #    (allows +25..+45° overtake shift-out while strictly preventing >60..180° runaway spins!)
                if c.path_type == CandidatePathType.CURVING_LEFT and cur_rel >= next_step_limit_deg:
                    continue
                if c.path_type == CandidatePathType.CURVING_RIGHT and cur_rel <= -next_step_limit_deg:
                    continue
                # 2. Forbid turning further outward when already past the bypass lane or at lateral limit
                if not self.enable_global_path_planner:
                    if (
                        c.path_type == CandidatePathType.CURVING_LEFT
                        and (
                            (mline_e_lat_m >= self.corridor_max_offset_m and cur_rel >= -5.0)
                            or (mline_e_lat_m >= 0.35 and cur_rel >= 10.0)
                        )
                    ):
                        continue
                    if (
                        c.path_type == CandidatePathType.CURVING_RIGHT
                        and (
                            (mline_e_lat_m <= -self.corridor_max_offset_m and cur_rel <= 5.0)
                            or (mline_e_lat_m <= -0.35 and cur_rel <= -10.0)
                        )
                    ):
                        continue
                else:
                    # Global A* mode: forbid turning even further outward once already stepped
                    # sideways off-path (`|e_lat| >= 0.35m` at `>= 15 deg` outward, or `|e_lat| >= 0.65m`),
                    # preventing outward wall-dive loops like ORD_0183 i=63..64 & ORD_0184 i=58..59!
                    if c.path_type == CandidatePathType.CURVING_LEFT and (
                        (mline_e_lat_m >= 0.65 and cur_rel >= 0.0)
                        or (mline_e_lat_m >= 0.35 and cur_rel >= 15.0)
                    ):
                        continue
                    if c.path_type == CandidatePathType.CURVING_RIGHT and (
                        (mline_e_lat_m <= -0.65 and cur_rel <= 0.0)
                        or (mline_e_lat_m <= -0.35 and cur_rel <= -15.0)
                    ):
                        continue
                if (
                    mline_len_m is not None
                    and mline_s_cur_m is not None
                    and mline_s_cur_m >= (mline_len_m - 0.35)
                ):
                    if c.path_type == CandidatePathType.CURVING_LEFT and mline_e_lat_m >= 0.15:
                        continue
                    if c.path_type == CandidatePathType.CURVING_RIGHT and mline_e_lat_m <= -0.15:
                        continue
                # 3. Forbid diving back into a recently confirmed dead-end pocket side (ORD_0173)
                if (
                    self.banned_avoid_side is not None
                    and now_monotonic is not None
                    and now_monotonic < self.banned_avoid_until
                ):
                    if (
                        self.banned_avoid_side == "RIGHT"
                        and c.path_type == CandidatePathType.CURVING_RIGHT
                        and (mline_e_lat_m <= 0.05 or len(eligible) > 1)
                    ):
                        continue
                    if (
                        self.banned_avoid_side == "LEFT"
                        and c.path_type == CandidatePathType.CURVING_LEFT
                        and (mline_e_lat_m >= -0.05 or len(eligible) > 1)
                    ):
                        continue
                corridor_eligible.append(c)
            eligible = corridor_eligible

        if not eligible:
            return None, (eval_left, eval_right)

        # Path-aware return-to-M-Line priority (applies uniformly to BOTH LiDAR and Ultrasonic obstacles!):
        # Whenever the cart has deviated off the locked start->goal straight path, prioritize
        # turning BACK toward `y = 0` — EXCEPT while actively inside an `avoid_commit_cmd`
        # step-out (`|e_lat| < 0.36m`) so we NEVER flip straight back INTO the obstacle we
        # just started avoiding (fixes ORD_0199/0200/0201 chair cut-back!).
        avoid_commit_active = bool(
            self.enable_corridor_bypass
            and self.avoid_commit_cmd is not None
            and now_monotonic is not None
            and now_monotonic < self.avoid_commit_until
        )
        enforce_return_to_path_cmd: Optional[str] = None
        if self.enable_corridor_bypass and mline_heading_deg is not None:
            past_prev_obs = bool(
                self.active_bypass_lane_offset_m is None
                or (mline_s_cur_m is not None and mline_s_cur_m >= self.bypass_clear_s_m)
            )
            min_return_elat = 0.35 if self.enable_global_path_planner else 0.20
            min_return_elat_past = 0.35 if self.enable_global_path_planner else 0.12
            if abs(mline_e_lat_m) >= min_return_elat or (
                abs(mline_e_lat_m) >= min_return_elat_past and past_prev_obs
            ):
                cand_return_cmd = "TURN_LEFT" if mline_e_lat_m < 0.0 else "TURN_RIGHT"
                if not (avoid_commit_active and abs(mline_e_lat_m) < 0.36 and cand_return_cmd != self.avoid_commit_cmd):
                    enforce_return_to_path_cmd = cand_return_cmd

        def _score(c: EvaluatedCandidate) -> Tuple[int, float, float]:
            end_theta = cart_theta_deg + (math.degrees(c.trajectory[-1].theta) if c.trajectory else 0.0)
            ref_bearing = (
                mline_heading_deg
                if (
                    self.enable_corridor_bypass
                    and mline_heading_deg is not None
                    and (self.active_bypass_lane_offset_m is not None or abs(mline_e_lat_m) >= 0.25)
                )
                else orig_bearing_deg
            )
            h_diff = abs(_angle_diff_deg(ref_bearing, end_theta))
            cmd_for_c = "TURN_LEFT" if c.path_type == CandidatePathType.CURVING_LEFT else "TURN_RIGHT"
            return_priority = (
                1
                if (enforce_return_to_path_cmd is not None and cmd_for_c == enforce_return_to_path_cmd)
                else 0
            )
            if (
                self.enable_corridor_bypass
                and self.avoid_commit_cmd == cmd_for_c
                and now_monotonic is not None
                and now_monotonic < self.avoid_commit_until
            ):
                h_diff = max(0.0, h_diff - 35.0)
            if preferred_turn_cmd == cmd_for_c:
                h_diff = max(0.0, h_diff - 20.0)
            if self.obstacle_state == "AVOIDING" and self.avoid_cmd == cmd_for_c:
                h_diff = max(0.0, h_diff - 3.0)
            clr = c.validation_result.minimum_clearance if c.validation_result.minimum_clearance is not None else 9.99
            return (return_priority, -h_diff, clr)

        return max(eligible, key=_score), (eval_left, eval_right)

    def _evaluate_reverse_candidate(
        self,
        snapshot: LidarScanSnapshot,
        *,
        now_monotonic: Optional[float],
    ) -> EvaluatedCandidate:
        """
        Evaluates STRAIGHT_REVERSE across the full rear swept footprint:
        - Rejects any external obstacle intersecting the rear swept footprint.
        - Requires full rear LiDAR ray-level coverage (`forward_only_sector_deg=None`),
          rejecting occluded/unknown rear regions (including space shadowed behind rear
          chassis components) and angular gaps > 10.0 deg.
        - Never uses front ultrasonic telemetry as rear safety coverage.
        """
        snap_eval = snapshot.without_self_return_rays() if self.filter_self_return_pins else snapshot
        rev_traj = self._turn_reverse_traj_generator.generate_reverse_candidate(
            Pose2D(0.0, 0.0, 0.0),
            distance_m=self.reverse_distance_m,
        )
        return self._turn_reverse_traj_generator.evaluate_candidate(
            CandidatePathType.STRAIGHT_REVERSE,
            rev_traj,
            snap_eval,
            margin=self.coverage_margin_m,
            now_monotonic=now_monotonic,
        )

    @staticmethod
    def _cov_info_from_evaluated(candidate: EvaluatedCandidate, mode: str) -> Dict[str, Any]:
        cr = candidate.coverage_result
        if cr is not None:
            return {
                "evaluated": True,
                "is_covered": bool(cr.is_covered),
                "status": cr.status.value,
                "coverage_mode": mode,
                "max_encountered_gap_deg": round(cr.max_encountered_gap_deg, 2),
                "reason": cr.reason,
            }
        return {
            "evaluated": True,
            "is_covered": False,
            "status": candidate.evaluation.value,
            "coverage_mode": mode,
            "max_encountered_gap_deg": 0.0,
            "reason": candidate.reason,
        }

    def _evaluate_candidate_coverage(
        self,
        cmd: str,
        scan: List[Tuple[int, float, float]],
        *,
        scan_sequence: Optional[int],
        now_monotonic: Optional[float],
    ) -> Dict[str, Any]:
        """
        Evaluates candidate-specific ray-level coverage using `CandidateCoverageValidator`
        with ALL existing safety thresholds unchanged (`max_angular_gap_deg=10.0`,
        `free_space_epsilon_m=0.05`). Evaluates `MOVE_FORWARD`, `TURN_LEFT`, `TURN_RIGHT`,
        and `MOVE_BACKWARD` (full rear swept path).
        """
        if cmd not in MOVEMENT_COMMANDS:
            return {
                "evaluated": False,
                "is_covered": True,
                "status": "NOT_APPLICABLE",
                "max_encountered_gap_deg": 0.0,
                "reason": "Non-moving command",
            }
        try:
            snapshot = self._build_aligned_snapshot(
                scan,
                scan_sequence=scan_sequence,
                now_monotonic=now_monotonic,
            )
            start = Pose2D(0.0, 0.0, 0.0)
            forward_sector_deg: Optional[float] = None
            if cmd == "MOVE_FORWARD":
                traj = self._traj_generator.generate_straight_candidate(
                    start, distance_m=self.straight_distance_m
                )
                # Forward-only coverage applies STRICTLY to straight-forward travel
                forward_sector_deg = self.straight_forward_coverage_half_angle_deg
            elif cmd == "MOVE_BACKWARD":
                rev_ev = self._evaluate_reverse_candidate(snapshot, now_monotonic=now_monotonic)
                if not self._is_candidate_eligible(rev_ev):
                    info = self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
                    info["is_covered"] = False
                    return info
                return self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
            elif cmd == "TURN_LEFT":
                traj = self._turn_reverse_traj_generator.generate_curving_candidate(
                    start,
                    direction="left",
                    turning_radius_m=self.turning_radius_m,
                    arc_length_m=self.turn_arc_length_m,
                )
                forward_sector_deg = None
            else:
                traj = self._turn_reverse_traj_generator.generate_curving_candidate(
                    start,
                    direction="right",
                    turning_radius_m=self.turning_radius_m,
                    arc_length_m=self.turn_arc_length_m,
                )
                forward_sector_deg = None
            active_cov_validator = (
                self._coverage_validator
                if cmd == "MOVE_FORWARD"
                else self._turn_reverse_coverage_validator
            )
            snap_cov = (
                snapshot.without_self_return_rays()
                if (cmd != "MOVE_FORWARD" and self.filter_self_return_pins)
                else snapshot
            )
            cov = active_cov_validator.validate_trajectory_coverage(
                trajectory=traj,
                snapshot=snap_cov,
                margin=self.coverage_margin_m,
                auto_densify=True,
                forward_only_sector_deg=forward_sector_deg,
            )
            cov_mode = (
                f"FORWARD_ONLY_{forward_sector_deg:.0f}DEG"
                if forward_sector_deg is not None
                else "FULL_SWEPT_PATH"
            )
            return {
                "evaluated": True,
                "is_covered": bool(cov.is_covered),
                "status": cov.status.value,
                "coverage_mode": cov_mode,
                "max_encountered_gap_deg": round(cov.max_encountered_gap_deg, 2),
                "reason": cov.reason,
            }
        except Exception as exc:
            return {
                "evaluated": True,
                "is_covered": False,
                "status": "COVERAGE_ERROR",
                "coverage_mode": "ERROR",
                "max_encountered_gap_deg": 360.0,
                "reason": f"Coverage evaluation failed (fail-closed): {exc}",
            }

    def compute_step(
        self,
        scan: Optional[List[Tuple[int, float, float]]],
        us_data: Optional[Dict[str, Any]],
        target_x: float,
        target_y: float,
        is_emergency_stop: bool = False,
        is_cancelled: bool = False,
        now: Optional[float] = None,
        *,
        scan_sequence: Optional[int] = None,
        scan_age_s: Optional[float] = None,
        scan_timestamp_monotonic: Optional[float] = None,
    ) -> Tuple[str, str, Dict[str, Any]]:
        """
        Executes one control cycle and returns `(cmd, action_tag, diagnostics_dict)`.
        """
        if now is None:
            now = time.time()

        cart_pose = self.tracker.get_pose()
        target_x, target_y = self.get_active_leg_target(target_x, target_y)
        dist_fallback = math.hypot(target_x - cart_pose["x"], target_y - cart_pose["y"])

        # Pre-compute telemetry classifications for rich diagnostics on every return path
        if isinstance(us_data, dict) and us_data.get("health_monitor_evaluated") is True:
            # Already evaluated by ArduinoBridge.ultrasonic_health (or an external monitor):
            # defensively re-validate raw fields fail-closed without double-counting echoes.
            us_info = classify_ultrasonic_telemetry(
                us_data,
                proximity_stop_cm=self.ultrasonic_stop_dist_cm,
            )
        else:
            us_info = self._us_health_monitor.evaluate(
                us_data,
                now_monotonic=now,
                observe=True,
                proximity_stop_cm=self.ultrasonic_stop_dist_cm,
            )
        comp_info = self.detector.assess_scan_completeness(
            scan,
            min_positive_points=self.min_scan_positive_points,
            min_angular_span_deg=self.min_scan_angular_span_deg,
            max_circular_gap_deg=self.max_scan_circular_gap_deg,
            require_front_sector=True,
        )
        fwd_half_ang = (
            self.straight_forward_coverage_half_angle_deg
            if self.straight_forward_coverage_half_angle_deg is not None
            else DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG
        )
        fwd_readiness = self.detector.assess_forward_scan_readiness(
            scan,
            forward_half_angle_deg=fwd_half_ang,
            require_front_sector=True,
        )
        front_obs = self.detector.assess_front_obstacle(scan)
        cov_info: Dict[str, Any] = {
            "evaluated": False,
            "is_covered": False,
            "status": "NOT_EVALUATED",
            "coverage_mode": "NOT_EVALUATED",
            "max_encountered_gap_deg": None,
            "reason": "",
        }
        obstacle_reason = front_obs["reason"]

        def _ret(
            cmd: str,
            action: str,
            dist: float,
            err: float,
            blocked: bool,
            min_d: float,
            long_unc: bool,
            obs_reason: Optional[str] = None,
            stall_state: str = "IDLE",
        ) -> Tuple[str, str, Dict[str, Any]]:
            diag = self._make_diagnostics(
                target_x=target_x,
                target_y=target_y,
                dist_to_target=dist,
                angle_err=err,
                is_blocked=blocked,
                min_dist=min_d,
                has_long_uncertainty=long_unc,
                cmd=cmd,
                action=action,
                scan_sequence=scan_sequence,
                scan_age_s=scan_age_s,
                comp_info=comp_info,
                fwd_readiness=fwd_readiness,
                cov_info=cov_info,
                us_info=us_info,
                obstacle_reason=obs_reason if obs_reason is not None else obstacle_reason,
                stall_state=stall_state,
            )
            self.last_diagnostics = diag
            return cmd, action, diag

        # ---------------------------------------------------------------------
        # 1. Emergency-Stop Check (Absolute Precedence over EVERY state)
        # ---------------------------------------------------------------------
        if is_emergency_stop:
            self.command_in_progress = "EMERGENCY_STOP"
            self.obstacle_state = "IDLE"
            self.is_initial_forward = False
            self._reset_stall_watchdog()
            return _ret("EMERGENCY_STOP", "EMERGENCY_STOP", 0.0, 0.0, False, 0.0, False, "Emergency stop active")

        # ---------------------------------------------------------------------
        # 2. Navigation Cancellation Check
        # ---------------------------------------------------------------------
        if is_cancelled:
            self.command_in_progress = "STOP"
            self.obstacle_state = "IDLE"
            self.is_initial_forward = False
            self._reset_stall_watchdog()
            return _ret("STOP", "CANCELLED", 0.0, 0.0, False, 0.0, False, "Navigation cancelled")

        # ---------------------------------------------------------------------
        # 3. Latched Mission Abort / Fault Check (Bounded Fault Hold)
        # ---------------------------------------------------------------------
        if self.mission_aborted:
            self.command_in_progress = "STOP"
            self._reset_stall_watchdog()
            action_tag = self.mission_abort_action or "MISSION_ABORTED"
            if self.comm_fault_triggered:
                latched_stall_state = "COMM_FAULT"
            elif self.localization_unavailable_triggered:
                latched_stall_state = "LOCALIZATION_UNAVAILABLE"
            elif self.stall_fault_triggered:
                latched_stall_state = "FAULT_LATCHED"
            else:
                latched_stall_state = "ABORTED"
            return _ret(
                "STOP",
                action_tag,
                dist_fallback,
                0.0,
                False,
                front_obs["min_dist_m"] if front_obs["min_dist_m"] is not None else 0.0,
                bool(getattr(self.tracker, "has_longitudinal_uncertainty", False)),
                self.abort_reason,
                latched_stall_state,
            )

        # ---------------------------------------------------------------------
        # 4. Ultrasonic Communication Health & Zone 3 Close Obstacle Guard
        # ---------------------------------------------------------------------
        if not us_info["is_fresh"]:
            self.command_in_progress = "STOP"
            self.ultrasonic_reversing_active = False
            self._reset_stall_watchdog()
            h_stat = us_info.get("health_status")
            if h_stat == "ARDUINO_DISCONNECTED":
                stale_action = "ULTRASONIC_DISCONNECTED"
            elif h_stat == "SENSOR_FAULT":
                stale_action = "ULTRASONIC_SENSOR_FAULT"
            else:
                stale_action = "WAITING_FOR_SENSORS"
            return _ret("STOP", stale_action, dist_fallback, 0.0, False, 0.0, False, us_info["reason"])

        # Record short-term world-frame virtual obstacles whenever valid front ultrasonic <= threshold
        self._record_ultrasonic_virtual_obstacles(us_data, us_info, cart_pose, now)
        us_preferred_turn = self._ultrasonic_side_preference(us_data, us_info)
        us_corner_nudge_cmd = self._detect_corner_only_us_nudge(us_data, us_info)

        lidar_running = bool(getattr(self.detector, "is_running", False))
        lidar_fresh = (
            self.detector.is_scanning_active(max_stale_sec=1.5)
            if lidar_running
            else True
        )
        lidar_sync = (
            bool(getattr(self.detector, "is_synchronized", True))
            if lidar_running
            else True
        )
        lidar_scan_available = bool(scan is not None and len(scan) > 0 and lidar_fresh and lidar_sync)
        has_long_unc_now = bool(getattr(self.tracker, "has_longitudinal_uncertainty", False))

        # Zone 3: Front ultrasonic <= 20cm (including < 10cm) OR active reverse-escape hysteresis
        if us_info["front_obstacle_detected"] or self.ultrasonic_blocked_latch or self.ultrasonic_reversing_active:
            us_min_cm = us_info["min_valid_front_cm"]
            us_min_m = us_info["min_valid_front_m"] if us_info["min_valid_front_m"] is not None else 0.0

            # First contact with <= 20cm obstacle: immediate STOP brake-settle (never emits rejected turns)
            if us_info["front_obstacle_detected"] and not self.ultrasonic_blocked_latch:
                self.ultrasonic_blocked_latch = True
                self.ultrasonic_close_settle_until = now + self.ultrasonic_close_settle_s
                if self.reverse_escape_start_pose is None:
                    self.reverse_escape_start_pose = (float(cart_pose["x"]), float(cart_pose["y"]))
                    self.last_reverse_escape_disp_m = 0.0
                if self.obstacle_block_start_time is None:
                    self.obstacle_block_start_time = now
                self.obstacle_state = "STOPPED"
                self.command_in_progress = "STOP"
                self._reset_stall_watchdog()
                us_obs_reason = (
                    f"Front ultrasonic obstacle <= {self.ultrasonic_stop_dist_cm:.0f}cm "
                    f"(channels={us_info.get('obstacle_channels')}, min={us_min_cm:.1f}cm); "
                    f"halting immediately before validated recovery."
                )
                return _ret("STOP", "OBSTACLE_BLOCKED", dist_fallback, 0.0, True, us_min_m, False, us_obs_reason)

            # Compute net reverse displacement from where escape started (unified cap)
            self._begin_or_update_reverse_escape(cart_pose)
            z3_max_rev_m = self._effective_max_reverse_m(emergency_moving_obs=True)
            z3_normal_clear_m = (
                self.normal_reverse_min_m
                if self.enable_corridor_bypass
                else 0.0
            )

            # Check if front clearance goal (>= ultrasonic_reverse_clear_cm or healthy NO_ECHO) is achieved
            front_cleared_for_turn = bool(
                (not us_info["front_obstacle_detected"])
                and us_info["sensors_healthy"]
                and (
                    (
                        (us_min_cm is None or us_min_cm >= self.ultrasonic_reverse_clear_cm)
                        and (
                            not self.enable_corridor_bypass
                            or self.last_reverse_escape_disp_m >= min(z3_normal_clear_m, 0.25)
                            or not self.ultrasonic_reversing_active
                        )
                    )
                    or self.last_reverse_escape_disp_m >= z3_max_rev_m
                )
            )
            if front_cleared_for_turn:
                self.ultrasonic_reversing_active = False
                self.lidar_reversing_active = False
                self.ultrasonic_blocked_latch = False
                self.ultrasonic_close_settle_until = None
                if not self.enable_corridor_bypass:
                    self.reverse_escape_start_pose = None
                self.obstacle_block_start_time = None
                self.total_trap_pause_since = None
            else:
                # Still within Zone 3 (< reverse_clear_cm during active escape, or <= stop_dist_cm):
                in_settle = bool(
                    self.ultrasonic_close_settle_until is not None
                    and now < self.ultrasonic_close_settle_until
                )
                can_attempt_reverse = bool(
                    (not in_settle)
                    and (not self._is_reverse_hw_blocked(now))
                    and self.enable_ultrasonic_reverse_escape
                    and us_info["sensors_healthy"]
                    and lidar_scan_available
                    and (not has_long_unc_now)
                    and (self.last_reverse_escape_disp_m < z3_max_rev_m)
                )
                if can_attempt_reverse and scan is not None:
                    virt_local = self._get_local_virtual_obstacles(cart_pose, now)
                    snap_z3 = self._build_aligned_snapshot(
                        scan,
                        scan_sequence=scan_sequence,
                        now_monotonic=scan_timestamp_monotonic,
                        virtual_local_points=virt_local,
                    )
                    rev_ev = self._evaluate_reverse_candidate(
                        snap_z3, now_monotonic=scan_timestamp_monotonic
                    )
                    if self._is_candidate_eligible(rev_ev):
                        self.ultrasonic_reversing_active = True
                        self.non_reverse_step_streak = 0
                        self.obstacle_state = "REVERSING"
                        self.obstacle_block_start_time = None
                        self.total_trap_pause_since = None
                        cov_info = self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
                        stalled, stall_msg = self._update_stall_watchdog(
                            "MOVE_BACKWARD",
                            now,
                            cart_pose,
                            is_new_scan=not self.tracker.last_update_was_duplicate,
                        )
                        if stalled:
                            abort_act = self.mission_abort_action or "STALL_FAULT"
                            return _ret("STOP", abort_act, dist_fallback, 0.0, True, us_min_m, False, stall_msg, abort_act)
                        self.command_in_progress = "MOVE_BACKWARD"
                        rev_reason = (
                            f"Zone 3 ultrasonic recovery: reversing safely ({self.last_reverse_escape_disp_m:.2f}m/"
                            f"{self.ultrasonic_max_reverse_m:.2f}m max) until front >= "
                            f"{z3_max_rev_m:.2f}m max) until front >= "
                            f"{self.ultrasonic_reverse_clear_cm:.0f}cm (current={us_min_cm}cm)."
                        )
                        return _ret(
                            "MOVE_BACKWARD",
                            "ULTRASONIC_REVERSING",
                            dist_fallback,
                            0.0,
                            True,
                            us_min_m,
                            False,
                            rev_reason,
                            stall_msg,
                        )

                # If front is already > 20cm (e.g. backed up 20cm to 25cm before a rear wall stopped further reverse),
                # hand off immediately to Zone 2 turn evaluation instead of staying stuck!
                if (not us_info["front_obstacle_detected"]) and us_info["sensors_healthy"]:
                    self.ultrasonic_reversing_active = False
                    self.lidar_reversing_active = False
                    self.ultrasonic_blocked_latch = False
                    self.ultrasonic_close_settle_until = None
                    self.reverse_escape_start_pose = None
                    if not self.enable_corridor_bypass:
                        self.reverse_escape_start_pose = None
                    self.obstacle_block_start_time = None
                else:
                    # Front is <= 20cm AND reverse is unavailable/capped/settling -> hold STOP safely
                    self.ultrasonic_reversing_active = False
                    self.lidar_reversing_active = False
                    self.obstacle_state = "STOPPED"
                    self.command_in_progress = "STOP"
                    self._reset_stall_watchdog()
                    if self.obstacle_block_start_time is None:
                        self.obstacle_block_start_time = now
                    blocked_dur = now - self.obstacle_block_start_time
                    min_cm_str = f"{us_min_cm:.1f}cm" if us_min_cm is not None else "<=20cm"
                    if self.auto_resume_on_total_trap and not in_settle:
                        if self.total_trap_pause_since is None:
                            self.total_trap_pause_since = now
                        pause_reason = (
                            f"Front ultrasonic blocked ({min_cm_str}) and rear escape unavailable/capped "
                            f"(rev={self.last_reverse_escape_disp_m:.2f}m/{self.ultrasonic_max_reverse_m:.2f}m); "
                            f"(rev={self.last_reverse_escape_disp_m:.2f}m/{z3_max_rev_m:.2f}m); "
                            f"safely paused awaiting clearance ({blocked_dur:.1f}s)."
                        )
                        return _ret(
                            "STOP",
                            "PAUSED_AWAITING_CLEARANCE",
                            dist_fallback,
                            0.0,
                            True,
                            us_min_m,
                            False,
                            pause_reason,
                        )
                    us_obs_reason = (
                        f"Front ultrasonic obstacle <= {self.ultrasonic_stop_dist_cm:.0f}cm "
                        f"(channels={us_info.get('obstacle_channels')}, min={min_cm_str}); "
                        f"holding STOP without rejected forward-turn retries ({blocked_dur:.1f}s)."
                    )
                    if blocked_dur >= self.max_obstacle_block_duration_s:
                        self.mission_aborted = True
                        self.mission_abort_action = "OBSTACLE_BLOCKED_FAULT"
                        self.abort_reason = (
                            f"Persistent front ultrasonic obstacle for {blocked_dur:.1f}s "
                            f"(>= {self.max_obstacle_block_duration_s:.1f}s limit)."
                        )
                        return _ret("STOP", "OBSTACLE_BLOCKED_FAULT", dist_fallback, 0.0, True, us_min_m, False, self.abort_reason)
                    return _ret("STOP", "OBSTACLE_BLOCKED", dist_fallback, 0.0, True, us_min_m, False, us_obs_reason)

        # Communication / channel fault or disconnect gate (valid NO_ECHO is healthy)
        if not us_info["sensors_healthy"]:
            self.command_in_progress = "STOP"
            self._reset_stall_watchdog()
            if us_info.get("disconnected_channels") or us_info.get("health_status") == "ARDUINO_DISCONNECTED":
                action_tag = "ULTRASONIC_DISCONNECTED"
            else:
                action_tag = "ULTRASONIC_SENSOR_FAULT"
            return _ret("STOP", action_tag, dist_fallback, 0.0, False, 0.0, False, us_info["reason"])

        # ---------------------------------------------------------------------
        # 5. LiDAR Freshness, Synchronization & Pose Calculation
        # ---------------------------------------------------------------------
        if not lidar_scan_available or scan is None:
            self.command_in_progress = "STOP"
            self._reset_stall_watchdog()
            return _ret(
                "STOP",
                "WAITING_FOR_SENSORS",
                dist_fallback,
                0.0,
                False,
                0.0,
                False,
                "LiDAR scan missing, empty, stale, or unsynchronized.",
            )

        self.planner.update_pose(cart_pose["x"], cart_pose["y"], cart_pose["theta"])
        dist_to_target, angle_err = self.planner.calculate_heading_and_distance(target_x, target_y)

        is_blocked = front_obs["is_blocked"]
        min_dist = front_obs["min_dist_m"] if front_obs["min_dist_m"] is not None else 0.0

        # ---------------------------------------------------------------------
        # 6. Localization Uncertainty Recovery & Bounded Abort (Phase 1)
        # ---------------------------------------------------------------------
        # Checked before open-front / completeness gates so parallel aisles
        # with open ends report LOCALIZATION_UNCERTAINTY -> bounded LOCALIZATION_ABORT,
        # while recovery strictly requires a complete, non-degenerate scan match.
        has_long_uncertainty = bool(getattr(self.tracker, "has_longitudinal_uncertainty", False))
        if has_long_uncertainty:
            self.command_in_progress = "STOP"
            self.obstacle_state = "IDLE"
            self._reset_stall_watchdog()

            if self.loc_recovery_start_time is None:
                # First cycle observing localization uncertainty: halt immediately and start bounded recovery window
                self.loc_recovery_start_time = now
                self.loc_recovery_attempts = 0
                self.loc_recovery_last_reason = "Entered localization uncertainty; awaiting fresh complete scan for stationary recovery."
                return _ret(
                    "STOP",
                    "LOCALIZATION_UNCERTAINTY",
                    dist_to_target,
                    angle_err,
                    is_blocked,
                    min_dist,
                    True,
                    self.loc_recovery_last_reason,
                )

            # Subsequent cycles while stopped: safely evaluate stationary scan-match recovery
            elapsed_rec = now - self.loc_recovery_start_time
            if comp_info["is_complete"]:
                recovered, _, rec_msg = self.tracker.evaluate_localization_recovery(
                    scan,
                    scan_sequence=scan_sequence,
                    min_points=self.min_scan_positive_points,
                )
                self.loc_recovery_last_reason = rec_msg
                if recovered:
                    self.loc_recovery_attempts = 0
                    self.loc_recovery_start_time = None
                    has_long_uncertainty = False
                else:
                    # Count distinct recovery evaluation attempts (ignore pure duplicate-seq waits)
                    if not rec_msg.startswith("Duplicate scan sequence"):
                        self.loc_recovery_attempts += 1
            else:
                self.loc_recovery_attempts += 1
                self.loc_recovery_last_reason = f"Recovery waiting for complete scan: {', '.join(comp_info['reasons'])}"

            if has_long_uncertainty:
                if (
                    self.loc_recovery_attempts >= self.max_localization_recovery_attempts
                    or elapsed_rec >= self.localization_recovery_timeout_s
                ):
                    self.mission_aborted = True
                    self.mission_abort_action = "LOCALIZATION_ABORT"
                    self.abort_reason = (
                        f"Localization recovery failed after {self.loc_recovery_attempts} attempts "
                        f"({elapsed_rec:.2f}s): {self.loc_recovery_last_reason}"
                    )
                    return _ret(
                        "STOP",
                        "LOCALIZATION_ABORT",
                        dist_to_target,
                        angle_err,
                        is_blocked,
                        min_dist,
                        True,
                        self.abort_reason,
                    )
                return _ret(
                    "STOP",
                    "LOCALIZATION_UNCERTAINTY",
                    dist_to_target,
                    angle_err,
                    is_blocked,
                    min_dist,
                    True,
                    self.loc_recovery_last_reason,
                )
        else:
            self.loc_recovery_attempts = 0
            self.loc_recovery_start_time = None

        # ---------------------------------------------------------------------
        # 7. Zero-Front-Point Fail-Closed & Scan Completeness Gate (Phase 2)
        # ---------------------------------------------------------------------
        # Fail-closed check: zero valid points in forward cone MUST be treated as UNKNOWN/BLOCKED
        if front_obs["status"] in ("UNKNOWN_NO_FRONT_POINTS", "UNKNOWN_INVALID_SCAN"):
            self.command_in_progress = "STOP"
            self._reset_stall_watchdog()
            return _ret("STOP", "UNKNOWN_FRONT_SPACE", dist_to_target, angle_err, True, 0.0, False, front_obs["reason"])

        # Require validated scan readiness before authorizing motion:
        # - Full 360-deg completeness OR forward-sector readiness (so side metal-bar
        #   and rear Raspberry Pi blind spots do not block straight-forward travel).
        # - Turning / curved paths still enforce FULL swept-path coverage in Step 11
        #   (and require 360-deg completeness if candidate coverage were ever disabled).
        scan_frame_ready = bool(
            comp_info["is_complete"]
            or (
                self.straight_forward_coverage_half_angle_deg is not None
                and fwd_readiness["is_ready"]
            )
        )
        if not is_blocked and not scan_frame_ready:
            self.command_in_progress = "STOP"
            self._reset_stall_watchdog()
            return _ret(
                "STOP",
                "WAITING_FOR_SENSORS",
                dist_to_target,
                angle_err,
                False,
                min_dist,
                False,
                f"Incomplete LiDAR scan rejected: {', '.join(comp_info['reasons'])} "
                f"(forward_sector={fwd_readiness['reasons']})",
            )

        # ---------------------------------------------------------------------
        # 8. Target Arrival Check & Multi-Leg X -> Corner Turn Transition
        # ---------------------------------------------------------------------
        if self.active_leg_phase == "LEG_X" and self._leg_plan is not None:
            s_legx, e_lat_legx, _, len_legx, _, _ = self._compute_mline_frame(
                cart_pose, target_x, target_y
            )
            reached_leg_x_corner = bool(
                dist_to_target <= self.reach_tolerance
                or (s_legx >= (len_legx - self.reach_tolerance) and abs(e_lat_legx) <= 0.35)
                or (s_legx >= (len_legx - 0.15) and abs(e_lat_legx) <= 0.85)
            )
            if reached_leg_x_corner:
                self._transition_leg_x_to_corner_turn(cart_pose)
        elif self.active_leg_phase != "CORNER_TURN":
            leg_y_plane_reached = False
            leg_y_reach_reason = "Within reach tolerance"
            if self.active_leg_phase == "LEG_Y" and self._leg_plan is not None:
                s_legy, e_lat_legy, _, len_legy, _, _ = self._compute_mline_frame(
                    cart_pose, target_x, target_y
                )
                if s_legy >= (len_legy - self.reach_tolerance) and abs(e_lat_legy) <= 0.35:
                    leg_y_plane_reached = True
                    leg_y_reach_reason = (
                        f"LEG_Y destination plane reached (s={s_legy:.2f}/{len_legy:.2f}m, "
                        f"e_lat={e_lat_legy:+.2f}m)"
                    )
                elif s_legy >= (len_legy - 0.08) and abs(e_lat_legy) <= 1.00:
                    leg_y_plane_reached = True
                    leg_y_reach_reason = (
                        f"LEG_Y destination plane reached beside obstacle (s={s_legy:.2f}/{len_legy:.2f}m, "
                        f"e_lat={e_lat_legy:+.2f}m)"
                    )
            elif self.active_leg_phase == "SINGLE_LEG" and self.enable_global_path_planner:
                s_sl, e_lat_sl, _, len_sl, _, _ = self._compute_mline_frame(
                    cart_pose, target_x, target_y
                )
                if len_sl >= 0.80:
                    if s_sl >= (len_sl - min(0.20, self.reach_tolerance)) and abs(e_lat_sl) <= 0.35:
                        leg_y_plane_reached = True
                        leg_y_reach_reason = (
                            f"SINGLE_LEG destination plane reached (s={s_sl:.2f}/{len_sl:.2f}m, "
                            f"e_lat={e_lat_sl:+.2f}m)"
                        )
                    elif s_sl >= (len_sl - 0.05) and abs(e_lat_sl) <= 0.65:
                        leg_y_plane_reached = True
                        leg_y_reach_reason = (
                            f"SINGLE_LEG destination plane reached beside obstacle (s={s_sl:.2f}/{len_sl:.2f}m, "
                            f"e_lat={e_lat_sl:+.2f}m)"
                        )
            if self.arrival_reached or dist_to_target <= self.reach_tolerance or leg_y_plane_reached:
                self.arrival_reached = True
                self.command_in_progress = "REACHED"
                self.obstacle_state = "IDLE"
                self.active_bypass_lane_offset_m = None
                self.temporary_bypass_waypoint = None
                self._reset_stall_watchdog()
                self.frozen_target_x = target_x
                self.frozen_target_y = target_y
                return _ret("REACHED", "TARGET_REACHED", dist_to_target, angle_err, is_blocked, min_dist, False, leg_y_reach_reason)

        s_cur, e_lat, psi_ref_deg, mline_len_m, u_fwd, u_lat = self._compute_mline_frame(
            cart_pose, target_x, target_y
        )
        psi_rel_deg = _angle_diff_deg(float(cart_pose["theta"]), psi_ref_deg)

        # ---------------------------------------------------------------------
        # 8.5 Global LiDAR + Ultrasonic Occupancy-Grid Fusion & Pre-Motion A* Planning
        # ---------------------------------------------------------------------
        if self.enable_global_path_planner and self._grid_planner is not None:
            now_grid_t = scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now
            is_fresh_grid_scan = bool(
                scan is not None
                and len(scan) > 0
                and (scan_sequence is None or scan_sequence != self.last_grid_scan_seq)
            )
            if is_fresh_grid_scan:
                snap_grid = self._build_aligned_snapshot(
                    scan,
                    scan_sequence=scan_sequence,
                    now_monotonic=scan_timestamp_monotonic,
                )
                self._grid_planner.update_from_lidar(
                    snap_grid,
                    cart_pose,
                    filter_self_return_pins=self.filter_self_return_pins,
                )
                if scan_sequence is not None:
                    self.last_grid_scan_seq = scan_sequence
            if self.virtual_obstacles:
                # Only stamp front-center (`F`, `L`) ultrasonic detections into the A* occupancy
                # grid so outer-corner (`B`, `R`) grazing hits never force large global detours!
                us_world_pts = [
                    (vo.wx, vo.wy)
                    for vo in self.virtual_obstacles
                    if vo.source_channel in ("F", "L")
                ]
                if us_world_pts and self._grid_planner.add_ultrasonic_obstacles(us_world_pts, now_grid_t):
                    self.global_replan_requested = True

            if not self.initial_plan_ready:
                if self.initial_plan_start_time is None:
                    self.initial_plan_start_time = now
                elapsed_plan = now - self.initial_plan_start_time
                ready_to_plan = bool(
                    self._grid_planner.scans_fused >= self.initial_plan_min_scans
                    or (elapsed_plan >= self.initial_plan_timeout_s and self._grid_planner.scans_fused >= 1)
                )
                if not ready_to_plan:
                    self.command_in_progress = "STOP"
                    self._reset_stall_watchdog()
                    return _ret(
                        "STOP",
                        "PLANNING_INITIAL_PATH",
                        dist_to_target,
                        angle_err,
                        is_blocked,
                        min_dist,
                        False,
                        f"Scanning environment with LiDAR before starting motors "
                        f"({self._grid_planner.scans_fused}/{self.initial_plan_min_scans} scans).",
                    )
                plan_res = self._grid_planner.plan_path(
                    float(cart_pose["x"]),
                    float(cart_pose["y"]),
                    target_x,
                    target_y,
                    now_time=now_grid_t,
                    reach_tolerance_m=self.reach_tolerance,
                )
                self.initial_plan_ready = True
                self.global_replan_requested = False
                logger.info(
                    f"[GridPathPlanner] Initial pre-motion plan ready: {plan_res.reason} | "
                    f"waypoints={plan_res.waypoints}"
                )

        # ---------------------------------------------------------------------
        # 9. LiDAR Obstacle Avoidance State Machine (Ultrasonic already handled above)
        # ---------------------------------------------------------------------
        if is_blocked:
            if self.obstacle_block_start_time is None:
                self.obstacle_block_start_time = now

            if self.obstacle_state == "IDLE":
                avoid_dir, _ = self.detector.get_avoidance_direction(
                    scan, min_clearance_m=0.35, current_cmd=self.command_in_progress
                )
                if avoid_dir == "STOP":
                    self.obstacle_state = "STOPPED"
                    self.state_timer = now + 1.0
                    self.command_in_progress = "STOP"
                    self._reset_stall_watchdog()
                    return _ret("STOP", "OBSTACLE_BLOCKED", dist_to_target, angle_err, True, min_dist, False, "Front blocked and neither side verified clear (>=0.35m).")

                self.obstacle_state = "STOPPED"
                self.state_timer = now + 0.35
                self.command_in_progress = "STOP"
                self._reset_stall_watchdog()
                return _ret("STOP", "OBSTACLE_HALT", dist_to_target, angle_err, True, min_dist, False, front_obs["reason"])

            elif self.obstacle_state == "STOPPED":
                if now < self.state_timer:
                    self._reset_stall_watchdog()
                    return _ret("STOP", "OBSTACLE_HALT", dist_to_target, angle_err, True, min_dist, False, front_obs["reason"])

                orig_bearing_deg = math.degrees(math.atan2(target_y - cart_pose["y"], target_x - cart_pose["x"]))
                avoid_dir, _ = self.detector.get_avoidance_direction(
                    scan, min_clearance_m=0.35, current_cmd=self.command_in_progress
                )
                best_alt: Optional[EvaluatedCandidate] = None
                snapshot_close: Optional[LidarScanSnapshot] = None
                if self.enforce_candidate_coverage:
                    snapshot_close = self._build_aligned_snapshot(
                        scan, scan_sequence=scan_sequence, now_monotonic=scan_timestamp_monotonic
                    )
                    best_alt, (ev_l, ev_r) = self._evaluate_turn_alternatives(
                        snapshot_close,
                        now_monotonic=scan_timestamp_monotonic,
                        orig_bearing_deg=orig_bearing_deg,
                        cart_theta_deg=float(cart_pose["theta"]),
                        mline_heading_deg=psi_ref_deg,
                        mline_e_lat_m=e_lat,
                        mline_s_cur_m=s_cur,
                        mline_len_m=mline_len_m,
                    )
                    if best_alt is None and self.enable_corridor_bypass:
                        astar_pref_s9: Optional[str] = None
                        if self.enable_global_path_planner and self._grid_planner is not None and self._grid_planner.active_path:
                            c_s9 = self._grid_planner.get_pure_pursuit_target(
                                float(cart_pose["x"]), float(cart_pose["y"]), lookahead_m=self.global_lookahead_m
                            )
                            if c_s9 is not None:
                                b_s9 = math.degrees(math.atan2(c_s9[1] - float(cart_pose["y"]), c_s9[0] - float(cart_pose["x"])))
                                e_s9 = _angle_diff_deg(b_s9, float(cart_pose["theta"]))
                                if abs(e_s9) > 5.0:
                                    astar_pref_s9 = "TURN_LEFT" if e_s9 > 0.0 else "TURN_RIGHT"
                        best_alt = self._pick_last_resort_safe_turn(
                            ev_l,
                            ev_r,
                            psi_rel_deg=psi_rel_deg,
                            e_lat=e_lat,
                            s_cur=s_cur,
                            mline_len_m=mline_len_m,
                            now_monotonic=scan_timestamp_monotonic,
                            preferred_astar_cmd=astar_pref_s9,
                        )
                    if best_alt is not None:
                        avoid_dir = (
                            "TURN_LEFT"
                            if best_alt.path_type == CandidatePathType.CURVING_LEFT
                            else "TURN_RIGHT"
                        )
                        cov_info = self._cov_info_from_evaluated(best_alt, "FULL_SWEPT_PATH")
                    elif avoid_dir != "STOP":
                        # Sector clearance >=0.35m existed, but curved swept path failed collision/coverage
                        cov_check = self._evaluate_candidate_coverage(
                            avoid_dir,
                            scan,
                            scan_sequence=scan_sequence,
                            now_monotonic=scan_timestamp_monotonic,
                        )
                        if not cov_check["is_covered"]:
                            cov_info = cov_check
                            if self.enable_reverse_navigation and not self._is_reverse_hw_blocked(now):
                                rev_disp_s9 = self._begin_or_update_reverse_escape(cart_pose)
                                max_rev_s9 = self._effective_max_reverse_m(emergency_moving_obs=True)
                                if rev_disp_s9 < max_rev_s9:
                                    rev_ev = self._evaluate_reverse_candidate(
                                        snapshot_close, now_monotonic=scan_timestamp_monotonic
                                    )
                                    if self._is_candidate_eligible(rev_ev):
                                        self.non_reverse_step_streak = 0
                                        cov_info = self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
                                        self.command_in_progress = "MOVE_BACKWARD"
                                        stalled, stall_msg = self._update_stall_watchdog(
                                            "MOVE_BACKWARD", now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                                        )
                                        if stalled:
                                            abort_act = self.mission_abort_action or "STALL_FAULT"
                                            return _ret("STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act)
                                        return _ret("MOVE_BACKWARD", "REVERSING_VALIDATED", dist_to_target, angle_err, True, min_dist, False, rev_ev.reason, stall_msg)
                            self.command_in_progress = "STOP"
                            self._reset_stall_watchdog()
                            return _ret("STOP", "UNKNOWN_SPACE_COVERAGE", dist_to_target, angle_err, True, min_dist, False, cov_info["reason"])
                        avoid_dir = "STOP"

                if avoid_dir == "STOP":
                    if self.enable_reverse_navigation and not self._is_reverse_hw_blocked(now):
                        rev_disp_s9b = self._begin_or_update_reverse_escape(cart_pose)
                        max_rev_s9b = self._effective_max_reverse_m(emergency_moving_obs=True)
                        if rev_disp_s9b < max_rev_s9b:
                            if snapshot_close is None:
                                snapshot_close = self._build_aligned_snapshot(
                                    scan, scan_sequence=scan_sequence, now_monotonic=scan_timestamp_monotonic
                                )
                            rev_ev = self._evaluate_reverse_candidate(
                                snapshot_close, now_monotonic=scan_timestamp_monotonic
                            )
                            if self._is_candidate_eligible(rev_ev):
                                self.non_reverse_step_streak = 0
                                cov_info = self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
                                self.command_in_progress = "MOVE_BACKWARD"
                                stalled, stall_msg = self._update_stall_watchdog(
                                    "MOVE_BACKWARD", now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                                )
                                if stalled:
                                    abort_act = self.mission_abort_action or "STALL_FAULT"
                                    return _ret("STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act)
                                return _ret("MOVE_BACKWARD", "REVERSING_VALIDATED", dist_to_target, angle_err, True, min_dist, False, rev_ev.reason, stall_msg)

                    blocked_dur = now - self.obstacle_block_start_time
                    self.state_timer = now + 1.0
                    self.command_in_progress = "STOP"
                    self._reset_stall_watchdog()
                    if self.auto_resume_on_total_trap:
                        return _ret(
                            "STOP",
                            "PAUSED_AWAITING_CLEARANCE",
                            dist_to_target,
                            angle_err,
                            True,
                            min_dist,
                            False,
                            f"Front obstacle blocked and reverse cap/clearance reached ({self.last_reverse_escape_disp_m:.2f}m); safely paused awaiting clearance.",
                        )
                    if blocked_dur >= self.max_obstacle_block_duration_s:
                        self.mission_aborted = True
                        self.mission_abort_action = "OBSTACLE_BLOCKED_FAULT"
                        self.abort_reason = f"Route persistently blocked for {blocked_dur:.1f}s with no verified safe alternative trajectory."
                        return _ret("STOP", "OBSTACLE_BLOCKED_FAULT", dist_to_target, angle_err, True, min_dist, False, self.abort_reason)
                    return _ret("STOP", "OBSTACLE_BLOCKED", dist_to_target, angle_err, True, min_dist, False, "Neither side verified clear (>=0.35m).")

                if best_alt is not None:
                    self.global_replan_requested = True
                    if self.enable_corridor_bypass:
                        self._activate_corridor_bypass_lane(
                            best_alt, snapshot_close, cart_pose, target_x, target_y, now
                        )
                    else:
                        self.temporary_bypass_waypoint = self._create_bypass_waypoint_from_candidate(
                            best_alt, cart_pose, now
                        )
                self.avoid_cmd = avoid_dir
                if self.enable_corridor_bypass and self.corridor_avoid_commit_s > 0.0:
                    self.avoid_commit_cmd = avoid_dir
                    self.avoid_commit_until = (
                        (scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now)
                        + self.corridor_avoid_commit_s
                    )
                self.obstacle_state = "AVOIDING"
                self.state_timer = now + 0.9
                self.command_in_progress = self.avoid_cmd
                stalled, stall_msg = self._update_stall_watchdog(
                    self.avoid_cmd, now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                )
                if stalled:
                    abort_act = self.mission_abort_action or "STALL_FAULT"
                    return _ret("STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act)
                return _ret(self.avoid_cmd, "OBSTACLE_AVOIDING", dist_to_target, angle_err, True, min_dist, False, f"Turning {self.avoid_cmd} toward verified clearance", stall_msg)

            elif self.obstacle_state == "REVERSING":
                rev_disp_s9r = self._begin_or_update_reverse_escape(cart_pose)
                max_rev_s9r = self._effective_max_reverse_m(emergency_moving_obs=True)
                if (
                    self.enable_reverse_navigation
                    and (not self._is_reverse_hw_blocked(now))
                    and rev_disp_s9r < max_rev_s9r
                ):
                    snapshot_rev = self._build_aligned_snapshot(
                        scan, scan_sequence=scan_sequence, now_monotonic=scan_timestamp_monotonic
                    )
                    # After >= 0.50m reverse clearance, prefer turning around the obstacle if clear!
                    if self.enable_corridor_bypass and rev_disp_s9r >= self.normal_reverse_min_m:
                        orig_b_rev = math.degrees(math.atan2(target_y - cart_pose["y"], target_x - cart_pose["x"]))
                        best_alt_rev, _ = self._evaluate_turn_alternatives(
                            snapshot_rev,
                            now_monotonic=scan_timestamp_monotonic,
                            orig_bearing_deg=orig_b_rev,
                            cart_theta_deg=float(cart_pose["theta"]),
                            mline_heading_deg=psi_ref_deg,
                            mline_e_lat_m=e_lat,
                            mline_s_cur_m=s_cur,
                            mline_len_m=mline_len_m,
                        )
                        if best_alt_rev is not None:
                            self._activate_corridor_bypass_lane(
                                best_alt_rev, snapshot_rev, cart_pose, target_x, target_y, now
                            )
                            self.avoid_cmd = (
                                "TURN_LEFT"
                                if best_alt_rev.path_type == CandidatePathType.CURVING_LEFT
                                else "TURN_RIGHT"
                            )
                            self.obstacle_state = "AVOIDING"
                            self.state_timer = now + 0.9
                            self.command_in_progress = self.avoid_cmd
                            cov_info = self._cov_info_from_evaluated(best_alt_rev, "FULL_SWEPT_PATH")
                            stalled, stall_msg = self._update_stall_watchdog(
                                self.avoid_cmd, now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                            )
                            if stalled:
                                abort_act = self.mission_abort_action or "STALL_FAULT"
                                return _ret("STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act)
                            return _ret(self.avoid_cmd, "OBSTACLE_AVOIDING", dist_to_target, angle_err, True, min_dist, False, f"Turn {self.avoid_cmd} cleared after {rev_disp_s9r:.2f}m reverse.", stall_msg)
                    rev_ev = self._evaluate_reverse_candidate(
                        snapshot_rev, now_monotonic=scan_timestamp_monotonic
                    )
                    if self._is_candidate_eligible(rev_ev):
                        self.non_reverse_step_streak = 0
                        cov_info = self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
                        self.command_in_progress = "MOVE_BACKWARD"
                        stalled, stall_msg = self._update_stall_watchdog(
                            "MOVE_BACKWARD", now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                        )
                        if stalled:
                            abort_act = self.mission_abort_action or "STALL_FAULT"
                            return _ret("STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act)
                        return _ret("MOVE_BACKWARD", "REVERSING_VALIDATED", dist_to_target, angle_err, True, min_dist, False, rev_ev.reason, stall_msg)
                self.obstacle_state = "STOPPED"
                self.lidar_reversing_active = False
                self.command_in_progress = "STOP"
                self._reset_stall_watchdog()
                if self.auto_resume_on_total_trap and rev_disp_s9r >= max_rev_s9r:
                    return _ret("STOP", "PAUSED_AWAITING_CLEARANCE", dist_to_target, angle_err, True, min_dist, False, f"Hard reverse cap ({max_rev_s9r:.2f}m) reached; safely paused awaiting clearance.")
                return _ret("STOP", "REVERSE_SAFETY_HALT", dist_to_target, angle_err, True, min_dist, False, "Automatic reverse recovery disabled, capped, or rear path unverified.")

            elif self.obstacle_state == "AVOIDING":
                exceeded_corridor_heading = bool(
                    self.enable_corridor_bypass
                    and (
                        (self.avoid_cmd == "TURN_LEFT" and psi_rel_deg >= self.corridor_max_heading_deg)
                        or (self.avoid_cmd == "TURN_RIGHT" and psi_rel_deg <= -self.corridor_max_heading_deg)
                    )
                )
                if now < self.state_timer and not exceeded_corridor_heading:
                    cov_info = self._evaluate_candidate_coverage(
                        self.avoid_cmd, scan, scan_sequence=scan_sequence, now_monotonic=scan_timestamp_monotonic
                    )
                    if self.enforce_candidate_coverage and not cov_info["is_covered"]:
                        self.command_in_progress = "STOP"
                        self._reset_stall_watchdog()
                        return _ret("STOP", "UNKNOWN_SPACE_COVERAGE", dist_to_target, angle_err, True, min_dist, False, cov_info["reason"])
                    stalled, stall_msg = self._update_stall_watchdog(
                        self.avoid_cmd, now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                    )
                    if stalled:
                        abort_act = self.mission_abort_action or "STALL_FAULT"
                        return _ret("STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act)
                    return _ret(self.avoid_cmd, "OBSTACLE_AVOIDING", dist_to_target, angle_err, True, min_dist, False, f"Continuing {self.avoid_cmd}", stall_msg)
                else:
                    self.obstacle_state = "IDLE"
                    # Fall through to heading-aligned steering below
        else:
            if self.obstacle_state != "IDLE":
                self.obstacle_state = "IDLE"

        # ---------------------------------------------------------------------
        # 9.5 Dedicated Corner Turn Phase (Multi-Leg X -> Turn -> Y)
        #     Executes turn_direction by turn_angle with PD lead damping & full
        #     LiDAR + Ultrasonic swept-path safety, then hands off seamlessly to LEG_Y!
        # ---------------------------------------------------------------------
        if self.active_leg_phase == "CORNER_TURN" and self._leg_plan is not None:
            cur_theta_ct = float(cart_pose["theta"])
            if self._last_steer_theta_deg is None or self.command_in_progress in ("IDLE", "STOP", "REACHED"):
                self._heading_rate_deg_per_step = 0.0
                self._last_steer_theta_deg = cur_theta_ct
                self._last_steer_scan_seq = scan_sequence
            elif scan_sequence is None or scan_sequence != self._last_steer_scan_seq:
                raw_dth_ct = _angle_diff_deg(cur_theta_ct, self._last_steer_theta_deg)
                raw_dth_ct = max(-15.0, min(15.0, raw_dth_ct))
                if abs(raw_dth_ct) < 0.4:
                    self._heading_rate_deg_per_step = 0.0
                else:
                    self._heading_rate_deg_per_step = (
                        0.65 * raw_dth_ct + 0.35 * self._heading_rate_deg_per_step
                    )
                self._last_steer_theta_deg = cur_theta_ct
                self._last_steer_scan_seq = scan_sequence

            # Use 1.85-step PD lead prediction to absorb real differential-motor rotational inertia
            # (~15-18 deg coast measured in ORD_0232/ORD_0233) so cart settles cleanly on ±90 deg!
            lead_theta_ct = cur_theta_ct + 1.85 * self._heading_rate_deg_per_step
            y_heading_deg = float(self._leg_plan["y_heading_deg"])
            rem_err_ct = _angle_diff_deg(y_heading_deg, cur_theta_ct)
            pred_rem_err_ct = _angle_diff_deg(y_heading_deg, lead_theta_ct)

            if abs(rem_err_ct) >= 165.0:
                ct_cmd = "TURN_RIGHT" if self._leg_plan["turn_direction"] == "RIGHT" else "TURN_LEFT"
            else:
                ct_cmd = "TURN_RIGHT" if rem_err_ct < 0.0 else "TURN_LEFT"

            ct_exit_tol_deg = 12.0
            turn_complete_ct = bool(
                abs(rem_err_ct) <= ct_exit_tol_deg
                or (
                    ct_cmd == "TURN_LEFT"
                    and rem_err_ct > 0.0
                    and self._heading_rate_deg_per_step > 1.5
                    and pred_rem_err_ct <= ct_exit_tol_deg
                )
                or (
                    ct_cmd == "TURN_RIGHT"
                    and rem_err_ct < 0.0
                    and self._heading_rate_deg_per_step < -1.5
                    and pred_rem_err_ct >= -ct_exit_tol_deg
                )
            )
            if turn_complete_ct:
                leg2_x, leg2_y, _ = self._transition_corner_turn_to_leg_y(
                    cart_pose,
                    now,
                    scan=scan,
                    scan_sequence=scan_sequence,
                    scan_timestamp_monotonic=scan_timestamp_monotonic,
                )
                target_x, target_y = leg2_x, leg2_y
                self.planner.update_pose(cart_pose["x"], cart_pose["y"], cart_pose["theta"])
                dist_to_target, angle_err = self.planner.calculate_heading_and_distance(target_x, target_y)
                if dist_to_target <= self.reach_tolerance:
                    self.arrival_reached = True
                    self.command_in_progress = "REACHED"
                    self.obstacle_state = "IDLE"
                    self.frozen_target_x = target_x
                    self.frozen_target_y = target_y
                    self._reset_stall_watchdog()
                    return _ret(
                        "REACHED",
                        "TARGET_REACHED",
                        dist_to_target,
                        angle_err,
                        is_blocked,
                        min_dist,
                        False,
                        "Corner turn completed and Y destination already within reach tolerance.",
                    )
                s_cur, e_lat, psi_ref_deg, mline_len_m, u_fwd, u_lat = self._compute_mline_frame(
                    cart_pose, target_x, target_y
                )
                psi_rel_deg = _angle_diff_deg(float(cart_pose["theta"]), psi_ref_deg)
                # Fall straight through to Step 10 (LEG_Y) on this cycle with zero stutter!
            else:
                virtual_ct_pts = self._get_local_virtual_obstacles(cart_pose, now)
                ct_ok = True
                ct_reason = f"Corner turn {ct_cmd} toward {y_heading_deg:.1f}° (rem={rem_err_ct:+.1f}°)."
                ct_snapshot: Optional[LidarScanSnapshot] = None
                ct_ev: Optional[EvaluatedCandidate] = None
                if self.enforce_candidate_coverage:
                    ct_snapshot = self._build_aligned_snapshot(
                        scan,
                        scan_sequence=scan_sequence,
                        now_monotonic=scan_timestamp_monotonic,
                        virtual_local_points=virtual_ct_pts,
                    )
                    ct_snap_eval = (
                        ct_snapshot.without_self_return_rays()
                        if self.filter_self_return_pins
                        else ct_snapshot
                    )
                    ct_dir = "left" if ct_cmd == "TURN_LEFT" else "right"
                    ct_ptype = (
                        CandidatePathType.CURVING_LEFT
                        if ct_cmd == "TURN_LEFT"
                        else CandidatePathType.CURVING_RIGHT
                    )
                    ct_traj = self._turn_reverse_traj_generator.generate_curving_candidate(
                        Pose2D(0.0, 0.0, 0.0),
                        direction=ct_dir,
                        turning_radius_m=self.turning_radius_m,
                        arc_length_m=self.turn_arc_length_m,
                    )
                    ct_ev = self._turn_reverse_traj_generator.evaluate_candidate(
                        ct_ptype,
                        ct_traj,
                        ct_snap_eval,
                        margin=self.coverage_margin_m,
                        turning_radius_m=self.turning_radius_m,
                        now_monotonic=scan_timestamp_monotonic,
                    )
                    ct_ok = self._is_candidate_eligible(ct_ev)
                    # If the full turn arc only grazed/occluded an obstacle at its tail end
                    # (zero missing-ray angular gap!), verify a shorter 0.16m (~20 deg, ~3x one step)
                    # arc before unnecessarily reversing in CORNER_TURN (fixes ORD_0246 i=052..093)!
                    if (not ct_ok) and self.turn_arc_length_m > 0.17:
                        ct_cr_chk = ct_ev.coverage_result
                        ct_tail_obs = bool(
                            ct_ev.evaluation == CandidateSafetyEvaluation.COLLISION
                            or (
                                ct_cr_chk is not None
                                and ct_cr_chk.occluded_count > 0
                                and ct_cr_chk.angular_gap_count == 0
                                and ct_cr_chk.missing_observation_count == 0
                            )
                        )
                        if ct_tail_obs:
                            ct_short_traj = self._turn_reverse_traj_generator.generate_curving_candidate(
                                Pose2D(0.0, 0.0, 0.0),
                                direction=ct_dir,
                                turning_radius_m=self.turning_radius_m,
                                arc_length_m=0.16,
                            )
                            ct_short_ev = self._turn_reverse_traj_generator.evaluate_candidate(
                                ct_ptype,
                                ct_short_traj,
                                ct_snap_eval,
                                margin=self.coverage_margin_m,
                                turning_radius_m=self.turning_radius_m,
                                now_monotonic=scan_timestamp_monotonic,
                            )
                            if self._is_candidate_eligible(ct_short_ev):
                                ct_ev = ct_short_ev
                                ct_ok = True
                    cov_info = self._cov_info_from_evaluated(ct_ev, "FULL_SWEPT_PATH")
                elif not comp_info["is_complete"]:
                    ct_ok = False
                    ct_reason = f"Corner turn {ct_cmd} waiting for complete 360-deg scan."

                if ct_ok:
                    self.command_in_progress = ct_cmd
                    stalled, stall_msg = self._update_stall_watchdog(
                        ct_cmd, now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                    )
                    if stalled:
                        abort_act = self.mission_abort_action or "STALL_FAULT"
                        return _ret(
                            "STOP", abort_act, dist_to_target, rem_err_ct, False, min_dist, False, stall_msg, abort_act
                        )
                    return _ret(ct_cmd, "CORNER_TURNING", dist_to_target, rem_err_ct, False, min_dist, False, ct_reason, stall_msg)

                # Inside of corner turn is blocked by wall/shelf (never bypass a genuinely blind
                # missing-ray angular gap!): nudge slightly forward (<=0.55m past corner) if clear,
                # or execute short validated reverse (<=0.50m) to open room for the 90-deg turn!
                ct_cr = ct_ev.coverage_result if ct_ev is not None else None
                ct_blocked_by_obs = bool(
                    ct_ev is not None
                    and (
                        ct_ev.evaluation == CandidateSafetyEvaluation.COLLISION
                        or (
                            ct_cr is not None
                            and ct_cr.occluded_count > 0
                            and ct_cr.angular_gap_count == 0
                            and ct_cr.missing_observation_count == 0
                        )
                    )
                )
                if ct_snapshot is not None and ct_blocked_by_obs:
                    u_x_ct = self._leg_plan["u_x"]
                    past_corner_m = (
                        (float(cart_pose["x"]) - float(self._leg_plan["corner_start_x"])) * u_x_ct[0]
                        + (float(cart_pose["y"]) - float(self._leg_plan["corner_start_y"])) * u_x_ct[1]
                    )
                    if past_corner_m < 0.55:
                        ct_fwd_ev: Optional[EvaluatedCandidate] = None
                        for ct_fwd_dist in (0.35, 0.22):
                            ct_fwd_traj = self._traj_generator.generate_straight_candidate(
                                Pose2D(0.0, 0.0, 0.0), distance_m=ct_fwd_dist
                            )
                            cand_ct_fwd = self._traj_generator.evaluate_candidate(
                                CandidatePathType.STRAIGHT_FORWARD,
                                ct_fwd_traj,
                                ct_snapshot,
                                margin=self.coverage_margin_m,
                                now_monotonic=scan_timestamp_monotonic,
                            )
                            if self._is_candidate_eligible(cand_ct_fwd):
                                ct_fwd_ev = cand_ct_fwd
                                break
                        if ct_fwd_ev is not None:
                            cov_info = self._cov_info_from_evaluated(ct_fwd_ev, "FULL_SWEPT_PATH")
                            self.command_in_progress = "MOVE_FORWARD"
                            stalled, stall_msg = self._update_stall_watchdog(
                                "MOVE_FORWARD", now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                            )
                            if stalled:
                                abort_act = self.mission_abort_action or "STALL_FAULT"
                                return _ret(
                                    "STOP", abort_act, dist_to_target, rem_err_ct, True, min_dist, False, stall_msg, abort_act
                                )
                            return _ret(
                                "MOVE_FORWARD",
                                "CORNER_CLEARING",
                                dist_to_target,
                                rem_err_ct,
                                True,
                                min_dist,
                                False,
                                f"Corner turn {ct_cmd} clipped inside corner; advancing 0.35m to clear turn.",
                                stall_msg,
                            )
                    if self.enable_reverse_navigation and not self._is_reverse_hw_blocked(now):
                        rev_disp_ct = self._begin_or_update_reverse_escape(cart_pose)
                        if rev_disp_ct < 0.50:
                            rev_ev_ct = self._evaluate_reverse_candidate(
                                ct_snapshot, now_monotonic=scan_timestamp_monotonic
                            )
                            if self._is_candidate_eligible(rev_ev_ct):
                                cov_info = self._cov_info_from_evaluated(rev_ev_ct, "FULL_REAR_SWEPT_PATH")
                                self.command_in_progress = "MOVE_BACKWARD"
                                stalled, stall_msg = self._update_stall_watchdog(
                                    "MOVE_BACKWARD", now, cart_pose, is_new_scan=not self.tracker.last_update_was_duplicate
                                )
                                if stalled:
                                    abort_act = self.mission_abort_action or "STALL_FAULT"
                                    return _ret(
                                        "STOP", abort_act, dist_to_target, rem_err_ct, True, min_dist, False, stall_msg, abort_act
                                    )
                                return _ret(
                                    "MOVE_BACKWARD",
                                    "REVERSING_VALIDATED",
                                    dist_to_target,
                                    rem_err_ct,
                                    True,
                                    min_dist,
                                    False,
                                    f"Backing slightly ({rev_disp_ct:.2f}m/0.50m) to open room for corner {ct_cmd}.",
                                    stall_msg,
                                )

                self.command_in_progress = "STOP"
                self._reset_stall_watchdog()
                ct_block_act = (
                    "UNKNOWN_SPACE_COVERAGE"
                    if (ct_ev is not None and ct_ev.evaluation == CandidateSafetyEvaluation.UNKNOWN_SPACE)
                    else ("PAUSED_AWAITING_CLEARANCE" if self.auto_resume_on_total_trap else "OBSTACLE_BLOCKED")
                )
                return _ret(
                    "STOP",
                    ct_block_act,
                    dist_to_target,
                    rem_err_ct,
                    True,
                    min_dist,
                    False,
                    ct_ev.reason if ct_ev is not None else ct_reason,
                )

        # ---------------------------------------------------------------------
        # 10. Temporary Bypass Lifecycle & Heading-Aligned Steering
        #     (Original MQTT destination `(target_x, target_y)` stays IMMUTABLE)
        # ---------------------------------------------------------------------
        orig_bearing_deg = math.degrees(
            math.atan2(target_y - cart_pose["y"], target_x - cart_pose["x"])
        )
        snapshot_step: Optional[LidarScanSnapshot] = None
        straight_eval: Optional[EvaluatedCandidate] = None
        virtual_local_pts: Tuple[Point2D, ...] = self._get_local_virtual_obstacles(cart_pose, now)
        # Keep grazing corner-only (`B`/`R`) ultrasonic points out of the straight-forward
        # collision check so corners trigger only a gentle <=10 deg nudge instead of a full
        # 0.80s bypass swerve, while still protecting turns against curving INTO the corner!
        straight_virtual_pts: Tuple[Point2D, ...] = (
            self._get_local_virtual_obstacles(cart_pose, now, include_corner_channels=False)
            if us_corner_nudge_cmd is not None
            else virtual_local_pts
        )

        if self.enforce_candidate_coverage:
            snapshot_step = self._build_aligned_snapshot(
                scan,
                scan_sequence=scan_sequence,
                now_monotonic=scan_timestamp_monotonic,
                virtual_local_points=virtual_local_pts,
            )
            snapshot_straight = (
                self._build_aligned_snapshot(
                    scan,
                    scan_sequence=scan_sequence,
                    now_monotonic=scan_timestamp_monotonic,
                    virtual_local_points=straight_virtual_pts,
                )
                if us_corner_nudge_cmd is not None
                else snapshot_step
            )
            # Clamp straight lookahead near the destination so a shelf/wall right behind the
            # target never triggers a false late detour, while quantizing to 0.05m steps so
            # CandidateCoverageValidator's static geometry cache achieves ~100% hit rate
            # near the goal (eliminating 150-350ms dt spikes that caused skipped LiDAR scans!).
            raw_straight_dist = min(
                self.straight_distance_m,
                max(0.16, dist_to_target - self.reach_tolerance + 0.02),
            )
            eff_straight_dist = (
                self.straight_distance_m
                if raw_straight_dist >= (self.straight_distance_m - 0.025)
                else max(0.16, round(raw_straight_dist * 20.0) / 20.0)
            )
            straight_traj = self._traj_generator.generate_straight_candidate(
                Pose2D(0.0, 0.0, 0.0),
                distance_m=eff_straight_dist,
            )
            straight_eval = self._traj_generator.evaluate_candidate(
                CandidatePathType.STRAIGHT_FORWARD,
                straight_traj,
                snapshot_straight,
                margin=self.coverage_margin_m,
                now_monotonic=scan_timestamp_monotonic,
            )

        # Hysteresis for validated LiDAR reverse escape (prevents 1-tick 2-6cm forward/reverse chatter):
        # - On 1st reverse (`deadend_trap_count <= 1`): back up `0.20m` (exiting early at `>= 0.18m`
        #   if straight-ahead OR a safe non-wall-diving turn opens).
        # - On repeated reverse in the same spot (`deadend_trap_count >= 2`, ORD_0241 fix):
        #   back up a clean `0.40m` so the `R = 0.55m` differential cart has full swing room to
        #   complete its inward turn in ONE shot instead of sawtooth-reversing 9 times! Still exits
        #   early once `>= 0.22m` if straight-ahead itself is genuinely open!
        if self.enable_corridor_bypass and self.lidar_reversing_active:
            rev_disp_hyst = self._begin_or_update_reverse_escape(cart_pose)
            max_rev_hyst = self._effective_max_reverse_m(emergency_moving_obs=False)
            min_hyst_m = min(max(0.20, self.deadend_reverse_target_m), max_rev_hyst)
            early_escape_opened = False
            # Anti-castor-whip guard (fixes ORD_0255 i=021..028 & ORD_0256 i=184..253):
            # On real hardware, long reverse runs whip the front swivel castor and spin the cart
            # +35..+51 deg away from the leg direction (pointing backward!). Abort reverse as soon
            # as heading worsens >= 20 deg from its reverse-start angle (after >= 0.08m backup).
            if (
                self.enable_global_path_planner
                and self.reverse_escape_start_theta is not None
                and rev_disp_hyst >= 0.08
            ):
                rev_psi_start = _angle_diff_deg(self.reverse_escape_start_theta, psi_ref_deg)
                castor_whip_deg = abs(psi_rel_deg) - abs(rev_psi_start)
                if castor_whip_deg >= 20.0 or (abs(psi_rel_deg) >= 68.0 and castor_whip_deg >= 10.0):
                    early_escape_opened = True
            allow_early_check = bool(
                (not early_escape_opened)
                and snapshot_step is not None
                and (
                    (
                        self.enable_global_path_planner
                        and rev_disp_hyst >= (0.22 if self.deadend_trap_count >= 2 else 0.14)
                    )
                    or (
                        (not self.enable_global_path_planner)
                        and rev_disp_hyst >= 0.18
                        and self.deadend_reverse_target_m <= 0.25
                    )
                )
            )
            if allow_early_check and snapshot_step is not None:
                if (
                    straight_eval is not None
                    and self._is_candidate_eligible(straight_eval)
                    and abs(psi_rel_deg) <= 65.0
                    and s_cur < (mline_len_m - 0.12)
                ):
                    early_escape_opened = True
                elif self.deadend_trap_count < 2:
                    alt_early, (ev_l_early, ev_r_early) = self._evaluate_turn_alternatives(
                        snapshot_step,
                        now_monotonic=scan_timestamp_monotonic,
                        orig_bearing_deg=orig_bearing_deg,
                        cart_theta_deg=float(cart_pose["theta"]),
                        preferred_turn_cmd=us_preferred_turn,
                        mline_heading_deg=psi_ref_deg,
                        mline_e_lat_m=e_lat,
                        mline_s_cur_m=s_cur,
                        mline_len_m=mline_len_m,
                    )
                    chosen_early = alt_early or self._pick_last_resort_safe_turn(
                        ev_l_early,
                        ev_r_early,
                        psi_rel_deg=psi_rel_deg,
                        e_lat=e_lat,
                        s_cur=s_cur,
                        mline_len_m=mline_len_m,
                        now_monotonic=scan_timestamp_monotonic,
                    )
                    if chosen_early is not None:
                        # Never exit reverse early straight into an outward wall-dive turn
                        # (fixes ORD_0241 i=064 `e_lat=+1.10m -> TURN_LEFT` into the +Y wall!)
                        outward_wall_dive = bool(
                            (chosen_early.path_type == CandidatePathType.CURVING_LEFT and e_lat >= 0.35)
                            or (chosen_early.path_type == CandidatePathType.CURVING_RIGHT and e_lat <= -0.35)
                        )
                        if not outward_wall_dive:
                            early_escape_opened = True
            if (
                (not early_escape_opened)
                and snapshot_step is not None
                and (not has_long_uncertainty)
                and (not self._is_reverse_hw_blocked(now))
                and rev_disp_hyst < min_hyst_m
                and rev_disp_hyst < max_rev_hyst
            ):
                rev_hyst = self._evaluate_reverse_candidate(
                    snapshot_step, now_monotonic=scan_timestamp_monotonic
                )
                if self._is_candidate_eligible(rev_hyst):
                    self.non_reverse_step_streak = 0
                    cov_info = self._cov_info_from_evaluated(rev_hyst, "FULL_REAR_SWEPT_PATH")
                    self.command_in_progress = "MOVE_BACKWARD"
                    stalled, stall_msg = self._update_stall_watchdog(
                        "MOVE_BACKWARD",
                        now,
                        cart_pose,
                        is_new_scan=not self.tracker.last_update_was_duplicate,
                    )
                    if stalled:
                        abort_act = self.mission_abort_action or "STALL_FAULT"
                        return _ret(
                            "STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act
                        )
                    return _ret(
                        "MOVE_BACKWARD",
                        "REVERSING_VALIDATED",
                        dist_to_target,
                        angle_err,
                        True,
                        min_dist,
                        False,
                        f"Continuing validated reverse clearance ({rev_disp_hyst:.2f}m/{min_hyst_m:.2f}m).",
                        stall_msg,
                    )
            self.lidar_reversing_active = False
            self.deadend_reverse_target_m = 0.20
            self.global_replan_requested = True

        # Clear temporary bypass waypoint / parallel lane as soon as LIVE LiDAR confirms
        # the initial start->goal M-Line (`y = 0`) and merge corridor are clear!
        hold_bypass_straight = False
        straight_is_clear_now = bool(
            straight_eval is not None and self._is_candidate_eligible(straight_eval)
        )
        # Global A* Live Replanning & Pure-Pursuit Carrot Extraction
        following_global_path = False
        global_carrot: Optional[Tuple[float, float]] = None
        if self.enable_global_path_planner and self._grid_planner is not None and self.initial_plan_ready:
            now_plan_t = scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now
            cx_g = float(cart_pose["x"])
            cy_g = float(cart_pose["y"])
            need_replan = bool(
                self.global_replan_requested
                or not self._grid_planner.active_path
                or self._grid_planner.distance_to_active_path(cx_g, cy_g) > self.global_off_path_replan_m
                or self._grid_planner.is_active_path_blocked_ahead(cx_g, cy_g, now_plan_t)
            )
            if need_replan:
                self._grid_planner.plan_path(
                    cx_g,
                    cy_g,
                    target_x,
                    target_y,
                    now_time=now_plan_t,
                    reach_tolerance_m=self.reach_tolerance,
                )
                self.global_replan_requested = False
            if self._grid_planner.active_path:
                # Dynamic Landing Flare lookahead: when approaching `y = 0` from an obstacle
                # bypass (`0.04m < |e_lat| < 0.16m` and angled inward toward `y = 0`), lengthen
                # Pure-Pursuit lookahead from 0.44m -> 0.82m so the cart counter-turns smoothly
                # back to `theta = 0 deg` BEFORE crossing `y = 0` (ZERO overturn!).
                returning_landing_flare = bool(
                    straight_is_clear_now
                    and 0.04 < abs(e_lat) < 0.16
                    and abs(psi_rel_deg) <= 25.0
                    and (mline_len_m - s_cur) > 0.35
                    and (
                        (e_lat > 0.0 and psi_rel_deg < -4.0)
                        or (e_lat < 0.0 and psi_rel_deg > 4.0)
                    )
                )
                eff_global_lookahead = (
                    max(self.global_lookahead_m, 0.82)
                    if returning_landing_flare
                    else self.global_lookahead_m
                )
                global_carrot = self._grid_planner.get_pure_pursuit_target(
                    cx_g,
                    cy_g,
                    lookahead_m=eff_global_lookahead,
                )
                if global_carrot is not None:
                    # Global A* already accounts for all LiDAR + Ultrasonic obstacles and M-Line return:
                    # clear any stale reactive bypass lane so Pure-Pursuit follows the shortest global path!
                    self.active_bypass_lane_offset_m = None
                    self.temporary_bypass_waypoint = None
                    following_global_path = True

        if following_global_path and global_carrot is not None:
            steer_x, steer_y = global_carrot
        elif self.enable_corridor_bypass:
            if self.active_bypass_lane_offset_m is not None:
                if self._can_merge_back_to_mline(
                    snapshot_step,
                    cart_pose,
                    s_cur,
                    mline_len_m,
                    u_fwd,
                    u_lat,
                    scan_timestamp_monotonic,
                    straight_is_clear=straight_is_clear_now,
                ):
                    self.active_bypass_lane_offset_m = None
                    self.temporary_bypass_waypoint = None
                    self.bypass_clear_s_m = 0.0
                else:
                    s_look_sync = min(mline_len_m, max(0.0, s_cur) + 0.55)
                    lane_wx = self.mline_start_x + s_look_sync * u_fwd[0] + self.active_bypass_lane_offset_m * u_lat[0]
                    lane_wy = self.mline_start_y + s_look_sync * u_fwd[1] + self.active_bypass_lane_offset_m * u_lat[1]
                    if self.temporary_bypass_waypoint is not None:
                        self.temporary_bypass_waypoint = TemporaryAlternativeWaypoint(
                            x=round(lane_wx, 4),
                            y=round(lane_wy, 4),
                            path_type=self.temporary_bypass_waypoint.path_type,
                            created_at_monotonic=self.temporary_bypass_waypoint.created_at_monotonic,
                            reach_radius_m=self.bypass_reach_radius_m,
                            max_lifetime_s=self.bypass_max_lifetime_s,
                        )
            else:
                self.temporary_bypass_waypoint = None

            if self.active_bypass_lane_offset_m is not None:
                # Phase 1 (Shift Out) & Phase 2 (Drive Parallel in Bypass Lane)
                s_look = min(mline_len_m, max(0.0, s_cur) + 0.55)
                steer_x = self.mline_start_x + s_look * u_fwd[0] + self.active_bypass_lane_offset_m * u_lat[0]
                steer_y = self.mline_start_y + s_look * u_fwd[1] + self.active_bypass_lane_offset_m * u_lat[1]
            elif abs(e_lat) >= 0.14 and (mline_len_m - s_cur) > 0.25:
                # Phase 3a (Prompt Return onto Initial M-Line `y = 0` immediately after obstacle):
                # Short lookahead (0.45m) cuts briskly back toward the initial straight path.
                s_look = min(mline_len_m, max(0.0, s_cur) + 0.45)
                steer_x = self.mline_start_x + s_look * u_fwd[0]
                steer_y = self.mline_start_y + s_look * u_fwd[1]
            elif abs(e_lat) > 0.05 and (mline_len_m - s_cur) > 0.25:
                # Phase 3b (Landing Flare onto `y = 0, theta = 0 deg` — ZERO overshoot):
                # Once within 14 cm of `y = 0`, lengthen lookahead to 0.85m so the cart smoothly
                # straightens its heading to 0 deg right as it lands on the initial path!
                s_look = min(mline_len_m, max(0.0, s_cur) + 0.85)
                steer_x = self.mline_start_x + s_look * u_fwd[0]
                steer_y = self.mline_start_y + s_look * u_fwd[1]
            else:
                steer_x = target_x
                steer_y = target_y
        else:
            if self.temporary_bypass_waypoint is not None:
                wp = self.temporary_bypass_waypoint
                dist_to_wp = math.hypot(wp.x - cart_pose["x"], wp.y - cart_pose["y"])
                wp_expired = (now - wp.created_at_monotonic) >= wp.max_lifetime_s
                orig_turn_err = _angle_diff_deg(orig_bearing_deg, float(cart_pose["theta"]))
                direct_clear = bool(
                    straight_eval is not None
                    and self._is_candidate_eligible(straight_eval)
                    and abs(orig_turn_err) <= 5.0
                )
                if wp_expired or direct_clear:
                    self.temporary_bypass_waypoint = None
                elif dist_to_wp <= wp.reach_radius_m:
                    # Before releasing the bypass waypoint to turn back toward destination,
                    # verify that the re-alignment turn is no longer blocked by the lateral obstacle!
                    can_realign = True
                    if snapshot_step is not None and abs(orig_turn_err) > self.angle_tolerance:
                        realign_dir = "left" if orig_turn_err > 0.0 else "right"
                        realign_ptype = (
                            CandidatePathType.CURVING_LEFT
                            if orig_turn_err > 0.0
                            else CandidatePathType.CURVING_RIGHT
                        )
                        realign_traj = self._traj_generator.generate_curving_candidate(
                            Pose2D(0.0, 0.0, 0.0),
                            direction=realign_dir,
                            turning_radius_m=self.turning_radius_m,
                            arc_length_m=self.turn_arc_length_m,
                        )
                        realign_ev = self._traj_generator.evaluate_candidate(
                            realign_ptype,
                            realign_traj,
                            snapshot_step,
                            margin=self.coverage_margin_m,
                            turning_radius_m=self.turning_radius_m,
                            now_monotonic=scan_timestamp_monotonic,
                        )
                        can_realign = self._is_candidate_eligible(realign_ev)
                    if can_realign:
                        self.temporary_bypass_waypoint = None
                    elif straight_eval is not None and self._is_candidate_eligible(straight_eval):
                        # Keep advancing straight along current bypass heading until clear of obstacle
                        hold_bypass_straight = True
                    else:
                        self.temporary_bypass_waypoint = None

            steer_x = (
                self.temporary_bypass_waypoint.x
                if self.temporary_bypass_waypoint is not None
                else target_x
            )
            steer_y = (
                self.temporary_bypass_waypoint.y
                if self.temporary_bypass_waypoint is not None
                else target_y
            )

        bypass_active = bool(
            self.temporary_bypass_waypoint is not None
            or self.active_bypass_lane_offset_m is not None
        )
        steer_bearing_deg = math.degrees(
            math.atan2(steer_y - cart_pose["y"], steer_x - cart_pose["x"])
        )
        steer_angle_err = _angle_diff_deg(steer_bearing_deg, float(cart_pose["theta"]))

        merging_back_to_mline = bool(
            following_global_path
            or (
                self.enable_corridor_bypass
                and (not bypass_active)
                and abs(e_lat) > 0.05
                and (mline_len_m - s_cur) > 0.25
            )
        )
        turn_exit_tol_deg = (
            6.0
            if merging_back_to_mline
            else (12.0 if (self.gentle_drift_steering and not bypass_active) else 8.0)
        )
        drift_entry_tol_deg = (
            min(self.angle_tolerance, 8.0)
            if merging_back_to_mline
            else self.angle_tolerance
        )

        # Update measured angular rate (deg/step) on fresh scans for PD lead damping
        cur_theta_deg = float(cart_pose["theta"])
        if self._last_steer_theta_deg is None or self.command_in_progress in ("IDLE", "STOP", "REACHED"):
            self._heading_rate_deg_per_step = 0.0
            self._last_steer_theta_deg = cur_theta_deg
            self._last_steer_scan_seq = scan_sequence
        elif scan_sequence is None or scan_sequence != self._last_steer_scan_seq:
            raw_dth = _angle_diff_deg(cur_theta_deg, self._last_steer_theta_deg)
            raw_dth = max(-15.0, min(15.0, raw_dth))
            if abs(raw_dth) < 0.4:
                self._heading_rate_deg_per_step = 0.0
            else:
                self._heading_rate_deg_per_step = (
                    0.65 * raw_dth + 0.35 * self._heading_rate_deg_per_step
                )
            self._last_steer_theta_deg = cur_theta_deg
            self._last_steer_scan_seq = scan_sequence

        # Predict heading ~1.15 scan steps ahead to absorb real motor rotational inertia
        # and eliminate overturn when straightening or returning to the original path!
        lead_theta_deg = cur_theta_deg + 1.15 * self._heading_rate_deg_per_step
        pred_steer_angle_err = _angle_diff_deg(steer_bearing_deg, lead_theta_deg)
        pred_psi_rel_deg = _angle_diff_deg(lead_theta_deg, psi_ref_deg)

        _th_rad_now = math.radians(cur_theta_deg)
        _fwd_step_x = float(cart_pose["x"]) + 0.25 * math.cos(_th_rad_now)
        _fwd_step_y = float(cart_pose["y"]) + 0.25 * math.sin(_th_rad_now)
        _fwd_next_dist = math.hypot(target_x - _fwd_step_x, target_y - _fwd_step_y)
        true_target_angle_err = _angle_diff_deg(orig_bearing_deg, cur_theta_deg)

        if hold_bypass_straight:
            planned_cmd = "MOVE_FORWARD"
            planned_action = "FOLLOWING_ALTERNATIVE_PATH"
        elif self.command_in_progress in ("TURN_LEFT", "TURN_RIGHT"):
            # PD lead early turn exit: release TURN_LEFT/TURN_RIGHT slightly early when
            # measured angular momentum is already carrying heading into target band (ZERO overturn!)
            turn_done_by_lead = bool(
                abs(steer_angle_err) <= turn_exit_tol_deg
                or (
                    self.command_in_progress == "TURN_LEFT"
                    and steer_angle_err > 0.0
                    and self._heading_rate_deg_per_step > 1.5
                    and pred_steer_angle_err <= turn_exit_tol_deg
                )
                or (
                    self.command_in_progress == "TURN_RIGHT"
                    and steer_angle_err < 0.0
                    and self._heading_rate_deg_per_step < -1.5
                    and pred_steer_angle_err >= -turn_exit_tol_deg
                )
            )
            if turn_done_by_lead:
                planned_cmd = "MOVE_FORWARD"
                planned_action = (
                    "FOLLOWING_ALTERNATIVE_PATH"
                    if bypass_active
                    else "DRIVING_FORWARD"
                )
            elif (
                self.gentle_drift_steering
                and (not bypass_active)
                and abs(steer_angle_err) <= 35.0
                and abs(psi_rel_deg) <= 30.0
                and s_cur < (mline_len_m - 0.20)
                and _fwd_next_dist < dist_to_target
                and self.consecutive_drift_turn_steps >= 2
                and straight_eval is not None
                and self._is_candidate_eligible(straight_eval)
            ):
                # Pulse-modulated gentle drift correction: after 2 short turn steps (~0.25s),
                # insert 1 forward stabilization step so ScanMatcher2D measures true heading
                # without over-cutting sharply into side walls — ONLY when advancing forward
                # actually approaches the target and stays before the finish plane!
                planned_cmd = "MOVE_FORWARD"
                planned_action = "DRIVING_FORWARD"
            else:
                planned_cmd = "TURN_LEFT" if steer_angle_err > 0 else "TURN_RIGHT"
                planned_action = "ALIGNING_HEADING"
        else:
            # When already coasting toward the desired heading, use lead error to avoid
            # starting an unnecessary turn that would overturn past the line.
            eff_entry_err = (
                pred_steer_angle_err
                if (
                    (steer_angle_err > 0.0 and self._heading_rate_deg_per_step > 1.5)
                    or (steer_angle_err < 0.0 and self._heading_rate_deg_per_step < -1.5)
                )
                else steer_angle_err
            )
            if abs(eff_entry_err) > drift_entry_tol_deg:
                planned_cmd = "TURN_LEFT" if steer_angle_err > 0 else "TURN_RIGHT"
                planned_action = "CORRECTING_DRIFT"
            else:
                planned_cmd = "MOVE_FORWARD"
                planned_action = (
                    "FOLLOWING_ALTERNATIVE_PATH"
                    if bypass_active
                    else "DRIVING_FORWARD"
                )

        # Active Obstacle-Bypass Commit Protection (fixes ORD_0199 i=18 / ORD_0200 i=20!):
        # For `corridor_avoid_commit_s` (0.80s) right after initiating a LEFT or RIGHT obstacle
        # bypass, while the cart has not yet cleared the obstacle laterally (`|e_lat| < 0.35m`),
        # FORBID Step 10 from prematurely turning BACK into the obstacle (e.g. through open gaps
        # between chair legs!). Hold `MOVE_FORWARD` (gliding cleanly past the obstacle) until
        # the commit window completes or `|e_lat| >= 0.35m`.
        now_commit_t = scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now
        if (
            self.enable_corridor_bypass
            and self.avoid_commit_cmd is not None
            and now_commit_t < self.avoid_commit_until
            and abs(e_lat) < 0.35
            and s_cur < (mline_len_m - 0.35)
            and straight_is_clear_now
        ):
            if self.avoid_commit_cmd == "TURN_LEFT" and planned_cmd == "TURN_RIGHT":
                planned_cmd = "MOVE_FORWARD"
                planned_action = "OBSTACLE_AVOIDING"
            elif self.avoid_commit_cmd == "TURN_RIGHT" and planned_cmd == "TURN_LEFT":
                planned_cmd = "MOVE_FORWARD"
                planned_action = "OBSTACLE_AVOIDING"

        # Gentle Corner-Only Ultrasonic Nudge (`B` = Left Corner, `R` = Right Corner):
        # When ONLY an outer corner sensor detects a grazing obstacle (7cm < d <= 15cm) while
        # front-center sensors (`F`, `L`) and straight LiDAR are clear, emit ONLY a tiny gentle
        # nudge capped at +/-10 deg (NO 0.80s full-turn commit, NO 0.30m bypass lane, NO A* detour).
        if (
            us_corner_nudge_cmd is not None
            and planned_cmd == "MOVE_FORWARD"
            and straight_is_clear_now
        ):
            if us_corner_nudge_cmd == "TURN_LEFT" and psi_rel_deg < 10.0 and pred_psi_rel_deg < 11.0:
                planned_cmd = "TURN_LEFT"
                planned_action = "OBSTACLE_AVOIDING"
            elif us_corner_nudge_cmd == "TURN_RIGHT" and psi_rel_deg > -10.0 and pred_psi_rel_deg > -11.0:
                planned_cmd = "TURN_RIGHT"
                planned_action = "OBSTACLE_AVOIDING"

        # Post-Corner-Turn Settle Guard (fixes ORD_0232 / ORD_0233 -117..-127 deg overturn!):
        # For 0.65s right after exiting CORNER_TURN into LEG_Y, if straight ahead along Y is clear,
        # forbid piling on extra same-direction turns while motor inertia finishes settling onto ±90 deg.
        if (
            self.active_leg_phase == "LEG_Y"
            and self._leg_plan is not None
            and now < float(self._leg_plan.get("leg_y_settle_until", 0.0))
            and straight_is_clear_now
            and planned_cmd == self._leg_plan.get("corner_turn_cmd")
            and abs(psi_rel_deg) <= 28.0
        ):
            planned_cmd = "MOVE_FORWARD"
            planned_action = "DRIVING_FORWARD"

        # Anti-Overturn Opposite-Turn Recovery:
        # 1. While still stepping out around an obstacle (`|e_lat| < 0.36m`), NEVER force an
        #    opposite turn straight back INTO the obstacle (fixes ORD_0199/0200/0201 chair clips!):
        #    instead, if heading reaches >= 26 deg outward, simply cap further outward turning
        #    into `MOVE_FORWARD` so the cart glides cleanly past the obstacle's outer edge.
        # 2. Once laterally clear of the obstacle (`|e_lat| >= 0.36m`) and still angled outward
        #    (`>= 14 deg`), counter-turn OPPOSITE (`TURN_RIGHT` after LEFT, `TURN_LEFT` after RIGHT)
        #    to level out and return cleanly onto `y = 0`!
        if (
            self.enable_corridor_bypass
            and straight_is_clear_now
            and s_cur < (mline_len_m - 0.35)
        ):
            overturned_left_far = bool(
                e_lat >= 0.36 and (psi_rel_deg >= 14.0 or pred_psi_rel_deg >= 18.0)
            )
            overturned_right_far = bool(
                e_lat <= -0.36 and (psi_rel_deg <= -14.0 or pred_psi_rel_deg <= -18.0)
            )
            cap_left_stepout = bool(
                planned_cmd == "TURN_LEFT"
                and e_lat >= 0.05
                and (psi_rel_deg >= 22.0 or pred_psi_rel_deg >= 25.0)
            )
            cap_right_stepout = bool(
                planned_cmd == "TURN_RIGHT"
                and e_lat <= -0.05
                and (psi_rel_deg <= -22.0 or pred_psi_rel_deg <= -25.0)
            )
            if overturned_left_far:
                planned_cmd = "TURN_RIGHT"
                planned_action = "ALIGNING_HEADING"
            elif overturned_right_far:
                planned_cmd = "TURN_LEFT"
                planned_action = "ALIGNING_HEADING"
            elif cap_left_stepout or cap_right_stepout:
                planned_cmd = "MOVE_FORWARD"
                planned_action = "OBSTACLE_AVOIDING"

        # Global A* Heading Cap (fixes ORD_0236 -152 deg outward overturn AND ORD_0243 i=295..304
        # where an uncapped inward return turn spun to +15.2 deg [+105 deg past -90 deg] and drove
        # backward toward the X=3m corner!):
        # - Outward turns capped at ±35 deg; inward return turns capped at ±45 deg.
        # - ONLY switches to MOVE_FORWARD when straight-ahead (0.72m or 0.35m) is verified clear!
        if (
            self.enable_corridor_bypass
            and following_global_path
            and s_cur < (mline_len_m - 0.35)
        ):
            outward_cap_hit = bool(
                (
                    planned_cmd == "TURN_LEFT"
                    and e_lat >= -0.05
                    and (psi_rel_deg >= 35.0 or pred_psi_rel_deg >= 38.0)
                )
                or (
                    planned_cmd == "TURN_RIGHT"
                    and e_lat <= 0.05
                    and (psi_rel_deg <= -35.0 or pred_psi_rel_deg <= -38.0)
                )
            )
            inward_overturn_hit = bool(
                (
                    planned_cmd == "TURN_LEFT"
                    and e_lat < -0.05
                    and (psi_rel_deg >= 45.0 or pred_psi_rel_deg >= 48.0)
                )
                or (
                    planned_cmd == "TURN_RIGHT"
                    and e_lat > 0.05
                    and (psi_rel_deg <= -45.0 or pred_psi_rel_deg <= -48.0)
                )
            )
            if outward_cap_hit or inward_overturn_hit:
                cap_fwd_clear = bool(straight_is_clear_now)
                if (not cap_fwd_clear) and snapshot_step is not None:
                    cap_short_traj = self._traj_generator.generate_straight_candidate(
                        Pose2D(0.0, 0.0, 0.0),
                        distance_m=min(self.straight_distance_m, 0.35),
                    )
                    cap_short_ev = self._traj_generator.evaluate_candidate(
                        CandidatePathType.STRAIGHT_FORWARD,
                        cap_short_traj,
                        snapshot_step,
                        margin=self.coverage_margin_m,
                        now_monotonic=scan_timestamp_monotonic,
                    )
                    cap_fwd_clear = self._is_candidate_eligible(cap_short_ev)
                if cap_fwd_clear:
                    planned_cmd = "MOVE_FORWARD"
                    planned_action = "OBSTACLE_AVOIDING"
                elif inward_overturn_hit and abs(psi_rel_deg) >= 55.0:
                    # Never spin past ±55..90 deg toward backward when straight is blocked (ORD_0256 i=198..203)
                    planned_cmd = "TURN_RIGHT" if psi_rel_deg > 0.0 else "TURN_LEFT"
                    planned_action = "ALIGNING_HEADING"

        # Hard inward heading recovery: if the cart is ever twisted backward (>85 deg
        # relative to BOTH the M-Line AND the target bearing while still before the goal plane)
        # or steeply outward in non-Global corridor mode, prioritize turning inward toward the M-Line!
        # (CRITICAL — ORD_0238 fix: in Global A* mode, NEVER fire this below 85 deg because
        # `is_twisted_outward_or_backward` disables MOVE_FORWARD substitution and triggers reverse loops!)
        is_twisted_outward_or_backward = bool(
            self.enable_corridor_bypass
            and (
                (
                    abs(psi_rel_deg) > 85.0
                    and abs(true_target_angle_err) > 85.0
                    and s_cur <= (mline_len_m - 0.10)
                )
                or (
                    (not following_global_path)
                    and (
                        (psi_rel_deg > (self.corridor_max_heading_deg + 5.0) and e_lat >= -0.05)
                        or (psi_rel_deg < -(self.corridor_max_heading_deg + 5.0) and e_lat <= 0.05)
                    )
                )
            )
        )
        if is_twisted_outward_or_backward:
            planned_cmd = "TURN_RIGHT" if psi_rel_deg > 0.0 else "TURN_LEFT"
            planned_action = "ALIGNING_HEADING"

        # Hard target-plane overshoot protection: if the cart has already reached or crossed
        # the target distance plane (`s_cur > mline_len_m + 0.05`) and moving straight ahead
        # would NOT reduce distance to `(target_x, target_y)`, never drive further past target!
        if (
            planned_cmd == "MOVE_FORWARD"
            and s_cur > (mline_len_m + 0.05)
            and _fwd_next_dist > (dist_to_target - 0.01)
        ):
            planned_cmd = "TURN_LEFT" if true_target_angle_err >= 0.0 else "TURN_RIGHT"
            planned_action = "ALIGNING_HEADING"
            self.global_replan_requested = True

        # ---------------------------------------------------------------------
        # 11. Smart Lookahead Obstacle Avoidance & Ray-Level Coverage Gate
        #     (Phase 1 & Phase 2 — All Safety Thresholds Unchanged)
        # ---------------------------------------------------------------------
        if (
            planned_cmd in ("TURN_LEFT", "TURN_RIGHT")
            and not self.enforce_candidate_coverage
            and not comp_info["is_complete"]
        ):
            self.command_in_progress = "STOP"
            self._reset_stall_watchdog()
            return _ret(
                "STOP",
                "WAITING_FOR_SENSORS",
                dist_to_target,
                angle_err,
                False,
                min_dist,
                False,
                f"Turning maneuver {planned_cmd} blocked: full 360-deg scan incomplete "
                f"({', '.join(comp_info['reasons'])}).",
            )

        # Early lookahead obstacle bypass: when STRAIGHT_FORWARD collides with (or is
        # shadowed/occluded behind) a measured obstacle in the 0.60m forward swept corridor
        # (with zero missing-ray angular gaps), immediately evaluate CURVING_LEFT / CURVING_RIGHT
        # and steer smoothly around it!
        if (
            self.enforce_candidate_coverage
            and planned_cmd == "MOVE_FORWARD"
            and straight_eval is not None
            and snapshot_step is not None
        ):
            fwd_mode = (
                f"FORWARD_ONLY_{self.straight_forward_coverage_half_angle_deg:.0f}DEG"
                if self.straight_forward_coverage_half_angle_deg is not None
                else "FULL_SWEPT_PATH"
            )
            straight_cr = straight_eval.coverage_result
            straight_occluded_by_obstacle = bool(
                straight_eval.evaluation == CandidateSafetyEvaluation.UNKNOWN_SPACE
                and straight_cr is not None
                and straight_cr.occluded_count > 0
                and straight_cr.angular_gap_count == 0
                and straight_cr.missing_observation_count == 0
            )
            if self._is_candidate_eligible(straight_eval):
                self.obstacle_block_start_time = None
                self.total_trap_pause_since = None
                self.reverse_escape_start_pose = None
                self.last_reverse_escape_disp_m = 0.0
                cov_info = self._cov_info_from_evaluated(straight_eval, fwd_mode)
            elif (
                straight_eval.evaluation == CandidateSafetyEvaluation.COLLISION
                or straight_occluded_by_obstacle
            ):
                pref_turn_s11 = (
                    ("TURN_LEFT" if steer_angle_err > 2.0 else "TURN_RIGHT")
                    if (following_global_path and abs(steer_angle_err) > 2.0)
                    else us_preferred_turn
                )
                best_alt, (ev_l, ev_r) = self._evaluate_turn_alternatives(
                    snapshot_step,
                    now_monotonic=scan_timestamp_monotonic,
                    orig_bearing_deg=steer_bearing_deg if following_global_path else orig_bearing_deg,
                    cart_theta_deg=float(cart_pose["theta"]),
                    preferred_turn_cmd=pref_turn_s11,
                    mline_heading_deg=psi_ref_deg,
                    mline_e_lat_m=e_lat,
                    mline_s_cur_m=s_cur,
                    mline_len_m=mline_len_m,
                )
                # Corridor leveling: while shifted laterally around an obstacle (either in a
                # corridor bypass lane OR in Global A* mode with |e_lat| >= 0.18m), a further
                # outward turn would drive toward the side wall, and a long 0.72m straight
                # lookahead can clip a distant wall even when 0.35m straight ahead is open.
                # If a verified short straight segment (0.35m) is collision-free, ray-covered,
                # advances toward the destination (or makes forward along-track progress on
                # LEG_X / LEG_Y well before the finish plane), glide straight past the obstacle
                # instead of dropping into MOVE_BACKWARD!
                short_fwd_ev: Optional[EvaluatedCandidate] = None
                fwd_progress_s11 = bool(
                    _fwd_next_dist <= (dist_to_target - 0.02)
                    or (
                        self.active_leg_phase == "LEG_X"
                        and s_cur < (mline_len_m - 0.15)
                        and math.cos(math.radians(psi_rel_deg)) >= 0.45
                    )
                    or (
                        self.active_leg_phase == "LEG_Y"
                        and s_cur < (mline_len_m - 0.35)
                        and math.cos(math.radians(psi_rel_deg)) >= 0.35
                    )
                )
                in_lateral_bypass_s11 = bool(
                    self.active_bypass_lane_offset_m is not None
                    or (
                        following_global_path
                        and abs(e_lat) >= 0.12
                        and s_cur < (mline_len_m - 0.25)
                        and fwd_progress_s11
                        and abs(e_lat + 0.25 * math.sin(math.radians(psi_rel_deg))) <= 1.15
                    )
                )
                if best_alt is None and self.enable_corridor_bypass:
                    astar_pref_s11 = (
                        ("TURN_LEFT" if steer_angle_err > 5.0 else "TURN_RIGHT")
                        if (following_global_path and abs(steer_angle_err) > 5.0)
                        else None
                    )
                    best_alt = self._pick_last_resort_safe_turn(
                        ev_l,
                        ev_r,
                        psi_rel_deg=psi_rel_deg,
                        e_lat=e_lat,
                        s_cur=s_cur,
                        mline_len_m=mline_len_m,
                        now_monotonic=scan_timestamp_monotonic,
                        preferred_astar_cmd=astar_pref_s11,
                    )
                if self.enable_corridor_bypass and in_lateral_bypass_s11:
                    best_is_outward = bool(
                        best_alt is not None
                        and (
                            (best_alt.path_type == CandidatePathType.CURVING_LEFT and psi_rel_deg > 5.0)
                            or (best_alt.path_type == CandidatePathType.CURVING_RIGHT and psi_rel_deg < -5.0)
                        )
                    )
                    if best_alt is None or best_is_outward:
                        short_dist_s11 = (
                            CORRIDOR_SHORT_STRAIGHT_M
                            if self.active_bypass_lane_offset_m is not None
                            else 0.35
                        )
                        short_traj = self._traj_generator.generate_straight_candidate(
                            Pose2D(0.0, 0.0, 0.0),
                            distance_m=min(self.straight_distance_m, short_dist_s11),
                        )
                        cand = self._traj_generator.evaluate_candidate(
                            CandidatePathType.STRAIGHT_FORWARD,
                            short_traj,
                            snapshot_step,
                            margin=self.coverage_margin_m,
                            now_monotonic=scan_timestamp_monotonic,
                        )
                        if self._is_candidate_eligible(cand):
                            short_fwd_ev = cand
                if short_fwd_ev is None and best_alt is None and self.enable_corridor_bypass and self.enable_global_path_planner:
                    # Necessary-only reverse guard (ORD_0246 / ORD_0247 / ORD_0255 / ORD_0256):
                    # CURVE AROUND OBSTACLES FIRST! Check verified 0.16m (~20 deg, ~3x single step)
                    # curved turns BEFORE ever advancing nose-first into an obstacle with 0.28m straight!
                    if self.turn_arc_length_m > 0.17:
                        snap_sh = (
                            snapshot_step.without_self_return_rays()
                            if self.filter_self_return_pins
                            else snapshot_step
                        )
                        tr_ls = self._turn_reverse_traj_generator.generate_curving_candidate(
                            Pose2D(0.0, 0.0, 0.0), direction="left", turning_radius_m=self.turning_radius_m, arc_length_m=0.16
                        )
                        tr_rs = self._turn_reverse_traj_generator.generate_curving_candidate(
                            Pose2D(0.0, 0.0, 0.0), direction="right", turning_radius_m=self.turning_radius_m, arc_length_m=0.16
                        )
                        ev_ls = self._turn_reverse_traj_generator.evaluate_candidate(
                            CandidatePathType.CURVING_LEFT, tr_ls, snap_sh, margin=self.coverage_margin_m,
                            turning_radius_m=self.turning_radius_m, now_monotonic=scan_timestamp_monotonic
                        )
                        ev_rs = self._turn_reverse_traj_generator.evaluate_candidate(
                            CandidatePathType.CURVING_RIGHT, tr_rs, snap_sh, margin=self.coverage_margin_m,
                            turning_radius_m=self.turning_radius_m, now_monotonic=scan_timestamp_monotonic
                        )
                        astar_pref_sh = (
                            ("TURN_LEFT" if steer_angle_err > 5.0 else "TURN_RIGHT")
                            if (following_global_path and abs(steer_angle_err) > 5.0)
                            else None
                        )
                        best_alt = self._pick_last_resort_safe_turn(
                            ev_ls,
                            ev_rs,
                            psi_rel_deg=psi_rel_deg,
                            e_lat=e_lat,
                            s_cur=s_cur,
                            mline_len_m=mline_len_m,
                            now_monotonic=scan_timestamp_monotonic,
                            preferred_astar_cmd=astar_pref_sh,
                        )
                    if (
                        best_alt is None
                        and s_cur < (mline_len_m - 0.15)
                        and fwd_progress_s11
                        and abs(e_lat + 0.25 * math.sin(math.radians(psi_rel_deg))) <= 1.15
                    ):
                        sh28_traj = self._traj_generator.generate_straight_candidate(
                            Pose2D(0.0, 0.0, 0.0),
                            distance_m=min(self.straight_distance_m, 0.28),
                        )
                        sh28_ev = self._traj_generator.evaluate_candidate(
                            CandidatePathType.STRAIGHT_FORWARD,
                            sh28_traj,
                            snapshot_step,
                            margin=self.coverage_margin_m,
                            now_monotonic=scan_timestamp_monotonic,
                        )
                        if self._is_candidate_eligible(sh28_ev):
                            short_fwd_ev = sh28_ev
                if short_fwd_ev is not None:
                    self.obstacle_block_start_time = None
                    self.total_trap_pause_since = None
                    planned_cmd = "MOVE_FORWARD"
                    planned_action = "FOLLOWING_ALTERNATIVE_PATH"
                    cov_info = self._cov_info_from_evaluated(short_fwd_ev, fwd_mode)
                    obstacle_reason = (
                        f"Bypass lane leveling: 0.60m lookahead limited ({straight_eval.reason[:60]}...); "
                        f"verified {CORRIDOR_SHORT_STRAIGHT_M:.2f}m straight segment clear, advancing "
                        f"toward destination ({target_x:.2f}, {target_y:.2f})."
                    )
                elif best_alt is not None:
                    self.obstacle_block_start_time = None
                    self.total_trap_pause_since = None
                    if not self.enable_corridor_bypass:
                        self.reverse_escape_start_pose = None
                        self.last_reverse_escape_disp_m = 0.0
                    self.global_replan_requested = True
                    if self.enable_corridor_bypass:
                        self._activate_corridor_bypass_lane(
                            best_alt, snapshot_step, cart_pose, target_x, target_y, now
                        )
                    elif (
                        self.temporary_bypass_waypoint is None
                        or self.temporary_bypass_waypoint.path_type != best_alt.path_type
                    ):
                        self.temporary_bypass_waypoint = self._create_bypass_waypoint_from_candidate(
                            best_alt, cart_pose, now
                        )
                    planned_cmd = (
                        "TURN_LEFT"
                        if best_alt.path_type == CandidatePathType.CURVING_LEFT
                        else "TURN_RIGHT"
                    )
                    self.avoid_cmd = planned_cmd
                    if self.enable_corridor_bypass and self.corridor_avoid_commit_s > 0.0:
                        self.avoid_commit_cmd = planned_cmd
                        self.avoid_commit_until = (
                            (scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now)
                            + self.corridor_avoid_commit_s
                        )
                    planned_action = "OBSTACLE_AVOIDING"
                    cov_info = self._cov_info_from_evaluated(best_alt, "FULL_SWEPT_PATH")
                    wp_str = (
                        f"({self.temporary_bypass_waypoint.x:.2f}, {self.temporary_bypass_waypoint.y:.2f})"
                        if self.temporary_bypass_waypoint is not None
                        else "M-Line direct return"
                    )
                    obstacle_reason = (
                        f"Forward swept path obstructed ({straight_eval.reason}); selected "
                        f"{best_alt.path_type.value} via {wp_str} "
                        f"preserving destination ({target_x:.2f}, {target_y:.2f})."
                    )
                else:
                    # Final-leg obstacle-adjacent finish arrival (fixes ORD_0242 LEG_Y & ORD_0253/0254/0255 SINGLE_LEG):
                    # If the cart is already within 0.25m of the destination plane while shifted
                    # laterally around an obstacle blocking the exact target point, mark TARGET_REACHED
                    # cleanly instead of looping in reverse or freezing at PAUSED_AWAITING_CLEARANCE!
                    final_leg_lat_tol = 1.00 if self.active_leg_phase == "LEG_Y" else 0.85
                    if (
                        (
                            self.active_leg_phase == "LEG_Y"
                            or (self.active_leg_phase == "SINGLE_LEG" and self.enable_global_path_planner and mline_len_m >= 0.80)
                        )
                        and s_cur >= (mline_len_m - 0.25)
                        and abs(e_lat) <= final_leg_lat_tol
                    ):
                        self.arrival_reached = True
                        self.command_in_progress = "REACHED"
                        self.obstacle_state = "IDLE"
                        self.active_bypass_lane_offset_m = None
                        self.temporary_bypass_waypoint = None
                        self._reset_stall_watchdog()
                        self.frozen_target_x = target_x
                        self.frozen_target_y = target_y
                        return _ret(
                            "REACHED",
                            "TARGET_REACHED",
                            dist_to_target,
                            angle_err,
                            True,
                            min_dist,
                            False,
                            f"{self.active_leg_phase} destination reached beside obstacle (s={s_cur:.2f}/{mline_len_m:.2f}m, e_lat={e_lat:+.2f}m).",
                        )
                    # Neither left nor right curve is safe & covered:
                    # Attempt validated short reverse if enabled (or if ultrasonic virtual obstacles block turns)
                    allow_rev = bool(
                        self.enable_reverse_navigation
                        or (self.enable_ultrasonic_reverse_escape and bool(virtual_local_pts))
                    )
                    if allow_rev and not self._is_reverse_hw_blocked(now):
                        rev_disp_s11 = self._begin_or_update_reverse_escape(cart_pose)
                        max_rev_s11 = self._effective_max_reverse_m(emergency_moving_obs=False)
                        if rev_disp_s11 < max_rev_s11:
                            rev_ev = self._evaluate_reverse_candidate(
                                snapshot_step, now_monotonic=scan_timestamp_monotonic
                            )
                            if self._is_candidate_eligible(rev_ev):
                                self.obstacle_block_start_time = None
                                self.total_trap_pause_since = None
                                self._register_reverse_trap(
                                    e_lat,
                                    s_cur,
                                    scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now,
                                    cart_pose=cart_pose,
                                )
                                self.lidar_reversing_active = self.enable_corridor_bypass
                                self.non_reverse_step_streak = 0
                                cov_info = self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
                                self.command_in_progress = "MOVE_BACKWARD"
                                rev_tag = (
                                    "ULTRASONIC_REVERSING"
                                    if bool(virtual_local_pts) and not self.enable_reverse_navigation
                                    else "REVERSING_VALIDATED"
                                )
                                stalled, stall_msg = self._update_stall_watchdog(
                                    "MOVE_BACKWARD",
                                    now,
                                    cart_pose,
                                    is_new_scan=not self.tracker.last_update_was_duplicate,
                                )
                                if stalled:
                                    abort_act = self.mission_abort_action or "STALL_FAULT"
                                    return _ret(
                                        "STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act
                                    )
                                return _ret(
                                    "MOVE_BACKWARD",
                                    rev_tag,
                                    dist_to_target,
                                    angle_err,
                                    True,
                                    min_dist,
                                    False,
                                    rev_ev.reason,
                                    stall_msg,
                                )

                    both_unknown = bool(
                        not comp_info["is_complete"]
                        or (
                            ev_l.evaluation == CandidateSafetyEvaluation.UNKNOWN_SPACE
                            and ev_r.evaluation == CandidateSafetyEvaluation.UNKNOWN_SPACE
                        )
                    )
                    if both_unknown:
                        # Preserve UNKNOWN_SPACE_COVERAGE when side sectors lack observation
                        cov_info = self._evaluate_candidate_coverage(
                            "MOVE_FORWARD",
                            scan,
                            scan_sequence=scan_sequence,
                            now_monotonic=scan_timestamp_monotonic,
                        )
                        self.command_in_progress = "STOP"
                        self._reset_stall_watchdog()
                        return _ret(
                            "STOP",
                            "UNKNOWN_SPACE_COVERAGE",
                            dist_to_target,
                            angle_err,
                            True,
                            min_dist,
                            False,
                            cov_info["reason"],
                        )

                    if self.obstacle_block_start_time is None:
                        self.obstacle_block_start_time = now
                    blocked_dur = now - self.obstacle_block_start_time
                    cov_info = self._cov_info_from_evaluated(straight_eval, fwd_mode)
                    self.command_in_progress = "STOP"
                    self._reset_stall_watchdog()

                    if self.auto_resume_on_total_trap:
                        if self.total_trap_pause_since is None:
                            self.total_trap_pause_since = now
                        # If trapped solely by remembered virtual ultrasonic obstacles while live
                        # ultrasonic is now completely clear (> 45cm) for >= 2.0s (e.g. a person
                        # walked away in a narrow corridor), clear virtual memory so cart auto-resumes!
                        ch_stat_live = us_info.get("channel_status", {})
                        us_live_clear = True
                        if isinstance(us_data, dict):
                            for ch_k in FRONT_ULTRASONIC_SENSOR_MOUNTS:
                                if (
                                    ch_stat_live.get(ch_k) == "VALID"
                                    and isinstance(us_data.get(ch_k), (int, float))
                                    and float(us_data[ch_k]) <= self._channel_avoid_threshold_cm(ch_k)
                                ):
                                    us_live_clear = False
                                    break
                        if (
                            bool(virtual_local_pts)
                            and us_live_clear
                            and (now - self.total_trap_pause_since) >= 2.0
                        ):
                            self.virtual_obstacles = []
                            self.total_trap_pause_since = None
                            self.obstacle_block_start_time = None
                        return _ret(
                            "STOP",
                            "PAUSED_AWAITING_CLEARANCE",
                            dist_to_target,
                            angle_err,
                            True,
                            min_dist,
                            False,
                            f"All paths temporarily blocked; safely paused for auto-resume ({blocked_dur:.1f}s).",
                        )

                    if blocked_dur >= self.max_obstacle_block_duration_s:
                        self.mission_aborted = True
                        self.mission_abort_action = "OBSTACLE_BLOCKED_FAULT"
                        self.abort_reason = (
                            f"All forward and turning trajectories blocked by obstacles for "
                            f"{blocked_dur:.1f}s (>= {self.max_obstacle_block_duration_s:.1f}s limit)."
                        )
                        return _ret(
                            "STOP",
                            "OBSTACLE_BLOCKED_FAULT",
                            dist_to_target,
                            angle_err,
                            True,
                            min_dist,
                            False,
                            self.abort_reason,
                        )
                    return _ret(
                        "STOP",
                        "OBSTACLE_BLOCKED",
                        dist_to_target,
                        angle_err,
                        True,
                        min_dist,
                        False,
                        "Forward path obstructed and both left/right curved trajectories are blocked.",
                    )
            else:
                # Pure UNKNOWN_SPACE / INVALID_CONFIGURATION on forward corridor (e.g. >10 deg gap)
                cov_info = self._cov_info_from_evaluated(straight_eval, fwd_mode)
                self.command_in_progress = "STOP"
                self._reset_stall_watchdog()
                return _ret(
                    "STOP",
                    "UNKNOWN_SPACE_COVERAGE",
                    dist_to_target,
                    angle_err,
                    False,
                    min_dist,
                    False,
                    cov_info["reason"],
                )
        else:
            self.obstacle_block_start_time = None
            cov_info = self._evaluate_candidate_coverage(
                planned_cmd,
                scan,
                scan_sequence=scan_sequence,
                now_monotonic=scan_timestamp_monotonic,
            )
            # Protect active turns (`TURN_LEFT` / `TURN_RIGHT`) from curving into a LiDAR wall
            # or ultrasonic virtual obstacle; when blocked by a physical wall/obstacle (including
            # wall ray-occlusion with zero missing-ray gaps), evaluate safe alternatives or
            # <=50cm validated reverse escape BEFORE giving up!
            handled_turn_escape = False
            if (
                self.enforce_candidate_coverage
                and planned_cmd in ("TURN_LEFT", "TURN_RIGHT")
                and snapshot_step is not None
                and (bool(virtual_local_pts) or self.enable_reverse_navigation)
            ):
                snap_turn_check = (
                    snapshot_step.without_self_return_rays()
                    if self.filter_self_return_pins
                    else snapshot_step
                )
                turn_dir = "left" if planned_cmd == "TURN_LEFT" else "right"
                turn_ptype = (
                    CandidatePathType.CURVING_LEFT
                    if planned_cmd == "TURN_LEFT"
                    else CandidatePathType.CURVING_RIGHT
                )
                turn_traj = self._turn_reverse_traj_generator.generate_curving_candidate(
                    Pose2D(0.0, 0.0, 0.0),
                    direction=turn_dir,
                    turning_radius_m=self.turning_radius_m,
                    arc_length_m=self.turn_arc_length_m,
                )
                turn_ev = self._turn_reverse_traj_generator.evaluate_candidate(
                    turn_ptype,
                    turn_traj,
                    snap_turn_check,
                    margin=self.coverage_margin_m,
                    turning_radius_m=self.turning_radius_m,
                    now_monotonic=scan_timestamp_monotonic,
                )
                t_cr = turn_ev.coverage_result
                turn_blocked_by_wall_or_obs = bool(
                    turn_ev.evaluation == CandidateSafetyEvaluation.COLLISION
                    or (
                        t_cr is not None
                        and t_cr.occluded_count > 0
                        and t_cr.angular_gap_count == 0
                        and t_cr.missing_observation_count == 0
                    )
                )
                if not self._is_candidate_eligible(turn_ev) and turn_blocked_by_wall_or_obs:
                    handled_turn_escape = True
                    leveling_inward_blocked = bool(
                        self.enable_corridor_bypass
                        and (
                            (
                                self.active_bypass_lane_offset_m is not None
                                and (
                                    (planned_cmd == "TURN_RIGHT" and self.active_bypass_lane_offset_m > 0.0 and psi_rel_deg > 8.0)
                                    or (planned_cmd == "TURN_LEFT" and self.active_bypass_lane_offset_m < 0.0 and psi_rel_deg < -8.0)
                                )
                            )
                            or (
                                following_global_path
                                and s_cur < (mline_len_m - 0.15)
                                and (
                                    (planned_cmd == "TURN_RIGHT" and e_lat >= 0.12 and psi_rel_deg > 4.0)
                                    or (planned_cmd == "TURN_LEFT" and e_lat <= -0.12 and psi_rel_deg < -4.0)
                                    or (planned_cmd == "TURN_LEFT" and e_lat >= 0.12 and psi_rel_deg < -10.0)
                                    or (planned_cmd == "TURN_RIGHT" and e_lat <= -0.12 and psi_rel_deg > 10.0)
                                )
                            )
                        )
                    )
                    short_sub_eval: Optional[EvaluatedCandidate] = None
                    if leveling_inward_blocked and (straight_eval is None or not self._is_candidate_eligible(straight_eval)):
                        short_sub_dist = (
                            CORRIDOR_SHORT_STRAIGHT_M
                            if self.active_bypass_lane_offset_m is not None
                            else 0.35
                        )
                        st_short_traj = self._traj_generator.generate_straight_candidate(
                            Pose2D(0.0, 0.0, 0.0),
                            distance_m=min(self.straight_distance_m, short_sub_dist),
                        )
                        cand_s = self._traj_generator.evaluate_candidate(
                            CandidatePathType.STRAIGHT_FORWARD,
                            st_short_traj,
                            snapshot_step,
                            margin=self.coverage_margin_m,
                            now_monotonic=scan_timestamp_monotonic,
                        )
                        if self._is_candidate_eligible(cand_s):
                            short_sub_eval = cand_s
                    active_sub_eval = straight_eval if (straight_eval is not None and self._is_candidate_eligible(straight_eval)) else short_sub_eval
                    # When substituting MOVE_FORWARD for a COLLISION-blocked turn (ORD_0174 fix):
                    # 1. Require a full >= 0.45m clear forward swept check (never accept a shrunken
                    #    near-goal 0.26m check that misses an obstacle 28cm ahead of the bumper!).
                    # 2. NEVER drive MOVE_FORWARD further away from the M-Line when already off-path
                    #    and angled outward (e.g. y = -0.23m, theta = -14.5 deg in ORD_0174!).
                    sub_straight_clear_45cm = True
                    if (
                        active_sub_eval is not None
                        and (not leveling_inward_blocked)
                        and dist_to_target > (self.reach_tolerance + 0.10)
                        and snapshot_step is not None
                        and eff_straight_dist < 0.45
                    ):
                        st_safe_traj = self._traj_generator.generate_straight_candidate(
                            Pose2D(0.0, 0.0, 0.0),
                            distance_m=min(self.straight_distance_m, 0.45),
                        )
                        st_safe_ev = self._traj_generator.evaluate_candidate(
                            CandidatePathType.STRAIGHT_FORWARD,
                            st_safe_traj,
                            snapshot_step,
                            margin=self.coverage_margin_m,
                            now_monotonic=scan_timestamp_monotonic,
                        )
                        sub_straight_clear_45cm = self._is_candidate_eligible(st_safe_ev)
                    angled_outward_off_mline = bool(
                        self.enable_corridor_bypass
                        and (not leveling_inward_blocked)
                        and (not following_global_path)
                        and (
                            (e_lat < -0.12 and psi_rel_deg < -5.0)
                            or (e_lat > 0.12 and psi_rel_deg > 5.0)
                        )
                    )
                    # Universal hard anti-overshoot invariants for blocked-turn forward substitution
                    # (active ALWAYS, including Global A* mode — fixes ORD_0178 & ORD_0182 runaway!):
                    # 1. Forward step MUST meaningfully reduce Euclidean distance to `(target_x, target_y)`,
                    #    OR on intermediate `LEG_X` (approaching the corner line while laterally shifted
                    #    around an obstacle near the corner, e.g. ORD_0237 i=98/132), make positive
                    #    along-track progress toward `mline_len_m` without crossing the corner plane.
                    # 2. NEVER substitute MOVE_FORWARD across/past the target distance plane (`s_cur >= mline_len - 0.12`).
                    # 3. NEVER drive further outward once already >= 0.95m/1.15m off the M-Line.
                    sub_advances_to_target = bool(
                        _fwd_next_dist <= (dist_to_target - 0.02)
                        or (
                            self.active_leg_phase == "LEG_X"
                            and s_cur < (mline_len_m - 0.12)
                            and math.cos(math.radians(psi_rel_deg)) >= 0.45
                        )
                        or (
                            self.active_leg_phase == "LEG_Y"
                            and s_cur < (mline_len_m - 0.35)
                            and math.cos(math.radians(psi_rel_deg)) >= 0.35
                            and abs(e_lat + 0.25 * math.sin(math.radians(psi_rel_deg))) <= 1.10
                        )
                    )
                    sub_overshoots_finish_plane = bool(
                        s_cur >= (mline_len_m - 0.12)
                        and math.cos(math.radians(psi_rel_deg)) > 0.05
                    )
                    sub_far_outward_off_mline = bool(
                        abs(e_lat + 0.25 * math.sin(math.radians(psi_rel_deg))) > 1.15
                        or (
                            (not leveling_inward_blocked)
                            and (
                                (e_lat < -0.95 and psi_rel_deg < -10.0)
                                or (e_lat > 0.95 and psi_rel_deg > 10.0)
                            )
                        )
                    )
                    allow_straight_sub = bool(
                        active_sub_eval is not None
                        and sub_straight_clear_45cm
                        and self.command_in_progress != "MOVE_BACKWARD"
                        and sub_advances_to_target
                        and (not sub_overshoots_finish_plane)
                        and (not sub_far_outward_off_mline)
                        and (not angled_outward_off_mline)
                        and not is_twisted_outward_or_backward
                        and (
                            not self.enable_corridor_bypass
                            or (
                                (
                                    abs(true_target_angle_err) <= 75.0
                                    if following_global_path
                                    else abs(psi_rel_deg) <= self.corridor_max_heading_deg
                                )
                                and (
                                    following_global_path
                                    or abs(e_lat + 0.30 * math.sin(math.radians(psi_rel_deg)))
                                    <= self.corridor_max_offset_m
                                )
                                and (
                                    self.active_bypass_lane_offset_m is None
                                    or abs(steer_angle_err) <= 12.0
                                    or leveling_inward_blocked
                                )
                            )
                        )
                    )
                    if allow_straight_sub and active_sub_eval is not None:
                        planned_cmd = "MOVE_FORWARD"
                        planned_action = "FOLLOWING_ALTERNATIVE_PATH" if leveling_inward_blocked else "OBSTACLE_AVOIDING"
                        fwd_mode = (
                            f"FORWARD_ONLY_{self.straight_forward_coverage_half_angle_deg:.0f}DEG"
                            if self.straight_forward_coverage_half_angle_deg is not None
                            else "FULL_SWEPT_PATH"
                        )
                        cov_info = self._cov_info_from_evaluated(active_sub_eval, fwd_mode)
                    else:
                        self.global_replan_requested = True
                        best_alt, (ev_l_t, ev_r_t) = self._evaluate_turn_alternatives(
                            snapshot_step,
                            now_monotonic=scan_timestamp_monotonic,
                            orig_bearing_deg=orig_bearing_deg,
                            cart_theta_deg=float(cart_pose["theta"]),
                            preferred_turn_cmd=us_preferred_turn,
                            mline_heading_deg=psi_ref_deg,
                            mline_e_lat_m=e_lat,
                            mline_s_cur_m=s_cur,
                            mline_len_m=mline_len_m,
                        )
                        # Necessary-Only Reverse Guard (fixes ORD_0186 / ORD_0188 / ORD_0203 / ORD_0205 / ORD_0242!):
                        # If both turns are unavailable and the long 0.72m straight sweep clipped a
                        # further obstacle, verify whether a 0.35m straight segment is 100% SAFE_CLEAR
                        # and advances toward target BEFORE ever dropping into MOVE_BACKWARD!
                        if (
                            best_alt is None
                            and active_sub_eval is None
                            and self.enable_corridor_bypass
                            and self.enable_global_path_planner
                            and self.command_in_progress != "MOVE_BACKWARD"
                            and sub_advances_to_target
                            and (not sub_overshoots_finish_plane)
                            and (not is_twisted_outward_or_backward)
                            and snapshot_step is not None
                        ):
                            st_nr_traj = self._traj_generator.generate_straight_candidate(
                                Pose2D(0.0, 0.0, 0.0),
                                distance_m=min(self.straight_distance_m, 0.35),
                            )
                            st_nr_ev = self._traj_generator.evaluate_candidate(
                                CandidatePathType.STRAIGHT_FORWARD,
                                st_nr_traj,
                                snapshot_step,
                                margin=self.coverage_margin_m,
                                now_monotonic=scan_timestamp_monotonic,
                            )
                            if self._is_candidate_eligible(st_nr_ev):
                                active_sub_eval = st_nr_ev
                                sub_straight_clear_45cm = True
                        safe_forward_instead_of_reverse = bool(
                            best_alt is None
                            and active_sub_eval is not None
                            and sub_straight_clear_45cm
                            and self.command_in_progress != "MOVE_BACKWARD"
                            and sub_advances_to_target
                            and (not sub_overshoots_finish_plane)
                            and (not is_twisted_outward_or_backward)
                            and abs(e_lat + 0.25 * math.sin(math.radians(psi_rel_deg))) <= 1.15
                        )
                        if best_alt is None and (not safe_forward_instead_of_reverse) and self.enable_corridor_bypass:
                            astar_pref_s11t = (
                                ("TURN_LEFT" if steer_angle_err > 5.0 else "TURN_RIGHT")
                                if (following_global_path and abs(steer_angle_err) > 5.0)
                                else None
                            )
                            best_alt = self._pick_last_resort_safe_turn(
                                ev_l_t,
                                ev_r_t,
                                psi_rel_deg=psi_rel_deg,
                                e_lat=e_lat,
                                s_cur=s_cur,
                                mline_len_m=mline_len_m,
                                now_monotonic=scan_timestamp_monotonic,
                                preferred_astar_cmd=astar_pref_s11t,
                            )
                        has_open_nonbackward_full_turn = False
                        for _cand_nb in (ev_l_t, ev_r_t):
                            if not self._is_candidate_eligible(_cand_nb):
                                continue
                            _nb_dth = math.degrees(_cand_nb.trajectory[-1].theta) if _cand_nb.trajectory else 0.0
                            _nb_end_rel = _angle_diff_deg(float(cart_pose["theta"]) + _nb_dth, psi_ref_deg)
                            if abs(_nb_end_rel) < 105.0:
                                has_open_nonbackward_full_turn = True
                                break
                        if (
                            best_alt is None
                            and (not safe_forward_instead_of_reverse)
                            and (not has_open_nonbackward_full_turn)
                            and self.enable_corridor_bypass
                            and self.enable_global_path_planner
                            and self.turn_arc_length_m > 0.17
                        ):
                            # Tight-gap short-arc turn verification (fixes ORD_0247 i=050..173 120-cycle
                            # freeze on 52 tail-end occluded samples!): if the full arc tail grazed an
                            # obstacle 60cm away, check whether a verified 0.16m (~20 deg, ~3x 1 step)
                            # arc is 100% SAFE_CLEAR BEFORE dropping to MOVE_BACKWARD or PAUSED!
                            tr_pl_sh = self._turn_reverse_traj_generator.generate_curving_candidate(
                                Pose2D(0.0, 0.0, 0.0),
                                direction=turn_dir,
                                turning_radius_m=self.turning_radius_m,
                                arc_length_m=0.16,
                            )
                            ev_pl_sh = self._turn_reverse_traj_generator.evaluate_candidate(
                                turn_ptype,
                                tr_pl_sh,
                                snap_turn_check,
                                margin=self.coverage_margin_m,
                                turning_radius_m=self.turning_radius_m,
                                now_monotonic=scan_timestamp_monotonic,
                            )
                            if self._is_candidate_eligible(ev_pl_sh):
                                best_alt = ev_pl_sh
                        if safe_forward_instead_of_reverse and active_sub_eval is not None:
                            planned_cmd = "MOVE_FORWARD"
                            planned_action = "OBSTACLE_AVOIDING"
                            fwd_mode = (
                                f"FORWARD_ONLY_{self.straight_forward_coverage_half_angle_deg:.0f}DEG"
                                if self.straight_forward_coverage_half_angle_deg is not None
                                else "FULL_SWEPT_PATH"
                            )
                            cov_info = self._cov_info_from_evaluated(active_sub_eval, fwd_mode)
                        elif best_alt is not None:
                            self.reverse_escape_start_pose = None
                            self.last_reverse_escape_disp_m = 0.0
                            if not self.enable_corridor_bypass:
                                self.reverse_escape_start_pose = None
                                self.last_reverse_escape_disp_m = 0.0
                            self.global_replan_requested = True
                            if self.enable_corridor_bypass:
                                self._activate_corridor_bypass_lane(
                                    best_alt, snapshot_step, cart_pose, target_x, target_y, now
                                )
                            else:
                                self.temporary_bypass_waypoint = self._create_bypass_waypoint_from_candidate(
                                    best_alt, cart_pose, now
                                )
                            planned_cmd = (
                                "TURN_LEFT"
                                if best_alt.path_type == CandidatePathType.CURVING_LEFT
                                else "TURN_RIGHT"
                            )
                            self.avoid_cmd = planned_cmd
                            if self.enable_corridor_bypass and self.corridor_avoid_commit_s > 0.0:
                                self.avoid_commit_cmd = planned_cmd
                                self.avoid_commit_until = (
                                    (scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now)
                                    + self.corridor_avoid_commit_s
                                )
                            planned_action = "OBSTACLE_AVOIDING"
                            cov_info = self._cov_info_from_evaluated(best_alt, "FULL_SWEPT_PATH")
                        else:
                            # Final-leg obstacle-adjacent finish arrival (fixes ORD_0241/0242 LEG_Y & ORD_0253/0254/0255 SINGLE_LEG):
                            # If already within 0.25m of the destination plane and inward approach to
                            # the exact target point is blocked by an obstacle, stop cleanly as TARGET_REACHED!
                            final_leg_lat_tol_t = 1.00 if self.active_leg_phase == "LEG_Y" else 0.85
                            if (
                                (
                                    self.active_leg_phase == "LEG_Y"
                                    or (self.active_leg_phase == "SINGLE_LEG" and self.enable_global_path_planner and mline_len_m >= 0.80)
                                )
                                and s_cur >= (mline_len_m - 0.25)
                                and abs(e_lat) <= final_leg_lat_tol_t
                            ):
                                self.arrival_reached = True
                                self.command_in_progress = "REACHED"
                                self.obstacle_state = "IDLE"
                                self.active_bypass_lane_offset_m = None
                                self.temporary_bypass_waypoint = None
                                self._reset_stall_watchdog()
                                self.frozen_target_x = target_x
                                self.frozen_target_y = target_y
                                return _ret(
                                    "REACHED",
                                    "TARGET_REACHED",
                                    dist_to_target,
                                    angle_err,
                                    True,
                                    min_dist,
                                    False,
                                    f"{self.active_leg_phase} destination reached beside obstacle (s={s_cur:.2f}/{mline_len_m:.2f}m, e_lat={e_lat:+.2f}m).",
                                )
                            # Neither turn nor straight is clear -> attempt capped validated reverse escape!
                            if (
                                (self.enable_reverse_navigation or self.enable_ultrasonic_reverse_escape)
                                and not self._is_reverse_hw_blocked(now)
                            ):
                                rev_disp_s11t = self._begin_or_update_reverse_escape(cart_pose)
                                max_rev_s11t = self._effective_max_reverse_m(emergency_moving_obs=False)
                                if rev_disp_s11t < max_rev_s11t:
                                    rev_ev = self._evaluate_reverse_candidate(
                                        snapshot_step, now_monotonic=scan_timestamp_monotonic
                                    )
                                    if self._is_candidate_eligible(rev_ev):
                                        self.consecutive_drift_turn_steps = 0
                                        self._register_reverse_trap(
                                            e_lat,
                                            s_cur,
                                            scan_timestamp_monotonic if scan_timestamp_monotonic is not None else now,
                                            cart_pose=cart_pose,
                                        )
                                        self.lidar_reversing_active = self.enable_corridor_bypass
                                        self.non_reverse_step_streak = 0
                                        cov_info = self._cov_info_from_evaluated(rev_ev, "FULL_REAR_SWEPT_PATH")
                                        self.command_in_progress = "MOVE_BACKWARD"
                                        stalled, stall_msg = self._update_stall_watchdog(
                                            "MOVE_BACKWARD",
                                            now,
                                            cart_pose,
                                            is_new_scan=not self.tracker.last_update_was_duplicate,
                                        )
                                        if stalled:
                                            abort_act = self.mission_abort_action or "STALL_FAULT"
                                            return _ret(
                                                "STOP", abort_act, dist_to_target, angle_err, True, min_dist, False, stall_msg, abort_act
                                            )
                                        return _ret(
                                            "MOVE_BACKWARD",
                                            "REVERSING_VALIDATED",
                                            dist_to_target,
                                            angle_err,
                                            True,
                                            min_dist,
                                            False,
                                            f"Backing away from wall/obstacle ({rev_disp_s11t:.2f}m/{max_rev_s11t:.2f}m) to clear turn.",
                                            stall_msg,
                                        )
                            # Last-resort unfreeze guard (fixes ORD_0205 i=84..108 & ORD_0256 i=254..327 permanent STOP):
                            # If reverse is blocked/capped and we are about to freeze at STOP, check
                            # if an evaluated curved turn (`ev_l_t` / `ev_r_t`, or 0.16m short-arc when
                            # twisted backward) is physically SAFE_CLEAR. Prefer turning back toward
                            # `psi_ref_deg`, falling back to any verified open turn over freezing forever!
                            unfreeze_cand: Optional[EvaluatedCandidate] = None
                            if (
                                self.enable_corridor_bypass
                                and abs(e_lat) <= 1.25
                            ):
                                if abs(psi_rel_deg) < 75.0:
                                    unfreeze_order = (
                                        (ev_r_t, ev_l_t)
                                        if (e_lat > 0.15 or psi_rel_deg > 10.0)
                                        else (ev_l_t, ev_r_t)
                                    )
                                    for cand_u in unfreeze_order:
                                        if not self._is_candidate_eligible(cand_u):
                                            continue
                                        u_dth = math.degrees(cand_u.trajectory[-1].theta) if cand_u.trajectory else 0.0
                                        u_end_rel = _angle_diff_deg(float(cart_pose["theta"]) + u_dth, psi_ref_deg)
                                        if abs(u_end_rel) < 115.0:
                                            unfreeze_cand = cand_u
                                            break
                                elif self.enable_global_path_planner:
                                    # Cart was twisted >= 75 deg (e.g. castor whip in ORD_0256 i=254..327):
                                    # prefer turning back toward psi_ref_deg first, then either verified turn
                                    # (full arc or 0.16m short arc) so we NEVER freeze in a corner forever!
                                    prefer_right_back = bool(psi_rel_deg > 0.0)
                                    back_order = (ev_r_t, ev_l_t) if prefer_right_back else (ev_l_t, ev_r_t)
                                    for cand_u in back_order:
                                        if self._is_candidate_eligible(cand_u):
                                            unfreeze_cand = cand_u
                                            break
                                    if unfreeze_cand is None and self.turn_arc_length_m > 0.17:
                                        sh_dirs = (
                                            (("right", CandidatePathType.CURVING_RIGHT), ("left", CandidatePathType.CURVING_LEFT))
                                            if prefer_right_back
                                            else (("left", CandidatePathType.CURVING_LEFT), ("right", CandidatePathType.CURVING_RIGHT))
                                        )
                                        for sh_d, sh_pt in sh_dirs:
                                            tr_u = self._turn_reverse_traj_generator.generate_curving_candidate(
                                                Pose2D(0.0, 0.0, 0.0), direction=sh_d, turning_radius_m=self.turning_radius_m, arc_length_m=0.16
                                            )
                                            ev_u = self._turn_reverse_traj_generator.evaluate_candidate(
                                                sh_pt, tr_u, snap_turn_check, margin=self.coverage_margin_m,
                                                turning_radius_m=self.turning_radius_m, now_monotonic=scan_timestamp_monotonic
                                            )
                                            if self._is_candidate_eligible(ev_u):
                                                unfreeze_cand = ev_u
                                                break
                            if unfreeze_cand is not None:
                                planned_cmd = (
                                    "TURN_LEFT"
                                    if unfreeze_cand.path_type == CandidatePathType.CURVING_LEFT
                                    else "TURN_RIGHT"
                                )
                                self.avoid_cmd = planned_cmd
                                self.global_replan_requested = True
                                planned_action = "OBSTACLE_AVOIDING"
                                cov_info = self._cov_info_from_evaluated(unfreeze_cand, "FULL_SWEPT_PATH")
                            else:
                                self.consecutive_drift_turn_steps = 0
                                self.command_in_progress = "STOP"
                                self._reset_stall_watchdog()
                                return _ret(
                                    "STOP",
                                    "PAUSED_AWAITING_CLEARANCE" if self.auto_resume_on_total_trap else "OBSTACLE_BLOCKED",
                                    dist_to_target,
                                    angle_err,
                                    True,
                                    min_dist,
                                    False,
                                    f"Planned {planned_cmd} blocked by wall/obstacle ({turn_ev.reason}).",
                                )
            if self.enforce_candidate_coverage and (not handled_turn_escape) and (not cov_info["is_covered"]):
                self.command_in_progress = "STOP"
                self._reset_stall_watchdog()
                return _ret(
                    "STOP",
                    "UNKNOWN_SPACE_COVERAGE",
                    dist_to_target,
                    angle_err,
                    False,
                    min_dist,
                    False,
                    cov_info["reason"],
                )

        # ---------------------------------------------------------------------
        # 12. Zero-Progress / Stall Watchdog Check (Phase 5)
        # ---------------------------------------------------------------------
        stalled, stall_msg = self._update_stall_watchdog(
            planned_cmd,
            now,
            cart_pose,
            is_new_scan=not self.tracker.last_update_was_duplicate,
        )
        if stalled:
            abort_act = self.mission_abort_action or "STALL_FAULT"
            return _ret(
                "STOP",
                abort_act,
                dist_to_target,
                angle_err,
                False,
                min_dist,
                False,
                stall_msg,
                abort_act,
            )

        if (
            planned_cmd in ("TURN_LEFT", "TURN_RIGHT")
            and not (
                self.temporary_bypass_waypoint is not None
                or self.active_bypass_lane_offset_m is not None
            )
        ):
            self.consecutive_drift_turn_steps += 1
        else:
            self.consecutive_drift_turn_steps = 0

        if planned_cmd == "MOVE_FORWARD":
            self.non_reverse_step_streak += 1
            if self.non_reverse_step_streak >= 4:
                self.reverse_escape_start_pose = None
                self.last_reverse_escape_disp_m = 0.0
        else:
            self.non_reverse_step_streak = 0

        self.command_in_progress = planned_cmd
        return _ret(
            planned_cmd,
            planned_action,
            dist_to_target,
            angle_err,
            False,
            min_dist,
            False,
            front_obs["reason"],
            stall_msg,
        )

    def update_odometry(
        self,
        scan: Optional[List[Tuple[int, float, float]]],
        cmd: str,
        ack: Optional[str],
        dt: float = 0.1,
        *,
        scan_sequence: Optional[int] = None,
    ) -> Tuple[float, bool, Dict[str, float]]:
        """
        Closed-loop exact command-specific ACK gating and scan-matching odometry update.

        - Validates `ack` against the exact `cmd` issued (Phase 5.1/5.2).
        - Forwards `scan_sequence` to `LidarOdometryTracker` so duplicate revolutions
          are never re-matched (Phase 2.8/5.8).
        - Never fabricates movement or turn rotation from an ACK.
        """
        is_movement_cmd = cmd in MOVEMENT_COMMANDS
        is_cmd_acked = validate_command_ack(cmd, ack)
        self.last_cmd_ack = ack
        self.last_cmd_ack_valid = is_cmd_acked
        is_actively_moving = is_cmd_acked and is_movement_cmd

        if is_movement_cmd:
            if is_cmd_acked:
                self.consecutive_ack_timeouts = 0
            elif ack is None:
                self.consecutive_ack_timeouts += 1
                if self.consecutive_ack_timeouts >= self.max_consecutive_ack_timeouts:
                    self.comm_fault_triggered = True
                    self.mission_aborted = True
                    self.mission_abort_action = "ARDUINO_COMM_FAULT"
                    self.fault_category = "ARDUINO_COMM_FAULT"
                    self.abort_reason = (
                        f"Arduino communication fault: {self.consecutive_ack_timeouts} consecutive "
                        f"ACK timeouts commanding {cmd} (limit={self.max_consecutive_ack_timeouts})."
                    )
                    self.command_in_progress = "STOP"
            else:
                # Explicit firmware ERROR or mismatched ACK: link responded, not a silent timeout
                self.consecutive_ack_timeouts = 0

        transient_ack_timeout = (
            is_movement_cmd
            and (ack is None)
            and (not self.comm_fault_triggered)
            and (getattr(self.tracker, "last_action", None) == cmd)
        )

        if is_movement_cmd and not is_cmd_acked:
            if not transient_ack_timeout:
                self.command_in_progress = "STOP"
            if ack == "ERROR:FRONT_OBSTACLE_TOO_CLOSE":
                self.ultrasonic_blocked_latch = True
                self.obstacle_state = "STOPPED"
            elif ack == "ERROR:REAR_OBSTACLE_TOO_CLOSE":
                # Guard against stale Arduino firmware rejecting reverse on front sensor B:
                # stop retrying MOVE_BACKWARD into a 3.5s localization fault and pause/turn instead.
                self.ultrasonic_reversing_active = False
                self.lidar_reversing_active = False
                self.reverse_hw_blocked_until = time.time() + 1.5
                self.obstacle_state = "STOPPED"
            elif ack == "ERROR:SENSORS_NOT_READY":
                self.obstacle_state = "IDLE"
            elif ack in ("ERROR:EMERGENCY_STOP_ACTIVE", "ERROR:EMERGENCY_STOP_LOCKED"):
                self.obstacle_state = "IDLE"

        effective_cmd = cmd if is_actively_moving else "IDLE"
        delta_moved, is_moving, pose = self.tracker.update_from_scan(
            scan,
            commanded_action=effective_cmd,
            dt=dt,
            is_executing=is_actively_moving,
            scan_sequence=scan_sequence,
            preserve_history_on_ack_loss=transient_ack_timeout,
        )

        # Record per-window evidence for P3 fault classification (comm vs localization vs stall)
        if self.stall_window_start is not None and is_movement_cmd:
            self.stall_odometry_updates += 1
            if ack is None:
                self.stall_ack_timeouts += 1
            if getattr(self.tracker, "last_update_attempted_match", False):
                self.stall_match_attempts += 1
                if getattr(self.tracker, "last_update_match_valid", False):
                    self.stall_valid_matches += 1
                else:
                    self.stall_invalid_matches += 1

        self.planner.update_pose(pose["x"], pose["y"], pose["theta"])
        return delta_moved, is_moving, pose

    def refresh_post_odometry_diagnostics(self, diag: Dict[str, Any]) -> Dict[str, Any]:
        """
        Synchronizes `diag` in place with the post-`update_odometry()` tracker and ACK
        state so same-cycle console diagnostics and JSONL acceptance records reflect the
        current cycle's scan match result and exact post-step distance rather than
        lagging by one cycle (P1).
        """
        tracker_diag = self.tracker.get_diagnostics()
        pose_now = self.tracker.get_pose()
        diag["cart_pose"] = pose_now
        if "target_x" in diag and "target_y" in diag:
            tx = float(diag["target_x"])
            ty = float(diag["target_y"])
            self.planner.update_pose(pose_now["x"], pose_now["y"], pose_now["theta"])
            dist_now, ang_now = self.planner.calculate_heading_and_distance(tx, ty)
            diag["dist_to_target"] = dist_now
            diag["angle_err_deg"] = ang_now
            dx_m = tx - self.mline_start_x
            dy_m = ty - self.mline_start_y
            ml_len = math.hypot(dx_m, dy_m)
            if self.mline_initialized and ml_len > 1e-6:
                ux_m, uy_m = dx_m / ml_len, dy_m / ml_len
                rx_m = float(pose_now["x"]) - self.mline_start_x
                ry_m = float(pose_now["y"]) - self.mline_start_y
                diag["mline_along_track_m"] = round(rx_m * ux_m + ry_m * uy_m, 3)
                diag["mline_cross_track_m"] = round(rx_m * (-uy_m) + ry_m * ux_m, 3)
                diag["mline_rel_heading_deg"] = round(
                    _angle_diff_deg(float(pose_now["theta"]), math.degrees(math.atan2(dy_m, dx_m))),
                    1,
                )
        diag["last_cmd_ack"] = self.last_cmd_ack
        diag["last_cmd_ack_valid"] = self.last_cmd_ack_valid
        diag["consecutive_ack_timeouts"] = self.consecutive_ack_timeouts
        diag["comm_fault_triggered"] = self.comm_fault_triggered
        diag["localization_unavailable_triggered"] = self.localization_unavailable_triggered
        diag["fault_category"] = self.fault_category
        diag["stall_odometry_updates"] = self.stall_odometry_updates
        diag["stall_ack_timeouts"] = self.stall_ack_timeouts
        diag["stall_match_attempts"] = self.stall_match_attempts
        diag["stall_valid_matches"] = self.stall_valid_matches
        diag["last_match_valid"] = tracker_diag["last_match_valid"]
        diag["last_match_inliers"] = tracker_diag["last_match_inliers"]
        diag["last_match_rmse"] = tracker_diag["last_match_rmse"]
        diag["last_match_message"] = tracker_diag["last_match_message"]
        diag["has_long_uncertainty"] = tracker_diag["has_longitudinal_uncertainty"]
        self.last_diagnostics = diag
        return diag

    def _make_diagnostics(
        self,
        target_x: float,
        target_y: float,
        dist_to_target: float,
        angle_err: float,
        is_blocked: bool,
        min_dist: float,
        has_long_uncertainty: bool,
        *,
        cmd: str,
        action: str,
        scan_sequence: Optional[int],
        scan_age_s: Optional[float],
        comp_info: Dict[str, Any],
        fwd_readiness: Dict[str, Any],
        cov_info: Dict[str, Any],
        us_info: Dict[str, Any],
        obstacle_reason: str,
        stall_state: str,
    ) -> Dict[str, Any]:
        tracker_diag = self.tracker.get_diagnostics()
        scan_valid = bool(
            comp_info["is_complete"]
            or (
                self.straight_forward_coverage_half_angle_deg is not None
                and fwd_readiness["is_ready"]
            )
        )
        cart_pose_now = self.tracker.get_pose()
        dx_m = float(target_x) - self.mline_start_x
        dy_m = float(target_y) - self.mline_start_y
        ml_len = math.hypot(dx_m, dy_m)
        if self.mline_initialized and ml_len > 1e-6:
            ux_m, uy_m = dx_m / ml_len, dy_m / ml_len
            rx_m = float(cart_pose_now["x"]) - self.mline_start_x
            ry_m = float(cart_pose_now["y"]) - self.mline_start_y
            s_diag = rx_m * ux_m + ry_m * uy_m
            elat_diag = rx_m * (-uy_m) + ry_m * ux_m
            psi_rel_diag = _angle_diff_deg(
                float(cart_pose_now["theta"]), math.degrees(math.atan2(dy_m, dx_m))
            )
        else:
            s_diag = 0.0
            elat_diag = 0.0
            psi_rel_diag = 0.0
        return {
            "cmd": cmd,
            "action": action,
            "target_x": target_x,
            "target_y": target_y,
            "original_target_x": (
                self._leg_plan["original_mqtt_x"] if self._leg_plan is not None else target_x
            ),
            "original_target_y": (
                self._leg_plan["original_mqtt_y"] if self._leg_plan is not None else target_y
            ),
            "active_leg_phase": self.active_leg_phase,
            "is_on_final_leg": self.is_on_final_leg(),
            "corner_target_heading_deg": (
                self._leg_plan["y_heading_deg"] if self._leg_plan is not None else None
            ),
            "temporary_bypass_waypoint": (
                (self.temporary_bypass_waypoint.x, self.temporary_bypass_waypoint.y)
                if self.temporary_bypass_waypoint is not None
                else None
            ),
            "avoidance_active": bool(
                self.temporary_bypass_waypoint is not None
                or self.active_bypass_lane_offset_m is not None
            ),
            "corridor_bypass_enabled": self.enable_corridor_bypass,
            "active_bypass_lane_offset_m": self.active_bypass_lane_offset_m,
            "global_path_planner_enabled": self.enable_global_path_planner,
            "initial_plan_ready": self.initial_plan_ready,
            "global_plan_count": self._grid_planner.plan_count if self._grid_planner is not None else 0,
            "planned_path": (
                list(self._grid_planner.active_path)
                if self._grid_planner is not None
                else []
            ),
            "global_plan_reason": (
                self._grid_planner.last_plan_result.reason
                if (self._grid_planner is not None and self._grid_planner.last_plan_result is not None)
                else ""
            ),
            "mline_along_track_m": round(s_diag, 3),
            "mline_cross_track_m": round(elat_diag, 3),
            "mline_rel_heading_deg": round(psi_rel_diag, 1),
            "reverse_enabled": self.enable_reverse_navigation,
            "ultrasonic_avoidance_enabled": self.enable_ultrasonic_avoidance,
            "ultrasonic_reverse_escape_enabled": self.enable_ultrasonic_reverse_escape,
            "ultrasonic_reversing_active": self.ultrasonic_reversing_active,
            "reverse_escape_disp_m": round(self.last_reverse_escape_disp_m, 3),
            "virtual_obstacle_count": len(self.virtual_obstacles),
            "auto_resume_on_total_trap": self.auto_resume_on_total_trap,
            "dist_to_target": round(dist_to_target, 3),
            "angle_err_deg": round(angle_err, 1),
            "is_blocked": is_blocked,
            "min_dist_m": round(min_dist, 3),
            "obstacle_state": self.obstacle_state,
            "obstacle_reason": obstacle_reason,
            "has_long_uncertainty": has_long_uncertainty,
            "localization_recovery_attempts": self.loc_recovery_attempts,
            "localization_recovery_reason": self.loc_recovery_last_reason,
            "cart_pose": self.tracker.get_pose(),
            "arrival_reached": self.arrival_reached,
            "scan_sequence": scan_sequence,
            "scan_age_s": round(scan_age_s, 3) if scan_age_s is not None else None,
            "scan_valid": scan_valid,
            "lidar_synchronized": (
                bool(getattr(self.detector, "is_synchronized", True))
                if getattr(self.detector, "is_running", False)
                else True
            ),
            "scan_completeness": comp_info,
            "forward_scan_readiness": fwd_readiness,
            "coverage_status": cov_info["status"],
            "coverage_mode": cov_info.get("coverage_mode", "NOT_EVALUATED"),
            "coverage_is_covered": cov_info["is_covered"],
            "coverage_max_gap_deg": cov_info["max_encountered_gap_deg"],
            "coverage_reason": cov_info["reason"],
            "ultrasonic_fresh": us_info["is_fresh"],
            "ultrasonic_health": us_info["health_status"],
            "ultrasonic_obstacle_status": us_info.get("obstacle_status", "UNKNOWN"),
            "ultrasonic_channels": us_info["channel_status"],
            "ultrasonic_obstacle_channels": us_info.get("obstacle_channels", []),
            "ultrasonic_fault_channels": us_info.get("fault_channels", []),
            "ultrasonic_disconnected_channels": us_info.get("disconnected_channels", []),
            "ultrasonic_min_valid_cm": us_info["min_valid_front_cm"],
            "ultrasonic_blocked": bool(us_info["front_obstacle_detected"] or self.ultrasonic_blocked_latch),
            "last_match_valid": tracker_diag["last_match_valid"],
            "last_match_inliers": tracker_diag["last_match_inliers"],
            "last_match_rmse": tracker_diag["last_match_rmse"],
            "last_match_message": tracker_diag["last_match_message"],
            "stall_state": stall_state,
            "stall_elapsed_s": round(self.stall_elapsed_s, 2),
            "stall_net_disp_m": round(self.stall_last_net_disp_m, 3),
            "stall_net_turn_deg": round(self.stall_last_net_turn_deg, 1),
            "mission_aborted": self.mission_aborted,
            "mission_abort_action": self.mission_abort_action,
            "abort_reason": self.abort_reason,
            "last_cmd_ack": self.last_cmd_ack,
            "last_cmd_ack_valid": self.last_cmd_ack_valid,
            "consecutive_ack_timeouts": self.consecutive_ack_timeouts,
            "comm_fault_triggered": self.comm_fault_triggered,
            "localization_unavailable_triggered": self.localization_unavailable_triggered,
            "fault_category": self.fault_category,
            "stall_odometry_updates": self.stall_odometry_updates,
            "stall_ack_timeouts": self.stall_ack_timeouts,
            "stall_match_attempts": self.stall_match_attempts,
            "stall_valid_matches": self.stall_valid_matches,
        }
