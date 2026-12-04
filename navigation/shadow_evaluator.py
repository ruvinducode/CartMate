"""
CartMate Offline Shadow Evaluation Worker (Phase 2.5.2.1.2)
===========================================================
Provides an isolated, strictly non-actuating background Shadow evaluation worker
that consumes immutable LiDAR scan records, constructs `LidarScanSnapshot`
instances, evaluates the three forward-only candidate trajectories via
`CandidateTrajectoryGenerator`, and emits compact structured JSONL diagnostics.

Mandatory Safety Boundaries:
----------------------------
1. Strictly Non-Actuating / Diagnostic Only:
   - Contains ZERO imports or references to `ArduinoBridge`, `NavigationController`,
     `PathPlanner`, `ObstacleDetector`, `WebVisualizer`, serial ports, or motor-control
     modules.
   - NEVER sends commands, modifies navigation decisions, or authorizes movement.
   - Every result carries `shadow_only=True`, `is_provisional=True`,
     `turning_radius_verified=False`, and `authorizes_movement=False`.
2. Forward-Only & Unverified Turning Radius:
   - Generates only forward-moving candidates (`STRAIGHT_FORWARD`, `CURVING_LEFT`,
     `CURVING_RIGHT`). Reverse motion remains strictly disabled.
   - Turning radius is an explicit positive diagnostic parameter (UNVERIFIED on
     physical hardware; never inferred from motor PWM).
3. Performance & Concurrency Isolation:
   - Enforces maximum evaluation rate <= 1.0 Hz (`min_interval_s >= 1.0`).
   - Strictly non-overlapping (skips rather than queueing if busy).
   - Latest-only processing (zero scan backlog) with sequence-number deduplication.
   - Safe monotonic clock validation (exceptions, NaN, and Inf fail closed).
4. Emergency-Stop & Shutdown Lifecycle Safety:
   - Uses a read-only E-stop status callback; never clears or modifies E-stop state.
   - Uses a dedicated internal stop event; any external `shutdown_event` is strictly
     read-only and is NEVER cleared or mutated.
   - Single-use stopped lifecycle: once stopped, `start()` refuses restart.
   - Direct `RotatingFileHandler` synchronized under `_log_lock` with deferred
     exactly-once closure if `stop(timeout_s)` expires while the worker is alive.
5. Bounded Logging & Fault Containment:
   - Compact single-line JSONL logging with bounded file rotation.
   - Evaluation, clock, E-stop callback, and logging exceptions are strictly
     contained and fail closed without crashing the worker or propagating out.
"""

from __future__ import annotations

import enum
import json
import logging
import logging.handlers
import math
import os
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Union

from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateTrajectoryGenerator,
    EvaluatedCandidate,
)
from navigation.geometry import CartDimensions, Pose2D, local_to_lidar
from navigation.lidar_scan_snapshot import LidarScanSnapshot

# Hard rate ceiling: at most 1 evaluation per second
MIN_SHADOW_EVALUATION_INTERVAL_S: float = 1.0
DEFAULT_SHADOW_TURNING_RADIUS_M: float = 0.80  # Explicit UNVERIFIED diagnostic parameter
DEFAULT_SHADOW_LOG_MAX_BYTES: int = 1_048_576  # 1 MiB per rotated log file
DEFAULT_SHADOW_LOG_BACKUP_COUNT: int = 2       # Bounded disk usage (<= 3 MiB total)


class ShadowEvaluationStatus(str, enum.Enum):
    """Lifecycle outcome of a single Shadow evaluation attempt."""
    COMPLETED = "COMPLETED"
    SKIPPED_NO_SCAN = "SKIPPED_NO_SCAN"
    SKIPPED_DUPLICATE_SEQUENCE = "SKIPPED_DUPLICATE_SEQUENCE"
    SKIPPED_RATE_LIMITED = "SKIPPED_RATE_LIMITED"
    SKIPPED_OVERLAP = "SKIPPED_OVERLAP"
    SKIPPED_ESTOP_ACTIVE = "SKIPPED_ESTOP_ACTIVE"
    INTERRUPTED_BY_ESTOP = "INTERRUPTED_BY_ESTOP"
    INTERRUPTED_BY_SHUTDOWN = "INTERRUPTED_BY_SHUTDOWN"
    ERROR = "ERROR"


def _deep_freeze_item(value: Any) -> Any:
    """Recursively converts nested list/tuple containers into immutable tuples."""
    if isinstance(value, (list, tuple)):
        return tuple(_deep_freeze_item(v) for v in value)
    if isinstance(value, (dict, set, bytearray)):
        raise ValueError(
            f"Malformed mutable container inside RawScanRecord measurement: {type(value).__name__}"
        )
    return value


@dataclass(frozen=True)
class RawScanRecord:
    """
    Deeply immutable raw LiDAR scan handoff record supplied by a scan provider.

    Attributes:
        raw_points: Deeply immutable tuple of 3-element (quality, angle_deg, distance_mm) tuples.
        timestamp_monotonic: Monotonic timestamp (seconds) recorded at scan capture.
        sequence_number: Monotonically increasing non-negative scan identifier.
    """
    raw_points: Tuple[Tuple[Any, Any, Any], ...]
    timestamp_monotonic: float
    sequence_number: int

    def __post_init__(self) -> None:
        if not isinstance(self.raw_points, (tuple, list)):
            raise ValueError(
                f"raw_points must be a tuple or list of 3-element measurement tuples, "
                f"got {type(self.raw_points).__name__}"
            )
        frozen_points: List[Tuple[Any, Any, Any]] = []
        for idx, item in enumerate(self.raw_points):
            if not isinstance(item, (tuple, list)) or len(item) != 3:
                raise ValueError(
                    f"Malformed scan measurement at index {idx}: expected 3-element "
                    f"tuple/list (quality, angle_deg, distance_mm), got {item!r}"
                )
            frozen_points.append(_deep_freeze_item(item))
        object.__setattr__(self, "raw_points", tuple(frozen_points))

        if (
            not isinstance(self.sequence_number, int)
            or isinstance(self.sequence_number, bool)
            or self.sequence_number < 0
        ):
            raise ValueError(
                f"sequence_number must be non-negative int, got {self.sequence_number!r}"
            )
        if (
            not isinstance(self.timestamp_monotonic, (int, float))
            or isinstance(self.timestamp_monotonic, bool)
            or math.isnan(self.timestamp_monotonic)
            or math.isinf(self.timestamp_monotonic)
        ):
            raise ValueError(
                f"timestamp_monotonic must be finite real number, got {self.timestamp_monotonic!r}"
            )
        object.__setattr__(self, "timestamp_monotonic", float(self.timestamp_monotonic))


def _find_snapshot_max_gap_endpoints(
    snapshot: LidarScanSnapshot,
) -> Optional[Tuple[float, float]]:
    """
    Returns `(start_angle_deg, end_angle_deg)` for the largest circular angular
    gap across `snapshot.valid_rays`, or `None` when fewer than 2 valid rays
    exist. Purely observational; never modifies snapshot state.
    """
    rays = snapshot.valid_rays
    if len(rays) < 2:
        return None

    angles = sorted(r.angle_deg % 360.0 for r in rays)
    best_gap = -1.0
    best_pair: Optional[Tuple[float, float]] = None

    for i in range(len(angles) - 1):
        a0 = angles[i]
        a1 = angles[i + 1]
        gap = a1 - a0
        if gap > best_gap:
            best_gap = gap
            best_pair = (round(a0, 2), round(a1, 2))

    wrap_gap = (360.0 - angles[-1]) + angles[0]
    if wrap_gap > best_gap:
        best_pair = (round(angles[-1], 2), round(angles[0], 2))

    return best_pair


@dataclass(frozen=True)
class ShadowCandidateSummary:
    """Immutable diagnostic summary of one evaluated forward candidate path."""
    path_type: str
    evaluation: str
    is_geometrically_clear: bool
    validation_is_safe: bool
    coverage_is_covered: Optional[bool]
    minimum_clearance_m: Optional[float]
    arc_length_m: float
    turning_radius_m: Optional[float]
    reason: str
    first_uncovered_point: Optional[Tuple[float, float]] = None
    first_uncovered_bearing_deg: Optional[float] = None
    first_uncovered_cause: Optional[str] = None
    required_bearing_min_deg: Optional[float] = None
    required_bearing_max_deg: Optional[float] = None
    max_encountered_gap_deg: Optional[float] = None
    angular_gap_count: Optional[int] = None
    occluded_count: Optional[int] = None
    missing_observation_count: Optional[int] = None

    @classmethod
    def from_evaluated_candidate(
        cls,
        candidate: EvaluatedCandidate,
        dimensions: Optional[CartDimensions] = None,
    ) -> ShadowCandidateSummary:
        cov = candidate.coverage_result
        first_pt: Optional[Tuple[float, float]] = None
        first_bearing: Optional[float] = None
        first_cause: Optional[str] = None
        req_min: Optional[float] = None
        req_max: Optional[float] = None
        max_gap: Optional[float] = None
        ang_gaps: Optional[int] = None
        occ_cnt: Optional[int] = None
        miss_cnt: Optional[int] = None

        if cov is not None:
            if cov.first_uncovered_point is not None:
                pt = cov.first_uncovered_point
                first_pt = (round(pt.x, 4), round(pt.y, 4))
                sensor_pt = local_to_lidar(pt, dimensions=dimensions)
                first_bearing = round(
                    math.degrees(math.atan2(sensor_pt.y, sensor_pt.x)) % 360.0, 2
                )
            if cov.first_uncovered_cause is not None:
                first_cause = cov.first_uncovered_cause.value
            if cov.required_bearing_min_deg is not None:
                req_min = round(cov.required_bearing_min_deg, 2)
            if cov.required_bearing_max_deg is not None:
                req_max = round(cov.required_bearing_max_deg, 2)
            max_gap = round(cov.max_encountered_gap_deg, 2)
            ang_gaps = int(cov.angular_gap_count)
            occ_cnt = int(cov.occluded_count)
            miss_cnt = int(cov.missing_observation_count)

        return cls(
            path_type=candidate.path_type.value,
            evaluation=candidate.evaluation.value,
            is_geometrically_clear=bool(candidate.is_geometrically_clear),
            validation_is_safe=bool(candidate.validation_result.is_safe),
            coverage_is_covered=(
                bool(cov.is_covered)
                if cov is not None
                else None
            ),
            minimum_clearance_m=(
                round(candidate.validation_result.minimum_clearance, 4)
                if candidate.validation_result.minimum_clearance is not None
                else None
            ),
            arc_length_m=round(candidate.arc_length_m, 4),
            turning_radius_m=(
                round(candidate.turning_radius_m, 4)
                if candidate.turning_radius_m is not None
                else None
            ),
            reason=candidate.reason,
            first_uncovered_point=first_pt,
            first_uncovered_bearing_deg=first_bearing,
            first_uncovered_cause=first_cause,
            required_bearing_min_deg=req_min,
            required_bearing_max_deg=req_max,
            max_encountered_gap_deg=max_gap,
            angular_gap_count=ang_gaps,
            occluded_count=occ_cnt,
            missing_observation_count=miss_cnt,
        )

    def as_dict(self) -> Dict[str, Any]:
        return {
            "path_type": self.path_type,
            "evaluation": self.evaluation,
            "is_geometrically_clear": self.is_geometrically_clear,
            "validation_is_safe": self.validation_is_safe,
            "coverage_is_covered": self.coverage_is_covered,
            "minimum_clearance_m": self.minimum_clearance_m,
            "arc_length_m": self.arc_length_m,
            "turning_radius_m": self.turning_radius_m,
            "reason": self.reason,
            "first_uncovered_point": (
                list(self.first_uncovered_point)
                if self.first_uncovered_point is not None
                else None
            ),
            "first_uncovered_bearing_deg": self.first_uncovered_bearing_deg,
            "first_uncovered_cause": self.first_uncovered_cause,
            "required_bearing_min_deg": self.required_bearing_min_deg,
            "required_bearing_max_deg": self.required_bearing_max_deg,
            "max_encountered_gap_deg": self.max_encountered_gap_deg,
            "angular_gap_count": self.angular_gap_count,
            "occluded_count": self.occluded_count,
            "missing_observation_count": self.missing_observation_count,
        }


@dataclass(frozen=True)
class ShadowEvaluationResult:
    """
    Immutable diagnostic summary produced by a single Shadow evaluation cycle.

    Safety Invariants Enforced on Construction:
        - `shadow_only` is ALWAYS True.
        - `is_provisional` is ALWAYS True.
        - `turning_radius_verified` is ALWAYS False.
        - `authorizes_movement` is ALWAYS False.
        - Any non-COMPLETED status (interrupted, skipped, error) ALWAYS has empty
          `candidates = ()` so partial/invalid results are never surfaced as valid.
    """
    status: ShadowEvaluationStatus
    sequence_number: Optional[int]
    snapshot_timestamp_monotonic: Optional[float]
    snapshot_age_s: Optional[float]
    evaluated_at_monotonic: float
    evaluation_duration_ms: float
    candidates: Tuple[ShadowCandidateSummary, ...] = ()
    usable_point_count: int = 0
    total_raw_points: int = 0
    error_message: Optional[str] = None
    shadow_only: bool = True
    is_provisional: bool = True
    turning_radius_verified: bool = False
    authorizes_movement: bool = False
    snapshot_max_angular_gap_deg: Optional[float] = None
    snapshot_max_gap_endpoints_deg: Optional[Tuple[float, float]] = None
    filtering_stats: Optional[Dict[str, Any]] = None

    def __post_init__(self) -> None:
        if not isinstance(self.candidates, tuple):
            object.__setattr__(self, "candidates", tuple(self.candidates))
        if (
            self.snapshot_max_gap_endpoints_deg is not None
            and not isinstance(self.snapshot_max_gap_endpoints_deg, tuple)
        ):
            object.__setattr__(
                self,
                "snapshot_max_gap_endpoints_deg",
                tuple(self.snapshot_max_gap_endpoints_deg),
            )
        if self.filtering_stats is not None:
            object.__setattr__(self, "filtering_stats", dict(self.filtering_stats))
        if self.shadow_only is not True:
            raise ValueError("ShadowEvaluationResult.shadow_only must always be True.")
        if self.is_provisional is not True:
            raise ValueError("ShadowEvaluationResult.is_provisional must always be True.")
        if self.turning_radius_verified is not False:
            raise ValueError(
                "ShadowEvaluationResult.turning_radius_verified must always be False."
            )
        if self.authorizes_movement is not False:
            raise ValueError(
                "ShadowEvaluationResult.authorizes_movement must always be False."
            )
        if self.status != ShadowEvaluationStatus.COMPLETED and len(self.candidates) > 0:
            raise ValueError(
                f"Non-COMPLETED Shadow result ({self.status.value}) must not carry candidates."
            )

    def as_dict(self) -> Dict[str, Any]:
        """Serializes result to a compact JSON-compatible diagnostic dictionary."""
        return {
            "status": self.status.value,
            "sequence_number": self.sequence_number,
            "snapshot_timestamp_monotonic": (
                round(self.snapshot_timestamp_monotonic, 4)
                if self.snapshot_timestamp_monotonic is not None
                else None
            ),
            "snapshot_age_s": (
                round(self.snapshot_age_s, 4)
                if self.snapshot_age_s is not None
                else None
            ),
            "evaluated_at_monotonic": round(self.evaluated_at_monotonic, 4),
            "evaluation_duration_ms": round(self.evaluation_duration_ms, 3),
            "usable_point_count": self.usable_point_count,
            "total_raw_points": self.total_raw_points,
            "snapshot_max_angular_gap_deg": (
                round(self.snapshot_max_angular_gap_deg, 2)
                if self.snapshot_max_angular_gap_deg is not None
                else None
            ),
            "snapshot_max_gap_endpoints_deg": (
                list(self.snapshot_max_gap_endpoints_deg)
                if self.snapshot_max_gap_endpoints_deg is not None
                else None
            ),
            "filtering_stats": (
                dict(self.filtering_stats)
                if self.filtering_stats is not None
                else None
            ),
            "candidates": [c.as_dict() for c in self.candidates],
            "error_message": self.error_message,
            "shadow_only": self.shadow_only,
            "is_provisional": self.is_provisional,
            "turning_radius_verified": self.turning_radius_verified,
            "authorizes_movement": self.authorizes_movement,
        }

    def to_jsonl(self) -> str:
        """Serializes result to a single-line compact JSONL diagnostic string."""
        return json.dumps(self.as_dict(), separators=(",", ":"), sort_keys=True)


# Type alias for raw scan supplier: either RawScanRecord or (raw_points, t_mono, seq)
ScanProviderReturn = Optional[
    Union[
        RawScanRecord,
        Tuple[Sequence[Any], float, int],
    ]
]


class ShadowEvaluationWorker:
    """
    Isolated, non-actuating background worker for offline/Shadow evaluation of
    CartMate forward candidate trajectories.

    Thread Safety & Lifecycle Guarantees:
    - Single-use lifecycle: once `stop()` is called, `start()` refuses restart.
    - Dedicated internal `_stop_event`; any external `shutdown_event` is strictly
      read-only and never cleared or mutated.
    - Dedicated `_log_lock` synchronizing direct `RotatingFileHandler` emission
      and exactly-once closure (deferred to `_run_loop`'s `finally` if `stop()`
      times out while the worker is still alive).
    - Maximum rate strictly <= 1.0 Hz (`min_interval_s >= 1.0`).
    - Non-overlapping via non-blocking `_eval_lock.acquire(blocking=False)`.
    - Latest-only scan retrieval (zero backlog queue) with sequence deduplication.
    - Fail-closed monotonic clock validation and full exception containment.
    """

    def __init__(
        self,
        scan_provider: Callable[[], ScanProviderReturn],
        is_emergency_stop_active: Optional[Callable[[], bool]] = None,
        generator: Optional[CandidateTrajectoryGenerator] = None,
        dimensions: Optional[CartDimensions] = None,
        turning_radius_m: float = DEFAULT_SHADOW_TURNING_RADIUS_M,
        straight_distance_m: float = CandidateTrajectoryGenerator.DEFAULT_STRAIGHT_DISTANCE_M,
        turn_arc_length_m: float = CandidateTrajectoryGenerator.DEFAULT_TURN_ARC_LENGTH_M,
        margin: Optional[float] = None,
        min_interval_s: float = MIN_SHADOW_EVALUATION_INTERVAL_S,
        poll_interval_s: float = 0.1,
        shutdown_event: Optional[threading.Event] = None,
        log_file_path: Optional[str] = None,
        log_max_bytes: int = DEFAULT_SHADOW_LOG_MAX_BYTES,
        log_backup_count: int = DEFAULT_SHADOW_LOG_BACKUP_COUNT,
        log_sink: Optional[Callable[[str], None]] = None,
        clock: Callable[[], float] = time.monotonic,
        straight_forward_sector_deg: Optional[float] = None,
    ) -> None:
        if not callable(scan_provider):
            raise TypeError("scan_provider must be callable.")
        if is_emergency_stop_active is not None and not callable(is_emergency_stop_active):
            raise TypeError("is_emergency_stop_active must be callable or None.")
        if log_sink is not None and not callable(log_sink):
            raise TypeError("log_sink must be callable or None.")
        if not callable(clock):
            raise TypeError("clock must be callable.")

        self._validate_positive_finite(turning_radius_m, "turning_radius_m")
        self._validate_non_negative_finite(straight_distance_m, "straight_distance_m")
        self._validate_non_negative_finite(turn_arc_length_m, "turn_arc_length_m")
        if margin is not None:
            self._validate_non_negative_finite(margin, "margin")
        self._validate_positive_finite(min_interval_s, "min_interval_s")
        if min_interval_s < MIN_SHADOW_EVALUATION_INTERVAL_S:
            raise ValueError(
                f"min_interval_s must be >= {MIN_SHADOW_EVALUATION_INTERVAL_S}s "
                f"(maximum 1 Hz Shadow evaluation rate), got {min_interval_s}"
            )
        self._validate_positive_finite(poll_interval_s, "poll_interval_s")
        if not isinstance(log_max_bytes, int) or isinstance(log_max_bytes, bool) or log_max_bytes <= 0:
            raise ValueError(f"log_max_bytes must be positive int, got {log_max_bytes}")
        if (
            not isinstance(log_backup_count, int)
            or isinstance(log_backup_count, bool)
            or log_backup_count < 0
        ):
            raise ValueError(f"log_backup_count must be non-negative int, got {log_backup_count}")

        self._scan_provider = scan_provider
        self._is_emergency_stop_active = is_emergency_stop_active or (lambda: False)
        self._clock = clock

        self._generator = (
            generator
            if generator is not None
            else CandidateTrajectoryGenerator(
                default_margin=0.05,
                straight_forward_sector_deg=straight_forward_sector_deg,
            )
        )
        self._dimensions = dimensions if dimensions is not None else self._generator.footprint.dims
        self._turning_radius_m = float(turning_radius_m)
        self._straight_distance_m = float(straight_distance_m)
        self._turn_arc_length_m = float(turn_arc_length_m)
        self._margin = margin

        self._min_interval_s = float(min_interval_s)
        self._poll_interval_s = float(min(poll_interval_s, min_interval_s))

        # Dedicated internal stop event + strictly read-only external shutdown event
        self._stop_event = threading.Event()
        self._external_shutdown_event = shutdown_event

        # Concurrency & lifecycle locks
        self._eval_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._thread_lock = threading.Lock()
        self._log_lock = threading.Lock()

        # Worker lifecycle state (guarded by _thread_lock)
        self._worker_thread: Optional[threading.Thread] = None
        self._worker_active: bool = False
        self._stopped: bool = False
        self._close_log_requested: bool = False

        # Mutable internal state (guarded by _state_lock)
        self._last_eval_start_monotonic: Optional[float] = None
        self._last_completed_sequence: Optional[int] = None
        self._latest_completed_result: Optional[ShadowEvaluationResult] = None
        self._last_outcome: Optional[ShadowEvaluationResult] = None

        # Diagnostic counters (bounded scalar ints only; guarded by _state_lock)
        self._completed_count: int = 0
        self._skipped_no_scan_count: int = 0
        self._skipped_duplicate_count: int = 0
        self._skipped_rate_limited_count: int = 0
        self._skipped_overlap_count: int = 0
        self._skipped_estop_count: int = 0
        self._interrupted_estop_count: int = 0
        self._interrupted_shutdown_count: int = 0
        self._error_count: int = 0
        self._log_error_count: int = 0
        self._last_error: Optional[str] = None
        self._last_log_error: Optional[str] = None

        # Direct RotatingFileHandler management (no global logging registry retention)
        self._log_sink = log_sink
        self._log_handler: Optional[logging.handlers.RotatingFileHandler] = None
        self._log_closed: bool = False
        self._log_close_count: int = 0
        if log_file_path is not None:
            self._init_rotating_file_handler(log_file_path, log_max_bytes, log_backup_count)

    @staticmethod
    def _validate_positive_finite(value: float, name: str) -> None:
        if (
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or math.isnan(value)
            or math.isinf(value)
            or value <= 0.0
        ):
            raise ValueError(f"{name} must be strictly positive finite number, got {value}")

    @staticmethod
    def _validate_non_negative_finite(value: float, name: str) -> None:
        if (
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or math.isnan(value)
            or math.isinf(value)
            or value < 0.0
        ):
            raise ValueError(f"{name} must be non-negative finite number, got {value}")

    def _record_log_error(self, exc: Exception) -> None:
        with self._state_lock:
            self._log_error_count += 1
            self._last_log_error = f"{type(exc).__name__}: {exc}"

    def _init_rotating_file_handler(
        self, log_file_path: str, max_bytes: int, backup_count: int
    ) -> None:
        """Initializes a direct bounded RotatingFileHandler safely."""
        try:
            parent = os.path.dirname(os.path.abspath(log_file_path))
            if parent:
                os.makedirs(parent, exist_ok=True)
            handler = logging.handlers.RotatingFileHandler(
                log_file_path,
                maxBytes=max_bytes,
                backupCount=backup_count,
                encoding="utf-8",
            )
            handler.setFormatter(logging.Formatter("%(message)s"))
            with self._log_lock:
                self._log_handler = handler
                self._log_closed = False
        except Exception as exc:
            self._record_log_error(exc)

    def _close_file_handler_once(self) -> None:
        """
        Synchronously flushes and closes the RotatingFileHandler at most once.
        Serialized with `_emit_log` via `_log_lock` so emission can never race
        against closure.
        """
        with self._log_lock:
            if self._log_closed:
                return
            handler = self._log_handler
            self._log_handler = None
            self._log_closed = True
            if handler is not None:
                self._log_close_count += 1
                try:
                    handler.flush()
                except Exception as exc:
                    self._record_log_error(exc)
                try:
                    handler.close()
                except Exception as exc:
                    self._record_log_error(exc)

    def _emit_log(self, result: ShadowEvaluationResult) -> None:
        """
        Emits compact JSONL diagnostic record strictly within Shadow worker.
        Synchronized under `_log_lock` for handler emission; all errors are
        strictly contained without crashing or stalling the worker.
        """
        try:
            line = result.to_jsonl()
        except Exception as exc:
            self._record_log_error(exc)
            return

        with self._log_lock:
            if self._log_handler is not None and not self._log_closed:
                try:
                    record = logging.LogRecord(
                        name="CartMate.ShadowEvaluator",
                        level=logging.INFO,
                        pathname="",
                        lineno=0,
                        msg=line,
                        args=(),
                        exc_info=None,
                    )
                    self._log_handler.handle(record)
                except Exception as exc:
                    self._record_log_error(exc)

        if self._log_sink is not None:
            try:
                self._log_sink(line)
            except Exception as exc:
                self._record_log_error(exc)

    def _read_clock(self) -> Tuple[Optional[float], Optional[str]]:
        """
        Safely queries the monotonic clock.
        Returns `(finite_float, None)` on success, or `(None, error_msg)` on any
        exception or non-numeric / bool / NaN / infinite reading.
        """
        try:
            raw = self._clock()
        except Exception as exc:
            return None, f"Clock callback error: {type(exc).__name__}: {exc}"
        if (
            not isinstance(raw, (int, float))
            or isinstance(raw, bool)
            or math.isnan(raw)
            or math.isinf(raw)
        ):
            return None, f"Invalid non-finite clock reading: {raw!r}"
        return float(raw), None

    def _read_clock_with_fallback(self, fallback: float) -> float:
        """Reads clock safely for error/interruption timestamps, falling back if broken."""
        val, _ = self._read_clock()
        return val if val is not None else fallback

    def _is_shutdown_requested(self) -> bool:
        """
        Checks both internal stop event and read-only external shutdown event.
        Fails closed (returns True) if external event raises unexpectedly.
        """
        if self._stop_event.is_set():
            return True
        ext = self._external_shutdown_event
        if ext is not None:
            try:
                return bool(ext.is_set())
            except Exception:
                return True
        return False

    def _wait_for_poll_or_shutdown(self, timeout_s: float) -> bool:
        """
        Sleeps up to `timeout_s` while remaining responsive to both internal
        `_stop_event` and read-only external `_external_shutdown_event`.
        Returns True if shutdown was requested.
        """
        if self._external_shutdown_event is None:
            return self._stop_event.wait(timeout=timeout_s)

        remaining = timeout_s
        slice_s = min(0.02, timeout_s)
        while remaining > 0.0:
            if self._is_shutdown_requested():
                return True
            wait_step = min(slice_s, remaining)
            if self._stop_event.wait(timeout=wait_step):
                return True
            if self._is_shutdown_requested():
                return True
            remaining -= wait_step
        return self._is_shutdown_requested()

    @staticmethod
    def _extract_frozen_record_header(
        raw_record: ScanProviderReturn,
    ) -> Optional[Tuple[int, float]]:
        """
        Extracts `(sequence_number, timestamp_monotonic)` in O(1) without
        re-coercing `raw_points` ONLY when `raw_record` is an already-validated,
        deeply frozen record (`RawScanRecord` or `navigation.obstacle_detector.LidarScanRecord`).

        Returns None for legacy raw tuples/lists or any untrusted/invalid input
        so those continue through full `_coerce_scan_record()` validation.
        """
        if isinstance(raw_record, RawScanRecord):
            return (raw_record.sequence_number, raw_record.timestamp_monotonic)

        if (
            isinstance(raw_record, tuple)
            and len(raw_record) == 3
            and getattr(type(raw_record), "_fields", None)
            == ("raw_points", "timestamp_monotonic", "sequence_number")
            and type(raw_record).__name__ == "LidarScanRecord"
            and type(raw_record).__module__ == "navigation.obstacle_detector"
        ):
            pts, t_mono, seq = raw_record
            if (
                isinstance(pts, tuple)
                and isinstance(seq, int)
                and not isinstance(seq, bool)
                and seq >= 0
                and isinstance(t_mono, (int, float))
                and not isinstance(t_mono, bool)
                and not math.isnan(t_mono)
                and not math.isinf(t_mono)
            ):
                return (seq, float(t_mono))

        return None

    @staticmethod
    def _coerce_scan_record(raw_record: ScanProviderReturn) -> Optional[RawScanRecord]:
        """Normalizes scan provider return value into a deeply immutable RawScanRecord."""
        if raw_record is None:
            return None
        if isinstance(raw_record, RawScanRecord):
            return raw_record
        if isinstance(raw_record, (tuple, list)) and len(raw_record) == 3:
            pts, t_mono, seq = raw_record
            if pts is None:
                return None
            if (
                not isinstance(seq, int)
                or isinstance(seq, bool)
                or seq < 0
            ):
                raise ValueError(f"Invalid sequence_number in scan record: {seq!r}")
            if (
                not isinstance(t_mono, (int, float))
                or isinstance(t_mono, bool)
                or math.isnan(t_mono)
                or math.isinf(t_mono)
            ):
                raise ValueError(f"Invalid timestamp_monotonic in scan record: {t_mono!r}")
            return RawScanRecord(
                raw_points=pts,  # Deep-frozen & validated by RawScanRecord.__post_init__
                timestamp_monotonic=float(t_mono),
                sequence_number=seq,
            )
        raise ValueError(
            f"Unsupported scan record format from scan_provider: {type(raw_record).__name__}"
        )

    def _safe_is_estop_active(self) -> bool:
        """Reads read-only E-stop callback without ever modifying E-stop state."""
        return bool(self._is_emergency_stop_active())

    def _make_error_result(self, err_msg: str, t_start: float) -> ShadowEvaluationResult:
        t_err = self._read_clock_with_fallback(t_start)
        err_result = ShadowEvaluationResult(
            status=ShadowEvaluationStatus.ERROR,
            sequence_number=None,
            snapshot_timestamp_monotonic=None,
            snapshot_age_s=None,
            evaluated_at_monotonic=t_err,
            evaluation_duration_ms=max(0.0, (t_err - t_start) * 1000.0),
            candidates=(),
            error_message=err_msg,
            shadow_only=True,
            is_provisional=True,
            turning_radius_verified=False,
            authorizes_movement=False,
        )
        with self._state_lock:
            self._error_count += 1
            self._last_error = err_msg
            self._last_outcome = err_result
        self._emit_log(err_result)
        return err_result

    def evaluate_once(self) -> ShadowEvaluationResult:
        """
        Performs at most one non-overlapping, rate-limited, latest-only Shadow
        evaluation cycle.

        Returns:
            Immutable ShadowEvaluationResult describing the cycle outcome.
            Non-COMPLETED outcomes (skipped, interrupted, error) NEVER overwrite
            `get_latest_result()`.
        """
        # 0. Strict non-overlapping lock first (skip rather than queue)
        if not self._eval_lock.acquire(blocking=False):
            t_overlap = self._read_clock_with_fallback(0.0)
            res = ShadowEvaluationResult(
                status=ShadowEvaluationStatus.SKIPPED_OVERLAP,
                sequence_number=None,
                snapshot_timestamp_monotonic=None,
                snapshot_age_s=None,
                evaluated_at_monotonic=t_overlap,
                evaluation_duration_ms=0.0,
            )
            with self._state_lock:
                self._skipped_overlap_count += 1
                self._last_outcome = res
            return res

        t_start: float = 0.0
        try:
            # 1. Fail-closed monotonic clock validation
            clock_val, clock_err = self._read_clock()
            if clock_val is None:
                return self._make_error_result(clock_err or "Invalid clock reading", 0.0)
            t_start = clock_val

            # 2. Early internal + external shutdown check (do not pull scans after shutdown)
            if self._is_shutdown_requested():
                res = ShadowEvaluationResult(
                    status=ShadowEvaluationStatus.INTERRUPTED_BY_SHUTDOWN,
                    sequence_number=None,
                    snapshot_timestamp_monotonic=None,
                    snapshot_age_s=None,
                    evaluated_at_monotonic=t_start,
                    evaluation_duration_ms=0.0,
                )
                with self._state_lock:
                    self._interrupted_shutdown_count += 1
                    self._last_outcome = res
                return res

            # 3. Pre-evaluation E-stop check (highest priority; exceptions fail closed)
            if self._safe_is_estop_active():
                t_now = self._read_clock_with_fallback(t_start)
                res = ShadowEvaluationResult(
                    status=ShadowEvaluationStatus.SKIPPED_ESTOP_ACTIVE,
                    sequence_number=None,
                    snapshot_timestamp_monotonic=None,
                    snapshot_age_s=None,
                    evaluated_at_monotonic=t_now,
                    evaluation_duration_ms=max(0.0, (t_now - t_start) * 1000.0),
                )
                with self._state_lock:
                    self._skipped_estop_count += 1
                    self._last_outcome = res
                return res

            # 4. Maximum 1 Hz rate limit check (monotonic clock)
            with self._state_lock:
                last_start = self._last_eval_start_monotonic
            if last_start is not None and (t_start - last_start) < self._min_interval_s:
                res = ShadowEvaluationResult(
                    status=ShadowEvaluationStatus.SKIPPED_RATE_LIMITED,
                    sequence_number=None,
                    snapshot_timestamp_monotonic=None,
                    snapshot_age_s=None,
                    evaluated_at_monotonic=t_start,
                    evaluation_duration_ms=0.0,
                )
                with self._state_lock:
                    self._skipped_rate_limited_count += 1
                    self._last_outcome = res
                return res

            # 5. Pull latest scan record (latest-only; no queue/backlog)
            raw_record = self._scan_provider()
            if raw_record is None:
                t_now = self._read_clock_with_fallback(t_start)
                res = ShadowEvaluationResult(
                    status=ShadowEvaluationStatus.SKIPPED_NO_SCAN,
                    sequence_number=None,
                    snapshot_timestamp_monotonic=None,
                    snapshot_age_s=None,
                    evaluated_at_monotonic=t_now,
                    evaluation_duration_ms=max(0.0, (t_now - t_start) * 1000.0),
                )
                with self._state_lock:
                    self._skipped_no_scan_count += 1
                    self._last_outcome = res
                return res

            # 5b. Fast-path sequence deduplication for already-frozen records
            #     (avoids redundant deep-freeze coercion on duplicate LidarScanRecord polls)
            with self._state_lock:
                last_seq = self._last_completed_sequence

            frozen_header = self._extract_frozen_record_header(raw_record)
            if frozen_header is not None:
                hdr_seq, hdr_ts = frozen_header
                if last_seq is not None and hdr_seq == last_seq:
                    t_now = self._read_clock_with_fallback(t_start)
                    res = ShadowEvaluationResult(
                        status=ShadowEvaluationStatus.SKIPPED_DUPLICATE_SEQUENCE,
                        sequence_number=hdr_seq,
                        snapshot_timestamp_monotonic=hdr_ts,
                        snapshot_age_s=t_start - hdr_ts,
                        evaluated_at_monotonic=t_now,
                        evaluation_duration_ms=max(0.0, (t_now - t_start) * 1000.0),
                    )
                    with self._state_lock:
                        self._skipped_duplicate_count += 1
                        self._last_outcome = res
                    return res

            record = self._coerce_scan_record(raw_record)
            if record is None:
                t_now = self._read_clock_with_fallback(t_start)
                res = ShadowEvaluationResult(
                    status=ShadowEvaluationStatus.SKIPPED_NO_SCAN,
                    sequence_number=None,
                    snapshot_timestamp_monotonic=None,
                    snapshot_age_s=None,
                    evaluated_at_monotonic=t_now,
                    evaluation_duration_ms=max(0.0, (t_now - t_start) * 1000.0),
                )
                with self._state_lock:
                    self._skipped_no_scan_count += 1
                    self._last_outcome = res
                return res

            # 6. Sequence-number deduplication (for coerced legacy raw tuples)
            if last_seq is not None and record.sequence_number == last_seq:
                t_now = self._read_clock_with_fallback(t_start)
                res = ShadowEvaluationResult(
                    status=ShadowEvaluationStatus.SKIPPED_DUPLICATE_SEQUENCE,
                    sequence_number=record.sequence_number,
                    snapshot_timestamp_monotonic=record.timestamp_monotonic,
                    snapshot_age_s=t_start - record.timestamp_monotonic,
                    evaluated_at_monotonic=t_now,
                    evaluation_duration_ms=max(0.0, (t_now - t_start) * 1000.0),
                )
                with self._state_lock:
                    self._skipped_duplicate_count += 1
                    self._last_outcome = res
                return res

            # Mark evaluation start time for strict <= 1 Hz enforcement
            with self._state_lock:
                self._last_eval_start_monotonic = t_start

            # 7. Build immutable LidarScanSnapshot
            snapshot = LidarScanSnapshot.from_raw_scan(
                raw_scan=record.raw_points,
                sequence_number=record.sequence_number,
                timestamp_monotonic=record.timestamp_monotonic,
                dimensions=self._dimensions,
            )

            interrupted = self._check_interruption(
                t_start=t_start,
                seq=snapshot.sequence_number,
                snap_t=snapshot.timestamp_monotonic,
                usable_pts=snapshot.usable_point_count,
                raw_pts=snapshot.raw_point_count,
            )
            if interrupted is not None:
                return interrupted

            # 8. Evaluate the three forward-only candidates in cart-local frame
            start_pose = Pose2D(0.0, 0.0, 0.0)
            candidate_specs = (
                (
                    CandidatePathType.STRAIGHT_FORWARD,
                    lambda: self._generator.generate_straight_candidate(
                        start_pose, distance_m=self._straight_distance_m
                    ),
                    None,
                ),
                (
                    CandidatePathType.CURVING_LEFT,
                    lambda: self._generator.generate_curving_candidate(
                        start_pose,
                        direction="left",
                        turning_radius_m=self._turning_radius_m,
                        arc_length_m=self._turn_arc_length_m,
                    ),
                    self._turning_radius_m,
                ),
                (
                    CandidatePathType.CURVING_RIGHT,
                    lambda: self._generator.generate_curving_candidate(
                        start_pose,
                        direction="right",
                        turning_radius_m=self._turning_radius_m,
                        arc_length_m=self._turn_arc_length_m,
                    ),
                    self._turning_radius_m,
                ),
            )

            summaries: List[ShadowCandidateSummary] = []
            for path_type, traj_fn, radius in candidate_specs:
                interrupted = self._check_interruption(
                    t_start=t_start,
                    seq=snapshot.sequence_number,
                    snap_t=snapshot.timestamp_monotonic,
                    usable_pts=snapshot.usable_point_count,
                    raw_pts=snapshot.raw_point_count,
                )
                if interrupted is not None:
                    return interrupted

                eval_now, eval_clock_err = self._read_clock()
                if eval_now is None:
                    return self._make_error_result(
                        eval_clock_err or "Invalid clock reading during evaluation", t_start
                    )

                traj = traj_fn()
                evaluated = self._generator.evaluate_candidate(
                    path_type=path_type,
                    trajectory=traj,
                    snapshot=snapshot,
                    margin=self._margin,
                    turning_radius_m=radius,
                    now_monotonic=eval_now,
                )
                summaries.append(
                    ShadowCandidateSummary.from_evaluated_candidate(
                        evaluated, dimensions=snapshot.dimensions
                    )
                )

            # Final E-stop / shutdown checkpoint before publishing completed result
            interrupted = self._check_interruption(
                t_start=t_start,
                seq=snapshot.sequence_number,
                snap_t=snapshot.timestamp_monotonic,
                usable_pts=snapshot.usable_point_count,
                raw_pts=snapshot.raw_point_count,
            )
            if interrupted is not None:
                return interrupted

            t_end, end_clock_err = self._read_clock()
            if t_end is None:
                return self._make_error_result(
                    end_clock_err or "Invalid clock reading at completion", t_start
                )

            result = ShadowEvaluationResult(
                status=ShadowEvaluationStatus.COMPLETED,
                sequence_number=snapshot.sequence_number,
                snapshot_timestamp_monotonic=snapshot.timestamp_monotonic,
                snapshot_age_s=t_end - snapshot.timestamp_monotonic,
                evaluated_at_monotonic=t_end,
                evaluation_duration_ms=max(0.0, (t_end - t_start) * 1000.0),
                candidates=tuple(summaries),
                usable_point_count=snapshot.usable_point_count,
                total_raw_points=snapshot.raw_point_count,
                shadow_only=True,
                is_provisional=True,
                turning_radius_verified=False,
                authorizes_movement=False,
                snapshot_max_angular_gap_deg=snapshot.filtering_stats.max_angular_gap_deg,
                snapshot_max_gap_endpoints_deg=_find_snapshot_max_gap_endpoints(snapshot),
                filtering_stats=snapshot.filtering_stats.as_dict(),
            )

            with self._state_lock:
                self._latest_completed_result = result
                self._last_completed_sequence = snapshot.sequence_number
                self._last_outcome = result
                self._completed_count += 1

            self._emit_log(result)
            return result

        except Exception as exc:
            return self._make_error_result(f"{type(exc).__name__}: {exc}", t_start)

        finally:
            self._eval_lock.release()

    def _check_interruption(
        self,
        t_start: float,
        seq: int,
        snap_t: float,
        usable_pts: int,
        raw_pts: int,
    ) -> Optional[ShadowEvaluationResult]:
        """
        Checks whether E-stop or shutdown became active mid-evaluation.
        If interrupted, discards partial candidate data and logs the interruption
        without updating `_latest_completed_result`.
        """
        if self._safe_is_estop_active():
            t_now = self._read_clock_with_fallback(t_start)
            res = ShadowEvaluationResult(
                status=ShadowEvaluationStatus.INTERRUPTED_BY_ESTOP,
                sequence_number=seq,
                snapshot_timestamp_monotonic=snap_t,
                snapshot_age_s=t_now - snap_t,
                evaluated_at_monotonic=t_now,
                evaluation_duration_ms=max(0.0, (t_now - t_start) * 1000.0),
                candidates=(),
                usable_point_count=usable_pts,
                total_raw_points=raw_pts,
                shadow_only=True,
                is_provisional=True,
                turning_radius_verified=False,
                authorizes_movement=False,
            )
            with self._state_lock:
                self._interrupted_estop_count += 1
                self._last_outcome = res
            self._emit_log(res)
            return res

        if self._is_shutdown_requested():
            t_now = self._read_clock_with_fallback(t_start)
            res = ShadowEvaluationResult(
                status=ShadowEvaluationStatus.INTERRUPTED_BY_SHUTDOWN,
                sequence_number=seq,
                snapshot_timestamp_monotonic=snap_t,
                snapshot_age_s=t_now - snap_t,
                evaluated_at_monotonic=t_now,
                evaluation_duration_ms=max(0.0, (t_now - t_start) * 1000.0),
                candidates=(),
                usable_point_count=usable_pts,
                total_raw_points=raw_pts,
                shadow_only=True,
                is_provisional=True,
                turning_radius_verified=False,
                authorizes_movement=False,
            )
            with self._state_lock:
                self._interrupted_shutdown_count += 1
                self._last_outcome = res
            self._emit_log(res)
            return res

        return None

    # ------------------------------------------------------------------ #
    # Background Daemon Thread Lifecycle (Single-Use Stopped Semantics)   #
    # ------------------------------------------------------------------ #

    def start(self) -> bool:
        """
        Starts the background daemon Shadow evaluation thread.
        Single-use lifecycle: refuses to restart once `stop()` has been called
        or if shutdown is already requested. Never clears or mutates an external
        `shutdown_event`.
        """
        with self._thread_lock:
            if self._stopped or self._is_shutdown_requested():
                return False
            if self._worker_thread is not None and self._worker_thread.is_alive():
                return False
            self._worker_active = True
            self._worker_thread = threading.Thread(
                target=self._run_loop,
                daemon=True,
                name="CartMateShadowEvaluator",
            )
            self._worker_thread.start()
            return True

    def _run_loop(self) -> None:
        """
        Background loop waking periodically until internal or external shutdown
        is requested. Closes any deferred RotatingFileHandler cleanly on exit.
        """
        try:
            while not self._is_shutdown_requested():
                self.evaluate_once()
                if self._wait_for_poll_or_shutdown(self._poll_interval_s):
                    break
        finally:
            with self._thread_lock:
                self._worker_active = False
                should_close = self._close_log_requested
            if should_close:
                self._close_file_handler_once()

    def stop(self, timeout_s: float = 1.0) -> bool:
        """
        Signals internal shutdown (without mutating any external shutdown event),
        waits up to `timeout_s` for the worker thread, and ensures the rotating
        file handler closes exactly once without racing an active worker:
        - If the worker has exited (or never started), closes the handler immediately.
        - If the worker is still alive after `timeout_s`, defers handler closure
          to `_run_loop()`'s `finally` block so the live worker never writes to a
          closed handler.

        Safe for repeated or concurrent calls. Never waits indefinitely.

        Returns:
            True if the background thread is stopped (or was never started).
        """
        self._stop_event.set()
        with self._thread_lock:
            self._stopped = True
            self._close_log_requested = True
            thread = self._worker_thread

        if thread is not None and thread.is_alive():
            thread.join(timeout=max(0.0, float(timeout_s)))

        with self._thread_lock:
            still_active = self._worker_active or (thread is not None and thread.is_alive())

        if not still_active:
            self._close_file_handler_once()
            return True

        return False

    @property
    def is_running(self) -> bool:
        """True if the background Shadow thread is currently alive."""
        with self._thread_lock:
            return self._worker_thread is not None and self._worker_thread.is_alive()

    @property
    def is_stopped(self) -> bool:
        """True once `stop()` has been called (single-use lifecycle state)."""
        with self._thread_lock:
            return self._stopped

    # ------------------------------------------------------------------ #
    # Read-Only Diagnostic Inspection API                                 #
    # ------------------------------------------------------------------ #

    def get_latest_result(self) -> Optional[ShadowEvaluationResult]:
        """
        Returns the latest COMPLETED immutable ShadowEvaluationResult, or None.
        Interrupted, skipped, or errored cycles NEVER overwrite this value.
        """
        with self._state_lock:
            return self._latest_completed_result

    def get_last_outcome(self) -> Optional[ShadowEvaluationResult]:
        """Returns the most recent cycle outcome (including skipped/interrupted/error)."""
        with self._state_lock:
            return self._last_outcome

    def get_stats(self) -> Dict[str, Any]:
        """Returns a thread-safe snapshot of scalar diagnostic counters."""
        with self._state_lock:
            stats = {
                "completed_count": self._completed_count,
                "skipped_no_scan_count": self._skipped_no_scan_count,
                "skipped_duplicate_count": self._skipped_duplicate_count,
                "skipped_rate_limited_count": self._skipped_rate_limited_count,
                "skipped_overlap_count": self._skipped_overlap_count,
                "skipped_estop_count": self._skipped_estop_count,
                "interrupted_estop_count": self._interrupted_estop_count,
                "interrupted_shutdown_count": self._interrupted_shutdown_count,
                "error_count": self._error_count,
                "log_error_count": self._log_error_count,
                "last_error": self._last_error,
                "last_log_error": self._last_log_error,
                "last_completed_sequence": self._last_completed_sequence,
                "shadow_only": True,
                "is_provisional": True,
                "turning_radius_verified": False,
                "authorizes_movement": False,
            }
        with self._log_lock:
            stats["log_closed"] = self._log_closed
            stats["log_close_count"] = self._log_close_count
        return stats
