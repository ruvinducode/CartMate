"""
CartMate LiDAR Scan Snapshot Foundation Module (Phase 2.4)
==========================================================
Provides an immutable, thread-safe snapshot representation for 360-degree LiDAR
scans, encapsulating raw sensor measurements, provisional cart-local transformed
points, filtering statistics, and monotonic freshness evaluation.

Important Architecture & Driver Constraints:
--------------------------------------------
1. Positive-Distance Reality of rplidar.iter_scans():
   The standard RPLiDAR driver (`iter_scans()`) filters out all zero-distance
   measurements (`distance == 0`) before yielding scan packets to the application.
   Therefore, this module operates strictly on the positive-distance returns
   delivered by the driver. It never fabricates missing-ray data or claims that
   an unmeasured bearing represents a confirmed dropped packet or sensor fault.
2. Provisional Coordinate Transformation:
   Transformed cart-local coordinates (via `lidar_polar_to_local()`) utilize the
   approximate longitudinal axle offset (+0.240 m, 0.000 m). Because physical
   spindle rotation direction (CW vs. CCW) and physical zero-bearing alignment
   have not yet undergone hardware boresight calibration, ALL transformed coordinates
   are explicitly marked PROVISIONAL and are restricted to offline geometric simulation
   and testing. They must NEVER be used to authorize physical vehicle motion.
3. Monotonic Timestamp Consistency:
   All scan freshness, elapsed-time calculations, and timeout checks exclusively
   utilize `time.monotonic()` to guarantee immunity against wall-clock step
   adjustments, NTP updates, and leap seconds.
4. Observation Coverage vs. Collision Separation:
   A discrete point cloud confirms only where reflective objects returned an echo.
   It does NOT prove that unmeasured space or angular gaps are clear. Insufficient
   or unknown angular coverage is strictly distinguished from geometric obstacle
   clearance.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from navigation.geometry import (
    CartDimensions,
    Point2D,
    lidar_polar_to_local,
)

# Provisional filtering constants (configurable software defaults, not experimentally verified limits)
DEFAULT_LIDAR_MIN_RANGE_M: float = 0.06  # 60 mm near-field chassis noise filter
DEFAULT_LIDAR_MAX_RANGE_M: float = 8.00  # 8000 mm maximum range boundary
DEFAULT_LIDAR_MIN_QUALITY: int = 10     # Minimum reflected laser pulse confidence
DEFAULT_LIDAR_STALE_TIMEOUT_S: float = 1.5  # Preserves baseline 1.5s timeout from main.py


def is_chassis_self_return(
    local_point: Point2D,
    dimensions: Optional[CartDimensions] = None,
) -> bool:
    """
    Geometric self-component classifier in the cart-local rear-axle frame (Phase 2).

    Classifies a transformed 2D LiDAR return as a self-chassis hit (`True`) if and
    only if it lies inside the cart's nominal physical footprint rectangle at scan
    capture time:
        x in [dimensions.x_rear, dimensions.x_front]
        y in [dimensions.y_right, dimensions.y_left]
    (for CartMate defaults: x in [-0.080, +0.310] m, y in [-0.155, +0.155] m,
    with LiDAR at (+0.240, 0.000) m -> rear edge ~0.320 m behind LiDAR).

    Safety Properties:
    - Never uses a blanket `distance < R` cutoff (which would blind side corridors
      since half-width is only 0.155 m while rear distance is ~0.320 m).
    - Preserves genuine external obstacles even millimetres outside any bumper edge.
    - Self-returns are excluded ONLY from external collision-obstacle lists; their
      rays remain in `valid_rays` at their true stopping range so occluded unknown
      space behind cart components is NEVER converted into free space.
    """
    dims = dimensions or CartDimensions()
    eps = 1e-9
    return (
        (dims.x_rear - eps <= local_point.x <= dims.x_front + eps)
        and (dims.y_right - eps <= local_point.y <= dims.y_left + eps)
    )


@dataclass(frozen=True)
class LidarRay:
    """
    Immutable representation of a single surviving valid LiDAR measurement ray.

    A valid measured ray provides evidence of observed free space ONLY along
    the ray from the sensor origin up to (range_m - safety_epsilon). The return
    itself represents an observed surface; space behind that surface remains
    unknown (occluded).

    PROVISIONAL CALIBRATION NOTICE:
    Physical LiDAR zero-angle alignment and scan rotation direction (CW vs. CCW)
    remain uncalibrated, and the mounting offset (+0.240 m, 0.000 m) is
    approximate/estimated. Therefore angle_deg and cart_local_point are
    provisional and must NEVER authorize physical movement.
    """
    angle_deg: float
    range_m: float
    quality: int
    cart_local_point: Point2D
    is_self_return: bool = False

    def __post_init__(self) -> None:
        if (
            not isinstance(self.angle_deg, (int, float))
            or isinstance(self.angle_deg, bool)
            or math.isnan(self.angle_deg)
            or math.isinf(self.angle_deg)
        ):
            raise ValueError(
                f"LidarRay angle_deg must be a finite real number, got {self.angle_deg}"
            )
        if (
            not isinstance(self.range_m, (int, float))
            or isinstance(self.range_m, bool)
            or math.isnan(self.range_m)
            or math.isinf(self.range_m)
            or self.range_m <= 0.0
        ):
            raise ValueError(
                f"LidarRay range_m must be a strictly positive finite real number, got {self.range_m}"
            )


@dataclass(frozen=True)
class ScanFilteringStatistics:
    """
    Immutable accounting of raw ray filtering across a single LiDAR revolution.

    Distinguishes measurements rejected by user-configured filters from
    measurements never delivered by the driver.
    """
    total_raw_points: int
    valid_usable_points: int
    rejected_near_field: int
    rejected_far_field: int
    rejected_low_quality: int
    rejected_invalid_numeric: int
    max_angular_gap_deg: float
    mean_angular_gap_deg: float
    self_chassis_points: int = 0
    external_usable_points: int = 0

    def as_dict(self) -> Dict[str, Any]:
        """Serializes statistics to dictionary."""
        return {
            "total_raw_points": self.total_raw_points,
            "valid_usable_points": self.valid_usable_points,
            "self_chassis_points": self.self_chassis_points,
            "external_usable_points": self.external_usable_points,
            "rejected_near_field": self.rejected_near_field,
            "rejected_far_field": self.rejected_far_field,
            "rejected_low_quality": self.rejected_low_quality,
            "rejected_invalid_numeric": self.rejected_invalid_numeric,
            "max_angular_gap_deg": round(self.max_angular_gap_deg, 2),
            "mean_angular_gap_deg": round(self.mean_angular_gap_deg, 2),
        }


@dataclass(frozen=True)
class LidarScanSnapshot:
    """
    Immutable, thread-safe snapshot of a single completed 360-degree LiDAR sweep.

    Attributes:
        sequence_number: Monotonically increasing sequence counter associated with the scan.
        timestamp_monotonic: System monotonic timestamp (seconds) when scan was captured.
        raw_points: Immutable tuple of raw (quality: int, raw_angle_deg: float, distance_mm: float).
                    This remains the authoritative sensor ground truth.
        cart_local_points: Immutable tuple of Point2D coordinates in vehicle rear-axle frame.
                           PROVISIONAL: Subject to future physical boresight calibration.
        filtering_stats: Immutable ScanFilteringStatistics describing filtering outcomes.
        dimensions: CartDimensions instance used for the provisional transformation.
        is_provisional: Always True until hardware orientation calibration is verified.
        valid_rays: Immutable tuple of surviving LidarRay entries sorted by normalized
                    sensor angle (PROVISIONAL; excludes all rejected/invalid measurements).
    """
    sequence_number: int
    timestamp_monotonic: float
    raw_points: Tuple[Tuple[int, float, float], ...]
    cart_local_points: Tuple[Point2D, ...]
    filtering_stats: ScanFilteringStatistics
    dimensions: CartDimensions = field(default_factory=CartDimensions)
    is_provisional: bool = True
    valid_rays: Tuple[LidarRay, ...] = ()
    external_obstacle_points: Tuple[Point2D, ...] = ()
    self_chassis_points: Tuple[Point2D, ...] = ()

    def __post_init__(self) -> None:
        if (
            not isinstance(self.sequence_number, int)
            or isinstance(self.sequence_number, bool)
            or self.sequence_number < 0
        ):
            raise ValueError(f"sequence_number must be non-negative integer, got {self.sequence_number}")
        if (
            not isinstance(self.timestamp_monotonic, (int, float))
            or isinstance(self.timestamp_monotonic, bool)
            or math.isnan(self.timestamp_monotonic)
            or math.isinf(self.timestamp_monotonic)
        ):
            raise ValueError(f"timestamp_monotonic must be finite real number, got {self.timestamp_monotonic}")

    @property
    def usable_point_count(self) -> int:
        """Count of valid, usable points surviving all quality and range filters."""
        return self.filtering_stats.valid_usable_points

    @property
    def raw_point_count(self) -> int:
        """Total count of raw measurement entries delivered to from_raw_scan()."""
        return self.filtering_stats.total_raw_points

    def is_fresh(
        self,
        max_age_s: float = DEFAULT_LIDAR_STALE_TIMEOUT_S,
        now_monotonic: Optional[float] = None,
    ) -> bool:
        """
        Determines whether the snapshot satisfies the monotonic freshness criteria.

        Args:
            max_age_s: Maximum allowable age in seconds (defaults to baseline 1.5s).
            now_monotonic: Optional monotonic clock override (for deterministic offline testing).

        Returns:
            True if (now - timestamp) <= max_age_s and timestamp is valid.
        """
        if (
            not isinstance(max_age_s, (int, float))
            or isinstance(max_age_s, bool)
            or not math.isfinite(max_age_s)
            or max_age_s <= 0.0
        ):
            return False
        current_time = now_monotonic if now_monotonic is not None else time.monotonic()
        if (
            not isinstance(current_time, (int, float))
            or isinstance(current_time, bool)
            or not math.isfinite(current_time)
        ):
            return False
        age = current_time - self.timestamp_monotonic
        return 0.0 <= age <= max_age_s

    def has_sufficient_points(self, min_points: int = 10) -> bool:
        """
        Validates whether snapshot possesses minimum point density.
        (Note: Point count alone does not prove complete angular environmental coverage).
        """
        return self.usable_point_count >= min_points

    def with_virtual_obstacles(
        self,
        virtual_local_points: Sequence[Point2D],
    ) -> LidarScanSnapshot:
        """
        Returns a new immutable `LidarScanSnapshot` augmented with external virtual
        obstacle points (e.g., short-term world-frame front ultrasonic detections
        transformed into the current cart-local frame).

        Safety Guarantees:
        - Appends ONLY to `external_obstacle_points` (collision constraints).
        - NEVER modifies `raw_points` or `valid_rays` (ultrasonic never fabricates
          360-degree LiDAR ray-level free-space coverage).
        """
        if not virtual_local_points:
            return self
        sanitized: List[Point2D] = []
        for pt in virtual_local_points:
            if (
                isinstance(pt, Point2D)
                and math.isfinite(pt.x)
                and math.isfinite(pt.y)
            ):
                sanitized.append(pt)
        if not sanitized:
            return self
        return LidarScanSnapshot(
            sequence_number=self.sequence_number,
            timestamp_monotonic=self.timestamp_monotonic,
            raw_points=self.raw_points,
            cart_local_points=self.cart_local_points,
            filtering_stats=self.filtering_stats,
            dimensions=self.dimensions,
            is_provisional=self.is_provisional,
            valid_rays=self.valid_rays,
            external_obstacle_points=self.external_obstacle_points + tuple(sanitized),
            self_chassis_points=self.self_chassis_points,
        )

    def without_self_return_rays(self) -> LidarScanSnapshot:
        """
        Returns a new immutable `LidarScanSnapshot` with `is_self_return == True`
        in-footprint chassis pin/bracket rays removed from `valid_rays`.
        Narrow `< max_angular_gap_deg` bracket pins flanked by verified external rays
        no longer create artificial occlusion locks, whereas wide self-occlusions still
        produce angular gaps exceeding `max_angular_gap_deg` and fail closed.
        """
        if not self.self_chassis_points or not any(r.is_self_return for r in self.valid_rays):
            return self
        ext_rays = tuple(r for r in self.valid_rays if not r.is_self_return)
        return LidarScanSnapshot(
            sequence_number=self.sequence_number,
            timestamp_monotonic=self.timestamp_monotonic,
            raw_points=self.raw_points,
            cart_local_points=self.cart_local_points,
            filtering_stats=self.filtering_stats,
            dimensions=self.dimensions,
            is_provisional=self.is_provisional,
            valid_rays=ext_rays,
            external_obstacle_points=self.external_obstacle_points,
            self_chassis_points=self.self_chassis_points,
        )

    @classmethod
    def from_raw_scan(
        cls,
        raw_scan: Sequence[Tuple[Union[int, float], Union[int, float], Union[int, float]]],
        sequence_number: int,
        timestamp_monotonic: Optional[float] = None,
        dimensions: Optional[CartDimensions] = None,
        min_range_m: float = DEFAULT_LIDAR_MIN_RANGE_M,
        max_range_m: float = DEFAULT_LIDAR_MAX_RANGE_M,
        min_quality: int = DEFAULT_LIDAR_MIN_QUALITY,
    ) -> LidarScanSnapshot:
        """
        Constructs an immutable LidarScanSnapshot from raw driver scan tuples.

        Performs:
        1. Numerical sanitization (rejects NaN, Inf, negative ranges, non-numerics).
        2. Configurable provisional range and quality filtering.
        3. Accounting of rejection causes.
        4. Computation of observed angular gap statistics without assuming dropped packets.
        5. Transformation into cart-local axle frame (marked PROVISIONAL).

        Args:
            raw_scan: Sequence of (quality, angle_deg, distance_mm) tuples from driver.
            sequence_number: Monotonically increasing scan sequence identifier.
            timestamp_monotonic: Monotonic timestamp. If None, uses time.monotonic().
            dimensions: CartDimensions (defaults to current confirmed/approximate config).
            min_range_m: Near-field chassis filter in meters.
            max_range_m: Maximum sensing horizon in meters.
            min_quality: Minimum optical pulse confidence.

        Returns:
            Fully populated, immutable LidarScanSnapshot.
        """
        t_mono = timestamp_monotonic if timestamp_monotonic is not None else time.monotonic()
        dims = dimensions or CartDimensions()

        raw_list: List[Tuple[int, float, float]] = []
        valid_local_points: List[Point2D] = []
        external_points_list: List[Point2D] = []
        self_points_list: List[Point2D] = []
        valid_rays_list: List[LidarRay] = []
        angles_deg: List[float] = []

        rej_near = 0
        rej_far = 0
        rej_qual = 0
        rej_numeric = 0
        total_input_count = 0

        min_range_mm = min_range_m * 1000.0
        max_range_mm = max_range_m * 1000.0

        for item in raw_scan:
            total_input_count += 1
            if not (isinstance(item, (tuple, list)) and len(item) >= 3):
                rej_numeric += 1
                continue

            q_raw, a_raw, d_raw = item[0], item[1], item[2]

            # Reject booleans explicitly (isinstance(True, int) is True in Python)
            if isinstance(q_raw, bool) or isinstance(a_raw, bool) or isinstance(d_raw, bool):
                rej_numeric += 1
                continue

            # Validate numerical types and finite real bounds
            try:
                q = int(q_raw)
                a = float(a_raw)
                d = float(d_raw)
            except (ValueError, TypeError):
                rej_numeric += 1
                continue

            if math.isnan(a) or math.isnan(d) or math.isinf(a) or math.isinf(d):
                rej_numeric += 1
                continue

            if d < 0.0 or a < 0.0:
                rej_numeric += 1
                continue

            # Store sanitized raw measurement tuple
            raw_list.append((q, a, d))

            # Apply quality filter
            if q < min_quality:
                rej_qual += 1
                continue

            # Apply range filters
            if d <= min_range_mm:
                rej_near += 1
                continue
            if d > max_range_mm:
                rej_far += 1
                continue

            # Surviving valid usable measurement
            norm_angle = a % 360.0
            angles_deg.append(norm_angle)
            d_m = d / 1000.0
            # Provisional transformation: axle frame +0.240m forward
            local_pt = lidar_polar_to_local(
                distance_m=d_m,
                angle=a,
                is_degrees=True,
                dimensions=dims,
            )
            self_hit = is_chassis_self_return(local_pt, dimensions=dims)
            valid_local_points.append(local_pt)
            if self_hit:
                self_points_list.append(local_pt)
            else:
                external_points_list.append(local_pt)
            valid_rays_list.append(
                LidarRay(
                    angle_deg=norm_angle,
                    range_m=d_m,
                    quality=q,
                    cart_local_point=local_pt,
                    is_self_return=self_hit,
                )
            )

        valid_rays_list.sort(key=lambda r: (r.angle_deg, r.range_m))

        # Compute angular gap statistics across surviving valid angles
        max_gap = 0.0
        mean_gap = 0.0
        if len(angles_deg) >= 2:
            sorted_angles = sorted(angles_deg)
            gaps: List[float] = []
            for i in range(len(sorted_angles) - 1):
                gaps.append(sorted_angles[i + 1] - sorted_angles[i])
            # Wrap-around gap between last and first
            wrap_gap = (360.0 - sorted_angles[-1]) + sorted_angles[0]
            gaps.append(wrap_gap)
            max_gap = max(gaps)
            mean_gap = sum(gaps) / len(gaps)
        elif len(angles_deg) == 1:
            max_gap = 360.0
            mean_gap = 360.0

        stats = ScanFilteringStatistics(
            total_raw_points=total_input_count,
            valid_usable_points=len(valid_local_points),
            rejected_near_field=rej_near,
            rejected_far_field=rej_far,
            rejected_low_quality=rej_qual,
            rejected_invalid_numeric=rej_numeric,
            max_angular_gap_deg=max_gap,
            mean_angular_gap_deg=mean_gap,
            self_chassis_points=len(self_points_list),
            external_usable_points=len(external_points_list),
        )

        return cls(
            sequence_number=sequence_number,
            timestamp_monotonic=t_mono,
            raw_points=tuple(raw_list),
            cart_local_points=tuple(valid_local_points),
            filtering_stats=stats,
            dimensions=dims,
            is_provisional=True,
            valid_rays=tuple(valid_rays_list),
            external_obstacle_points=tuple(external_points_list),
            self_chassis_points=tuple(self_points_list),
        )
