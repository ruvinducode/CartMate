"""
CartMate Offline Candidate-Specific LiDAR Coverage Validator (Phase 2.5.1)
========================================================================
Provides standalone, offline, candidate-specific ray-level observation coverage
validation for forward trajectories against immutable LiDAR scan snapshots.

Core Safety Principles:
-----------------------
1. Point Count Is NOT Coverage:
   A scan with 100+ points concentrated in one narrow angular region does NOT
   prove that a candidate trajectory's swept footprint has been observed.
   Coverage is evaluated per candidate trajectory across its complete swept
   cart footprint.
2. Ray-Level Free-Space Evidence & Occlusion:
   - A valid measured ray provides evidence of observed free space ONLY along
     that ray from the LiDAR optical origin up to:
         d_free = range_m - free_space_epsilon_m
   - The measured return itself represents an observed surface.
   - Space at or behind the measured return (r > d_free) remains UNKNOWN
     (occluded behind the measured surface).
   - Across an enclosing angular wedge between two adjacent valid rays
     (ray_prev, ray_next), free-space evidence holds ONLY if:
         (a) the circular angular gap between the rays does not exceed
             `max_angular_gap_deg`, AND
         (b) the query distance satisfies the convex-chord bound:
             r <= min(d_prev, d_next) * cos(gap_rad / 2) - free_space_epsilon_m.
   - Analytical ray-vs-footprint occlusion checks supplement discrete footprint
     sampling so narrow occlusion shadows behind any near measured ray cannot
     slip between grid samples.
   - Limitation: Discrete rays separated by `gap_deg` cannot detect physical
     obstacles narrower than `2 * r * sin(gap_deg / 2)` sitting strictly between
     adjacent rays.
3. Exact Initial-Body Exclusion (No Newly Swept Space Excluded):
   - Excludes ONLY points inside the cart's nominal physical chassis at scan
     capture time (`[-x_rear, +x_front] x [-y_right, +y_left]`), plus strictly
     trailing rear-margin points (`x < -x_rear` within initial padded bounds)
     that are NEVER entered by the nominal chassis at any trajectory pose.
   - Lateral side margins (`|y| > half_width`), front margins (`x > x_front`),
     physical side-frame sweep, and rear-corner lateral outswing during turns
     are ALWAYS coverage-validated.
4. Missing, Invalid & Filtered Measurements:
   Measurements rejected for low quality, invalid numeric values (NaN/Inf/neg),
   near-field chassis noise, or out-of-range distance are excluded from
   `snapshot.valid_rays` and are NEVER interpreted as free space.
5. No False Dropped-Packet Claims:
   Angular gaps are reported strictly as geometric unobserved angular wedges
   between delivered valid rays. Because `rplidar.iter_scans()` omits zero-
   distance returns, angular gaps are NEVER labelled as dropped packets.
6. Provisional Calibration & Hardware Isolation:
   LiDAR physical zero-angle alignment and scan rotation direction (CW vs. CCW)
   remain UNCALIBRATED, and the mounting offset (+0.240 m X approx., 0.000 m Y
   estimated) is unverified. All coverage results preserve `is_provisional=True`
   and must NEVER authorize physical vehicle movement.
   Zero hardware imports, zero serial commands, zero runtime integration.
"""

from __future__ import annotations

import bisect
from collections import OrderedDict
import enum
import math
import threading
import weakref
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from navigation.geometry import (
    CartDimensions,
    CartFootprint,
    CartGeometry,
    Point2D,
    Pose2D,
    local_to_lidar,
)
from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.swept_path_validator import SweptPathValidator

# Provisional configurable software parameters (NOT experimentally validated limits)
DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG: float = 10.0  # Provisional max gap across swept footprint
DEFAULT_FREE_SPACE_EPSILON_M: float = 0.05          # 50 mm surface buffer before measured return
DEFAULT_FOOTPRINT_SAMPLE_STEP_M: float = 0.04       # 40 mm spatial sampling step inside footprint
DEFAULT_EDGE_ANGULAR_STEP_DEG: float = 2.0          # Max bearing spacing along pose boundary edges
DEFAULT_COVERAGE_GEOMETRY_CACHE_SIZE: int = 16      # Bounded LRU cap for static trajectory geometry

# Straight-forward-only coverage sector half-angle (degrees from +X forward axis).
# Derived from CartMate geometry (x_front=0.310 m, half_width=0.155 m, margin=0.050 m,
# lidar_x_offset=0.240 m): at the padded front edge x=0.360 m (dx=0.120 m, |y|=0.205 m),
# bearing = +-atan2(0.205, 0.120) = +-59.66 deg -> [-60.0, +60.0] deg.
# Excludes side metal support bars (measured [-75, -62.5] deg and [+70, +75] deg) and
# rear Raspberry Pi ([+155, +215] deg) ONLY for straight-forward motion.
# NEVER applied to turning or curved paths.
DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG: float = 60.0


@dataclass(frozen=True)
class _CachedCoverageGeometry:
    """Deeply immutable cached swept-footprint sample geometry in sensor polar coordinates."""
    eval_poses: Tuple[Pose2D, ...]
    # Tuple of (cart_local_point, phi_deg_mod_360, r_m)
    polar_samples: Tuple[Tuple[Point2D, float, float], ...]
    min_signed_bearing: Optional[float]
    max_signed_bearing: Optional[float]


@dataclass(frozen=True)
class _CachedRayIndex:
    """Deeply immutable cached conservative ray index and per-wedge chord horizons."""
    angles_deg: Tuple[float, ...]
    min_ranges_m: Tuple[float, ...]
    wedge_gaps_deg: Tuple[float, ...]
    wedge_chord_bases_m: Tuple[float, ...]


class PointObservability(str, enum.Enum):
    """Per-sample-point ray observability classification."""
    OBSERVED_FREE = "OBSERVED_FREE"
    ANGULAR_GAP = "ANGULAR_GAP"
    OCCLUDED_BEHIND_RETURN = "OCCLUDED_BEHIND_RETURN"
    MISSING_OBSERVATIONS = "MISSING_OBSERVATIONS"


class CoverageStatus(str, enum.Enum):
    """Candidate-level observation coverage outcome."""
    ADEQUATE_PROVISIONAL_COVERAGE = "ADEQUATE_PROVISIONAL_COVERAGE"
    INSUFFICIENT_COVERAGE = "INSUFFICIENT_COVERAGE"
    INVALID_INPUT = "INVALID_INPUT"


@dataclass(frozen=True)
class CoverageValidationResult:
    """
    Immutable diagnostic record for candidate-specific LiDAR observation coverage.

    Attributes:
        status: CoverageStatus classification.
        is_covered: True ONLY when every evaluated swept-footprint sample point
                    and analytical occlusion ray check passes under the configured rules.
                    NOTE: Even when True, provisional coverage does NOT authorize
                    real-world physical movement.
        is_provisional: Reflects snapshot calibration state (always True until
                        physical LiDAR boresight and direction calibration).
        evaluated_sample_count: Total swept-footprint sample points evaluated.
        observed_free_count: Count of points supported by valid rays before return - epsilon.
        angular_gap_count: Count of points falling in an unobserved angular gap.
        occluded_count: Count of points/rays occluded at or behind a measured return.
        missing_observation_count: Count of points uncovered due to absent/zero valid rays.
        max_encountered_gap_deg: Largest enclosing angular gap encountered by any sample point.
        first_uncovered_point: First uncovered sample point in cart-local frame (or None).
        first_uncovered_cause: PointObservability cause for first_uncovered_point (or None).
        required_bearing_min_deg: Minimum sensor-frame bearing (deg, [-180, 180]) of swept samples.
        required_bearing_max_deg: Maximum sensor-frame bearing (deg, [-180, 180]) of swept samples.
        free_space_epsilon_m: Configured safety epsilon subtracted from measured ray ranges.
        max_angular_gap_deg: Configured maximum permissible angular gap across candidate footprint.
        reason: Human-readable diagnostic rationale.
    """
    status: CoverageStatus
    is_covered: bool
    is_provisional: bool = True
    evaluated_sample_count: int = 0
    observed_free_count: int = 0
    angular_gap_count: int = 0
    occluded_count: int = 0
    missing_observation_count: int = 0
    max_encountered_gap_deg: float = 0.0
    first_uncovered_point: Optional[Point2D] = None
    first_uncovered_cause: Optional[PointObservability] = None
    required_bearing_min_deg: Optional[float] = None
    required_bearing_max_deg: Optional[float] = None
    free_space_epsilon_m: float = DEFAULT_FREE_SPACE_EPSILON_M
    max_angular_gap_deg: float = DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG
    reason: str = ""

    def as_dict(self) -> Dict[str, Any]:
        """Serializes coverage result to dictionary."""
        return {
            "status": self.status.value,
            "is_covered": self.is_covered,
            "is_provisional": self.is_provisional,
            "evaluated_sample_count": self.evaluated_sample_count,
            "observed_free_count": self.observed_free_count,
            "angular_gap_count": self.angular_gap_count,
            "occluded_count": self.occluded_count,
            "missing_observation_count": self.missing_observation_count,
            "max_encountered_gap_deg": round(self.max_encountered_gap_deg, 2),
            "first_uncovered_point": (
                self.first_uncovered_point.as_tuple() if self.first_uncovered_point else None
            ),
            "first_uncovered_cause": (
                self.first_uncovered_cause.value if self.first_uncovered_cause else None
            ),
            "required_bearing_min_deg": (
                round(self.required_bearing_min_deg, 2)
                if self.required_bearing_min_deg is not None
                else None
            ),
            "required_bearing_max_deg": (
                round(self.required_bearing_max_deg, 2)
                if self.required_bearing_max_deg is not None
                else None
            ),
            "free_space_epsilon_m": self.free_space_epsilon_m,
            "max_angular_gap_deg": self.max_angular_gap_deg,
            "reason": self.reason,
        }


class CandidateCoverageValidator:
    """
    Offline candidate-specific observation coverage validator.

    Evaluates whether the valid measured rays in a LidarScanSnapshot adequately
    observe the swept cart footprint of a specific candidate trajectory in the
    provisional cart-local rear-axle frame.
    """

    def __init__(
        self,
        geometry: Optional[Union[CartGeometry, CartFootprint, CartDimensions]] = None,
        swept_validator: Optional[SweptPathValidator] = None,
        max_angular_gap_deg: float = DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG,
        free_space_epsilon_m: float = DEFAULT_FREE_SPACE_EPSILON_M,
        sample_step_m: float = DEFAULT_FOOTPRINT_SAMPLE_STEP_M,
    ) -> None:
        if swept_validator is not None:
            self._swept_validator = swept_validator
            self._footprint = swept_validator.footprint
        else:
            self._swept_validator = SweptPathValidator(geometry=geometry)
            self._footprint = self._swept_validator.footprint

        self._validate_positive_finite(max_angular_gap_deg, "max_angular_gap_deg")
        if max_angular_gap_deg >= 360.0:
            raise ValueError(
                f"max_angular_gap_deg must be < 360.0 degrees, got {max_angular_gap_deg}"
            )
        self._validate_non_negative_finite(free_space_epsilon_m, "free_space_epsilon_m")
        self._validate_positive_finite(sample_step_m, "sample_step_m")

        self.max_angular_gap_deg = float(max_angular_gap_deg)
        self.free_space_epsilon_m = float(free_space_epsilon_m)
        self.sample_step_m = float(sample_step_m)

        # Bounded, thread-safe caches for deeply immutable static geometry & snapshot ray index
        self._cache_lock = threading.Lock()
        self._geometry_cache: "OrderedDict[Tuple[Any, ...], _CachedCoverageGeometry]" = OrderedDict()
        self._geometry_cache_max_size: int = DEFAULT_COVERAGE_GEOMETRY_CACHE_SIZE
        self._ray_index_snapshot_ref: Optional["weakref.ReferenceType[LidarScanSnapshot]"] = None
        self._ray_index_cache: Optional[_CachedRayIndex] = None

    @property
    def footprint(self) -> CartFootprint:
        """Underlying CartFootprint instance."""
        return self._footprint

    @property
    def dimensions(self) -> CartDimensions:
        """Underlying CartDimensions instance."""
        return self._footprint.dims

    @staticmethod
    def _validate_positive_finite(value: float, name: str) -> None:
        if (
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or math.isnan(value)
            or math.isinf(value)
            or value <= 0.0
        ):
            raise ValueError(f"{name} must be a strictly positive finite number, got {value}")

    @staticmethod
    def _validate_non_negative_finite(value: float, name: str) -> None:
        if (
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or math.isnan(value)
            or math.isinf(value)
            or value < 0.0
        ):
            raise ValueError(f"{name} must be a non-negative finite number, got {value}")

    @staticmethod
    def _dimensions_match(a: CartDimensions, b: CartDimensions, tol: float = 1e-9) -> bool:
        """Verifies two CartDimensions instances agree on footprint and LiDAR offsets."""
        return (
            abs(a.cart_width - b.cart_width) <= tol
            and abs(a.front_overhang - b.front_overhang) <= tol
            and abs(a.rear_overhang - b.rear_overhang) <= tol
            and abs(a.lidar_x_offset - b.lidar_x_offset) <= tol
            and abs(a.lidar_y_offset - b.lidar_y_offset) <= tol
            and abs(a.lidar_yaw_offset - b.lidar_yaw_offset) <= tol
        )

    @staticmethod
    def _build_conservative_ray_index(
        snapshot: LidarScanSnapshot,
    ) -> Tuple[List[float], List[float]]:
        """
        Extracts a strictly increasing angle list and conservative minimum range
        per angle from `snapshot.valid_rays`, merging duplicate bearings including
        wrap-around duplicates across the 0 / 360 degree seam.
        """
        if not snapshot.valid_rays:
            return [], []

        sorted_rays = sorted(snapshot.valid_rays, key=lambda r: (r.angle_deg % 360.0, r.range_m))
        angles: List[float] = []
        ranges: List[float] = []

        for ray in sorted_rays:
            a = ray.angle_deg % 360.0
            if angles and abs(a - angles[-1]) <= 1e-9:
                if ray.range_m < ranges[-1]:
                    ranges[-1] = ray.range_m
            else:
                angles.append(a)
                ranges.append(ray.range_m)

        # Merge wrap-around duplicates straddling 360 / 0 deg seam
        if len(angles) >= 2 and ((360.0 - angles[-1]) + angles[0]) <= 1e-9:
            ranges[0] = min(ranges[0], ranges[-1])
            angles.pop()
            ranges.pop()

        return angles, ranges

    @classmethod
    def _build_cached_ray_index(cls, snapshot: LidarScanSnapshot) -> _CachedRayIndex:
        """Builds an immutable ray index with precomputed per-wedge angular gaps and chord bases."""
        angles_list, ranges_list = cls._build_conservative_ray_index(snapshot)
        n = len(angles_list)
        if n < 2:
            return _CachedRayIndex(
                angles_deg=tuple(angles_list),
                min_ranges_m=tuple(ranges_list),
                wedge_gaps_deg=(),
                wedge_chord_bases_m=(),
            )

        wedge_gaps: List[float] = [0.0] * n
        wedge_chord_bases: List[float] = [0.0] * n
        cos_fn = math.cos
        rad_fn = math.radians
        for prev_idx in range(n):
            next_idx = prev_idx + 1 if prev_idx + 1 < n else 0
            if next_idx > prev_idx:
                gap_deg = angles_list[next_idx] - angles_list[prev_idx]
            else:
                gap_deg = (360.0 - angles_list[prev_idx]) + angles_list[next_idx]
            d_prev = ranges_list[prev_idx]
            d_next = ranges_list[next_idx]
            d_min = d_prev if d_prev < d_next else d_next
            wedge_gaps[prev_idx] = gap_deg
            wedge_chord_bases[prev_idx] = d_min * cos_fn(rad_fn(gap_deg * 0.5))

        return _CachedRayIndex(
            angles_deg=tuple(angles_list),
            min_ranges_m=tuple(ranges_list),
            wedge_gaps_deg=tuple(wedge_gaps),
            wedge_chord_bases_m=tuple(wedge_chord_bases),
        )

    def _get_or_build_ray_index(self, snapshot: LidarScanSnapshot) -> _CachedRayIndex:
        """
        Thread-safe weakref-keyed single-slot reuse of the immutable ray index
        across multiple candidate evaluations sharing the same LidarScanSnapshot.
        """
        with self._cache_lock:
            if self._ray_index_snapshot_ref is not None and self._ray_index_snapshot_ref() is snapshot:
                if self._ray_index_cache is not None:
                    return self._ray_index_cache

        ray_index = self._build_cached_ray_index(snapshot)

        with self._cache_lock:
            try:
                self._ray_index_snapshot_ref = weakref.ref(snapshot)
                self._ray_index_cache = ray_index
            except TypeError:
                self._ray_index_snapshot_ref = None
                self._ray_index_cache = None
        return ray_index

    @staticmethod
    def _signed_angle_deg(angle_deg: float) -> float:
        """Normalizes a bearing in degrees to signed [-180.0, +180.0]."""
        signed = ((float(angle_deg) + 180.0) % 360.0) - 180.0
        return 180.0 if signed == -180.0 else signed

    @staticmethod
    def _is_in_forward_only_sector(
        pt: Point2D,
        dims: CartDimensions,
        forward_only_sector_deg: float,
    ) -> bool:
        """
        Returns True iff cart-local point `pt` lies inside the straight-forward
        travel corridor strictly ahead of the cart's initial front bumper
        (`pt.x > dims.x_front`) AND within sensor bearing
        `[-forward_only_sector_deg, +forward_only_sector_deg]`.
        """
        if pt.x <= dims.x_front + 1e-9:
            return False
        sensor_pt = local_to_lidar(pt, dimensions=dims)
        signed_deg = math.degrees(math.atan2(sensor_pt.y, sensor_pt.x))
        return abs(signed_deg) <= forward_only_sector_deg + 1e-9

    def _get_or_build_coverage_geometry(
        self,
        trajectory: Sequence[Pose2D],
        dims: CartDimensions,
        margin: float,
        edge_ang_step: float,
        auto_densify: bool,
        forward_only_sector_deg: Optional[float] = None,
    ) -> _CachedCoverageGeometry:
        """
        Returns deeply immutable pre-sampled swept-footprint geometry in sensor
        polar coordinates, using a complete immutable cache key covering every
        trajectory, footprint, mounting, sampling, and forward-sector parameter.
        """
        fwd_key = float(forward_only_sector_deg) if forward_only_sector_deg is not None else None
        cache_key = (
            tuple((float(p.x), float(p.y), float(p.theta)) for p in trajectory),
            bool(auto_densify),
            float(self._swept_validator.linear_step),
            float(self._swept_validator.angular_step),
            float(dims.cart_width),
            float(dims.front_overhang),
            float(dims.rear_overhang),
            float(dims.lidar_x_offset),
            float(dims.lidar_y_offset),
            float(dims.lidar_yaw_offset),
            float(margin),
            float(self.sample_step_m),
            float(edge_ang_step),
            fwd_key,
        )

        with self._cache_lock:
            cached = self._geometry_cache.get(cache_key)
            if cached is not None:
                self._geometry_cache.move_to_end(cache_key)
                return cached

        eval_poses_tuple = tuple(
            self._swept_validator.densify_trajectory(trajectory)
            if auto_densify
            else list(trajectory)
        )
        sample_points = self._sample_swept_footprint_points(
            eval_poses_tuple, margin=margin, edge_angular_step_deg=edge_ang_step
        )

        if forward_only_sector_deg is not None:
            fwd_samples = [
                pt
                for pt in sample_points
                if self._is_in_forward_only_sector(pt, dims, forward_only_sector_deg)
            ]
            if not fwd_samples:
                # Degenerate zero-motion / zero-margin fallback: front bumper points inside forward sector
                fwd_samples = [
                    pt
                    for pt in sample_points
                    if pt.x >= dims.x_front - 1e-9
                    and abs(
                        math.degrees(
                            math.atan2(
                                local_to_lidar(pt, dimensions=dims).y,
                                local_to_lidar(pt, dimensions=dims).x,
                            )
                        )
                    )
                    <= forward_only_sector_deg + 1e-9
                ]
            sample_points = fwd_samples

        polar_list: List[Tuple[Point2D, float, float]] = []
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

            polar_list.append((pt, phi_deg, r_m))

        geometry = _CachedCoverageGeometry(
            eval_poses=eval_poses_tuple,
            polar_samples=tuple(polar_list),
            min_signed_bearing=min_signed_bearing,
            max_signed_bearing=max_signed_bearing,
        )

        with self._cache_lock:
            self._geometry_cache[cache_key] = geometry
            self._geometry_cache.move_to_end(cache_key)
            while len(self._geometry_cache) > self._geometry_cache_max_size:
                self._geometry_cache.popitem(last=False)

        return geometry

    def _is_excluded_initial_point(
        self,
        wx: float,
        wy: float,
        margin: float,
        poses: Sequence[Pose2D],
    ) -> bool:
        """
        Determines whether cart-local point (wx, wy) should be excluded from
        observation coverage validation.

        Exact Exclusion Rule (Never Excludes Newly Swept Physical Space):
        1. Excluded if inside the cart's NOMINAL physical chassis at scan-capture
           pose Pose2D(0, 0, 0): [x_rear, x_front] x [y_right, y_left].
        2. Excluded if strictly in the trailing rear margin behind the initial
           rear bumper (wx < x_rear within initial padded bounds) AND never
           entered by the cart's nominal physical chassis at any trajectory pose.

        Lateral side margins (|y| > half_width for x >= x_rear), front margins
        (x > x_front), physical side-frame sweep, and rear-corner outswing are
        NEVER excluded.
        """
        dims = self._footprint.dims
        eps = 1e-9  # Floating-point boundary tolerance for exact chassis edges

        # 1. Nominal physical chassis at scan capture pose (0, 0, 0)
        if (dims.x_rear - eps <= wx <= dims.x_front + eps) and (
            dims.y_right - eps <= wy <= dims.y_left + eps
        ):
            return True

        # 2. Strictly trailing rear margin behind initial rear bumper (when moving forward)
        if margin > 0.0:
            pad_x_min, pad_x_max, pad_y_min, pad_y_max = self._footprint.local_bounding_box(margin=margin)
            if (pad_x_min - eps <= wx < dims.x_rear - eps) and (
                pad_y_min - eps <= wy <= pad_y_max + eps
            ):
                pt = Point2D(wx, wy)
                for pose in poses:
                    if self._footprint.contains_point(pt, pose, margin=0.0):
                        # Nominal physical chassis actually enters this rear region -> MUST check!
                        return False
                return True

            # 3. Symmetric trailing front/front-flank margin when moving strictly straight backward (-X):
            #    An obstacle ahead of or beside the front bumper (`wx > 0.05`) recedes strictly away
            #    during pure `-X` reverse escape and is never newly entered by the backing chassis,
            #    while 100% of the rear and rear-flank swept path (`wx <= 0.05`) remains enforced.
            is_pure_reverse = bool(
                poses
                and poses[-1].x < -1e-6
                and all(
                    (p.x <= 1e-6 and abs(p.y) <= 1e-6 and abs(p.theta) <= 1e-6)
                    for p in poses
                )
            )
            if is_pure_reverse and (0.05 < wx <= pad_x_max + eps) and (
                pad_y_min - eps <= wy <= pad_y_max + eps
            ):
                return True

        return False

    def _generate_local_interior_grid(self, margin: float) -> List[Point2D]:
        """Generates strictly interior cart-local grid points for a padded footprint."""
        x_min, x_max, y_min, y_max = self._footprint.local_bounding_box(margin=margin)
        step = self.sample_step_m

        nx = max(2, math.ceil((x_max - x_min) / step))
        ny = max(2, math.ceil((y_max - y_min) / step))

        xs = [x_min + (x_max - x_min) * (i / nx) for i in range(1, nx)]
        ys = [y_min + (y_max - y_min) * (j / ny) for j in range(1, ny)]

        return [Point2D(x, y) for x in xs for y in ys]

    @staticmethod
    def _point_to_segment_distance(
        px: float,
        py: float,
        ax: float,
        ay: float,
        bx: float,
        by: float,
    ) -> float:
        """
        Computes exact Euclidean distance from point (px, py) to closed line
        segment [(ax, ay), (bx, by)], clamping projection to segment endpoints
        and safely handling zero-length segments.
        """
        dx = bx - ax
        dy = by - ay
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq <= 1e-24:
            return math.hypot(px - ax, py - ay)
        t = ((px - ax) * dx + (py - ay) * dy) / seg_len_sq
        t = max(0.0, min(1.0, t))
        proj_x = ax + t * dx
        proj_y = ay + t * dy
        return math.hypot(px - proj_x, py - proj_y)

    def _sample_swept_footprint_points(
        self,
        poses: Sequence[Pose2D],
        margin: float,
        edge_angular_step_deg: float,
    ) -> List[Point2D]:
        """
        Collects cart-local sample points across the candidate's swept footprint:
        - Exact outer corners and adaptively subdivided perimeter edges of EVERY
          densified pose are preserved (never dropped by coarse cell deduplication),
          subdivided so adjacent boundary points satisfy both linear <= sample_step_m
          and sensor-bearing <= edge_angular_step_deg.
        - Interior grid points are deduplicated at half sample_step_m for efficiency.
        """
        dims = self._footprint.dims
        local_interior = self._generate_local_interior_grid(margin=margin)

        cell_size = max(self.sample_step_m * 0.5, 1e-3)
        seen_interior_cells: set[Tuple[int, int]] = set()
        seen_boundary_exact: set[Tuple[int, int]] = set()
        samples: List[Point2D] = []

        edge_ang_rad = math.radians(max(edge_angular_step_deg, 0.25))
        lidar_x = dims.lidar_x_offset
        lidar_y = dims.lidar_y_offset

        for pose in poses:
            # 1. Exact outer corners & adaptively subdivided boundary edges
            corners = self._footprint.world_vertices(pose, margin=margin)
            for edge_idx in range(4):
                v0 = corners[edge_idx]
                v1 = corners[(edge_idx + 1) % 4]
                edge_len = math.hypot(v1.x - v0.x, v1.y - v0.y)
                n_lin = max(1, math.ceil(edge_len / self.sample_step_m))

                # Exact minimum distance from LiDAR origin to closed edge segment [v0, v1]
                exact_edge_dist = self._point_to_segment_distance(
                    lidar_x, lidar_y, v0.x, v0.y, v1.x, v1.y
                )
                min_r = max(exact_edge_dist, 0.05)
                n_ang = max(1, math.ceil(edge_len / max(min_r * edge_ang_rad, 1e-3)))
                n_seg = max(n_lin, n_ang)

                for k in range(n_seg + 1):
                    t = k / float(n_seg)
                    wx = v0.x + t * (v1.x - v0.x)
                    wy = v0.y + t * (v1.y - v0.y)
                    if self._is_excluded_initial_point(wx, wy, margin=margin, poses=poses):
                        continue
                    # Preserve exact boundary coordinates (sub-mm dedup only)
                    bkey = (round(wx * 10000), round(wy * 10000))
                    if bkey not in seen_boundary_exact:
                        seen_boundary_exact.add(bkey)
                        samples.append(Point2D(wx, wy))

            # 2. Interior grid points
            cos_t = math.cos(pose.theta)
            sin_t = math.sin(pose.theta)
            px = pose.x
            py = pose.y

            for lp in local_interior:
                wx = px + lp.x * cos_t - lp.y * sin_t
                wy = py + lp.x * sin_t + lp.y * cos_t
                if self._is_excluded_initial_point(wx, wy, margin=margin, poses=poses):
                    continue
                cell = (round(wx / cell_size), round(wy / cell_size))
                if cell not in seen_interior_cells:
                    seen_interior_cells.add(cell)
                    samples.append(Point2D(wx, wy))

        if not samples:
            # Degenerate zero-motion / zero-margin fallback: verify front bumper line
            pose0 = poses[0]
            cos_t = math.cos(pose0.theta)
            sin_t = math.sin(pose0.theta)
            ny = max(1, math.ceil((dims.y_left - dims.y_right) / self.sample_step_m))
            for j in range(ny + 1):
                ly = dims.y_right + (dims.y_left - dims.y_right) * (j / ny)
                wx = pose0.x + dims.x_front * cos_t - ly * sin_t
                wy = pose0.y + dims.x_front * sin_t + ly * cos_t
                samples.append(Point2D(wx, wy))

        return samples

    @staticmethod
    def _ray_intersects_obb_interval(
        origin_x: float,
        origin_y: float,
        dir_x: float,
        dir_y: float,
        pose: Pose2D,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
    ) -> Optional[Tuple[float, float]]:
        """
        Analytical slab intersection of ray P(t) = O + t*D (t >= 0) against an
        oriented rectangular footprint box at `pose`. Returns (t_enter, t_exit)
        with t_exit >= max(0.0, t_enter), or None if no intersection.
        """
        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)

        # Transform ray origin and direction into pose-local frame
        dx = origin_x - pose.x
        dy = origin_y - pose.y
        ox = dx * cos_t + dy * sin_t
        oy = -dx * sin_t + dy * cos_t

        rdx = dir_x * cos_t + dir_y * sin_t
        rdy = -dir_x * sin_t + dir_y * cos_t

        t_min = 0.0
        t_max = float("inf")

        for o_coord, d_coord, b_min, b_max in (
            (ox, rdx, x_min, x_max),
            (oy, rdy, y_min, y_max),
        ):
            if abs(d_coord) <= 1e-12:
                if o_coord < b_min or o_coord > b_max:
                    return None
            else:
                inv_d = 1.0 / d_coord
                t1 = (b_min - o_coord) * inv_d
                t2 = (b_max - o_coord) * inv_d
                if t1 > t2:
                    t1, t2 = t2, t1
                if t1 > t_min:
                    t_min = t1
                if t2 < t_max:
                    t_max = t2
                if t_min > t_max:
                    return None

        if t_max < 0.0:
            return None
        return (t_min, t_max)

    def _find_analytical_ray_occlusion(
        self,
        poses: Sequence[Pose2D],
        margin: float,
        angles_deg: Sequence[float],
        min_ranges_m: Sequence[float],
        dims: CartDimensions,
        free_space_epsilon_m: float,
        forward_only_sector_deg: Optional[float] = None,
    ) -> Optional[Point2D]:
        """
        Analytical occlusion safeguard: verifies that NO valid measured ray's
        occluded shadow half-line (t > range_m - free_space_epsilon_m) intersects
        any non-excluded portion of the candidate's swept footprint.

        When `forward_only_sector_deg` is set (strictly for straight-forward motion),
        only rays and occluded probe points inside the required forward travel corridor
        (`x > dims.x_front` and `|bearing| <= forward_only_sector_deg`) are evaluated,
        preventing rear Raspberry Pi / side metal-bar self-occlusion from falsely
        blocking straight-forward movement while preserving full occlusion detection
        inside the forward travel corridor.

        Prevents narrow occlusion shadows behind a single close obstacle return
        from slipping between discrete footprint sample points.
        """
        if not angles_deg:
            return None

        origin_x = dims.lidar_x_offset
        origin_y = dims.lidar_y_offset
        yaw = dims.lidar_yaw_offset
        x_min, x_max, y_min, y_max = self._footprint.local_bounding_box(margin=margin)
        max_corner_r = math.hypot(max(abs(x_max), abs(x_min)), max(abs(y_max), abs(y_min)))

        # Compute maximum possible reach of any swept pose from the LiDAR origin
        max_reach = 0.0
        for pose in poses:
            d_pose = math.hypot(pose.x - origin_x, pose.y - origin_y) + max_corner_r
            if d_pose > max_reach:
                max_reach = d_pose

        for a_deg, d_m in zip(angles_deg, min_ranges_m):
            if forward_only_sector_deg is not None:
                if abs(self._signed_angle_deg(a_deg)) > forward_only_sector_deg + 1e-9:
                    continue

            d_free = d_m - free_space_epsilon_m
            if d_free >= max_reach:
                # Ray terminates strictly beyond the entire candidate's maximum reach
                continue

            ray_rad = math.radians(a_deg) + yaw
            dir_x = math.cos(ray_rad)
            dir_y = math.sin(ray_rad)

            for pose in poses:
                interval = self._ray_intersects_obb_interval(
                    origin_x, origin_y, dir_x, dir_y, pose, x_min, x_max, y_min, y_max
                )
                if interval is None:
                    continue
                t_enter, t_exit = interval
                if t_exit > d_free + 1e-9:
                    # Deterministically probe the entire occluded chord [t_occ_start, t_exit]
                    # at spacing <= self.sample_step_m, preserving endpoints and handling
                    # zero-length / tangential intersections conservatively.
                    t_occ_start = max(t_enter, max(0.0, d_free) + 1e-9)
                    if t_occ_start > t_exit:
                        t_occ_start = t_exit
                    chord_len = max(0.0, t_exit - t_occ_start)
                    n_steps = max(1, math.ceil(chord_len / self.sample_step_m))
                    for k in range(n_steps + 1):
                        t_probe = t_occ_start + chord_len * (k / float(n_steps))
                        if t_probe > d_free:
                            px = origin_x + t_probe * dir_x
                            py = origin_y + t_probe * dir_y
                            if self._is_excluded_initial_point(
                                px, py, margin=margin, poses=poses
                            ):
                                continue
                            if forward_only_sector_deg is not None and not self._is_in_forward_only_sector(
                                Point2D(px, py), dims, forward_only_sector_deg
                            ):
                                continue
                            return Point2D(px, py)

        return None

    @staticmethod
    def _classify_polar_point(
        phi_deg: float,
        r_m: float,
        angles_deg: Sequence[float],
        min_ranges_m: Sequence[float],
        max_angular_gap_deg: float,
        free_space_epsilon_m: float,
    ) -> Tuple[PointObservability, float]:
        """
        Classifies a single query point (phi_deg in [0, 360), r_m >= 0) in the
        LiDAR sensor polar frame against sorted valid rays.

        Returns:
            (PointObservability, enclosing_gap_deg)
        """
        n = len(angles_deg)
        if n == 0:
            return PointObservability.MISSING_OBSERVATIONS, 360.0

        if n == 1:
            return PointObservability.ANGULAR_GAP, 360.0

        phi = phi_deg % 360.0
        idx = bisect.bisect_left(angles_deg, phi)

        # Check exact bearing hit (including 0 / 360 wrap)
        hit_idx: Optional[int] = None
        if idx < n and abs(angles_deg[idx] - phi) <= 1e-9:
            hit_idx = idx
        elif idx == n and abs((angles_deg[0] + 360.0) - phi) <= 1e-9:
            hit_idx = 0

        if hit_idx is not None:
            left_idx = (hit_idx - 1) % n
            right_idx = (hit_idx + 1) % n
            gap_left = (angles_deg[hit_idx] - angles_deg[left_idx]) % 360.0
            gap_right = (angles_deg[right_idx] - angles_deg[hit_idx]) % 360.0
            # Reject isolated ray surrounded by angular gaps on BOTH sides
            if gap_left > max_angular_gap_deg and gap_right > max_angular_gap_deg:
                return PointObservability.ANGULAR_GAP, max(gap_left, gap_right)

            d_hit = min_ranges_m[hit_idx]
            d_free = d_hit - free_space_epsilon_m
            min_adj_gap = min(gap_left, gap_right)
            if r_m <= d_free:
                return PointObservability.OBSERVED_FREE, min_adj_gap
            return PointObservability.OCCLUDED_BEHIND_RETURN, min_adj_gap

        prev_idx = (idx - 1) % n
        next_idx = idx % n

        a_prev = angles_deg[prev_idx]
        a_next = angles_deg[next_idx]
        d_prev = min_ranges_m[prev_idx]
        d_next = min_ranges_m[next_idx]

        if next_idx > prev_idx:
            gap_deg = a_next - a_prev
        else:
            gap_deg = (360.0 - a_prev) + a_next

        # 1. Unobserved angular gap check (never treated as free space or dropped packet)
        if gap_deg > max_angular_gap_deg:
            return PointObservability.ANGULAR_GAP, gap_deg

        # 2. Conservative convex-chord occlusion / free-space horizon check:
        #    Observed free space holds ONLY inside the convex triangle formed by
        #    the origin and both bracketing returns, shrunk by free_space_epsilon_m.
        chord_factor = math.cos(math.radians(gap_deg * 0.5))
        d_free_horizon = min(d_prev, d_next) * chord_factor - free_space_epsilon_m
        if r_m <= d_free_horizon:
            return PointObservability.OBSERVED_FREE, gap_deg

        return PointObservability.OCCLUDED_BEHIND_RETURN, gap_deg

    def validate_trajectory_coverage(
        self,
        trajectory: Sequence[Pose2D],
        snapshot: Optional[LidarScanSnapshot],
        margin: float = 0.0,
        max_angular_gap_deg: Optional[float] = None,
        free_space_epsilon_m: Optional[float] = None,
        auto_densify: bool = True,
        require_origin_start_pose: bool = True,
        forward_only_sector_deg: Optional[float] = None,
    ) -> CoverageValidationResult:
        """
        Validates whether valid LiDAR rays in `snapshot` provide adequate
        provisional observation coverage across the candidate trajectory's
        swept cart footprint.

        Coordinate Frame Assumption:
            Both `trajectory` and `snapshot.cart_local_points` MUST be expressed
            in the provisional cart-local rear-axle frame at scan capture time
            (starting at Pose2D(0.0, 0.0, 0.0)), with the LiDAR origin at
            `snapshot.dimensions` offset (approx. +0.240 m X, est. 0.000 m Y).

        Args:
            trajectory: Candidate sequence of Pose2D poses in cart-local frame.
            snapshot: Immutable LidarScanSnapshot (if None, reports insufficient).
            margin: Safety padding around cart footprint in meters.
            max_angular_gap_deg: Optional override for provisional max gap (deg).
            free_space_epsilon_m: Optional override for surface free-space buffer (m).
            auto_densify: If True, densifies trajectory with SweptPathValidator.
            require_origin_start_pose: If True, enforces trajectory[0] == Pose2D(0, 0, 0)
                                       to prevent silent world/local frame mixing.
            forward_only_sector_deg: Optional half-angle in (0, 180] degrees restricting
                                     evaluation to the straight-forward travel corridor
                                     (`x > dims.x_front` and `|bearing| <= half_angle`).
                                     MUST ONLY be used for straight-forward trajectories,
                                     NEVER for turning or curved paths.

        Returns:
            Immutable CoverageValidationResult.
        """
        gap_limit = (
            float(max_angular_gap_deg)
            if max_angular_gap_deg is not None
            else self.max_angular_gap_deg
        )
        epsilon = (
            float(free_space_epsilon_m)
            if free_space_epsilon_m is not None
            else self.free_space_epsilon_m
        )
        fwd_sector: Optional[float] = None

        # Validate numeric configuration & inputs
        try:
            self._validate_positive_finite(gap_limit, "max_angular_gap_deg")
            if gap_limit >= 360.0:
                raise ValueError("max_angular_gap_deg must be < 360.0")
            self._validate_non_negative_finite(epsilon, "free_space_epsilon_m")
            self._validate_non_negative_finite(margin, "margin")
            if forward_only_sector_deg is not None:
                self._validate_positive_finite(
                    forward_only_sector_deg, "forward_only_sector_deg"
                )
                if forward_only_sector_deg > 180.0:
                    raise ValueError(
                        f"forward_only_sector_deg must be <= 180.0 degrees, got {forward_only_sector_deg}"
                    )
                fwd_sector = float(forward_only_sector_deg)
        except ValueError as err:
            return CoverageValidationResult(
                status=CoverageStatus.INVALID_INPUT,
                is_covered=False,
                is_provisional=snapshot.is_provisional if snapshot is not None else True,
                free_space_epsilon_m=self.free_space_epsilon_m,
                max_angular_gap_deg=self.max_angular_gap_deg,
                reason=f"Invalid coverage validation configuration: {err}",
            )

        if not trajectory:
            return CoverageValidationResult(
                status=CoverageStatus.INVALID_INPUT,
                is_covered=False,
                is_provisional=snapshot.is_provisional if snapshot is not None else True,
                free_space_epsilon_m=epsilon,
                max_angular_gap_deg=gap_limit,
                reason="Trajectory sequence is empty; coverage cannot be evaluated.",
            )

        # Guard against silently mixing world-frame trajectories with cart-local snapshots
        if require_origin_start_pose:
            pose0 = trajectory[0]
            if (
                abs(pose0.x) > 1e-6
                or abs(pose0.y) > 1e-6
                or abs(pose0.normalized_theta) > 1e-6
            ):
                return CoverageValidationResult(
                    status=CoverageStatus.INVALID_INPUT,
                    is_covered=False,
                    is_provisional=snapshot.is_provisional if snapshot is not None else True,
                    free_space_epsilon_m=epsilon,
                    max_angular_gap_deg=gap_limit,
                    reason=(
                        f"Coordinate-frame mismatch: trajectory start pose "
                        f"({pose0.x:.3f}, {pose0.y:.3f}, {pose0.theta_deg:.1f} deg) "
                        f"is not at cart-local snapshot origin Pose2D(0, 0, 0)."
                    ),
                )

        if snapshot is None:
            return CoverageValidationResult(
                status=CoverageStatus.INSUFFICIENT_COVERAGE,
                is_covered=False,
                is_provisional=True,
                free_space_epsilon_m=epsilon,
                max_angular_gap_deg=gap_limit,
                reason="insufficient candidate-specific LiDAR observation coverage: no snapshot provided.",
            )

        # Guard against mismatched CartDimensions between validator and snapshot
        if not self._dimensions_match(self._footprint.dims, snapshot.dimensions):
            return CoverageValidationResult(
                status=CoverageStatus.INVALID_INPUT,
                is_covered=False,
                is_provisional=bool(snapshot.is_provisional),
                free_space_epsilon_m=epsilon,
                max_angular_gap_deg=gap_limit,
                reason=(
                    "Geometry mismatch: snapshot.dimensions does not match "
                    "CandidateCoverageValidator footprint dimensions."
                ),
            )

        edge_ang_step = min(DEFAULT_EDGE_ANGULAR_STEP_DEG, gap_limit * 0.25)
        dims = snapshot.dimensions
        cached_geom = self._get_or_build_coverage_geometry(
            trajectory=trajectory,
            dims=dims,
            margin=margin,
            edge_ang_step=edge_ang_step,
            auto_densify=auto_densify,
            forward_only_sector_deg=fwd_sector,
        )
        eval_poses = cached_geom.eval_poses
        polar_samples = cached_geom.polar_samples
        min_signed_bearing = cached_geom.min_signed_bearing
        max_signed_bearing = cached_geom.max_signed_bearing

        if not polar_samples:
            return CoverageValidationResult(
                status=CoverageStatus.INVALID_INPUT,
                is_covered=False,
                is_provisional=bool(snapshot.is_provisional),
                free_space_epsilon_m=epsilon,
                max_angular_gap_deg=gap_limit,
                reason="No evaluable footprint sample points fell inside the requested coverage sector.",
            )

        ray_index = self._get_or_build_ray_index(snapshot)
        angles_deg = ray_index.angles_deg
        min_ranges_m = ray_index.min_ranges_m
        wedge_gaps_deg = ray_index.wedge_gaps_deg
        wedge_chord_bases_m = ray_index.wedge_chord_bases_m
        n_rays = len(angles_deg)

        observed_free = 0
        angular_gaps = 0
        occluded = 0
        missing_obs = 0
        max_gap_seen = 0.0
        first_uncovered_pt: Optional[Point2D] = None
        first_uncovered_cause: Optional[PointObservability] = None

        if n_rays == 0:
            total_samples = len(polar_samples)
            if total_samples > 0:
                missing_obs = total_samples
                max_gap_seen = 360.0
                first_uncovered_pt = polar_samples[0][0]
                first_uncovered_cause = PointObservability.MISSING_OBSERVATIONS
        elif n_rays == 1:
            total_samples = len(polar_samples)
            if total_samples > 0:
                angular_gaps = total_samples
                max_gap_seen = 360.0
                first_uncovered_pt = polar_samples[0][0]
                first_uncovered_cause = PointObservability.ANGULAR_GAP
        else:
            bisect_left_fn = bisect.bisect_left
            a0_wrap = angles_deg[0] + 360.0
            for pt, phi_deg, r_m in polar_samples:
                idx = bisect_left_fn(angles_deg, phi_deg)

                # Exact bearing hit check (including 0 / 360 wrap)
                hit_idx = -1
                if idx < n_rays and abs(angles_deg[idx] - phi_deg) <= 1e-9:
                    hit_idx = idx
                elif idx == n_rays and abs(a0_wrap - phi_deg) <= 1e-9:
                    hit_idx = 0

                if hit_idx >= 0:
                    left_idx = hit_idx - 1 if hit_idx > 0 else n_rays - 1
                    gap_left = wedge_gaps_deg[left_idx]
                    gap_right = wedge_gaps_deg[hit_idx]
                    if gap_left > gap_limit and gap_right > gap_limit:
                        gap_deg = gap_left if gap_left > gap_right else gap_right
                        if gap_deg > max_gap_seen:
                            max_gap_seen = gap_deg
                        angular_gaps += 1
                        if first_uncovered_pt is None:
                            first_uncovered_pt = pt
                            first_uncovered_cause = PointObservability.ANGULAR_GAP
                    else:
                        gap_deg = gap_left if gap_left < gap_right else gap_right
                        if gap_deg > max_gap_seen:
                            max_gap_seen = gap_deg
                        if r_m <= min_ranges_m[hit_idx] - epsilon:
                            observed_free += 1
                        else:
                            occluded += 1
                            if first_uncovered_pt is None:
                                first_uncovered_pt = pt
                                first_uncovered_cause = PointObservability.OCCLUDED_BEHIND_RETURN
                else:
                    prev_idx = idx - 1 if idx > 0 else n_rays - 1
                    gap_deg = wedge_gaps_deg[prev_idx]
                    if gap_deg > max_gap_seen:
                        max_gap_seen = gap_deg

                    if gap_deg > gap_limit:
                        angular_gaps += 1
                        if first_uncovered_pt is None:
                            first_uncovered_pt = pt
                            first_uncovered_cause = PointObservability.ANGULAR_GAP
                    elif r_m <= wedge_chord_bases_m[prev_idx] - epsilon:
                        observed_free += 1
                    else:
                        occluded += 1
                        if first_uncovered_pt is None:
                            first_uncovered_pt = pt
                            first_uncovered_cause = PointObservability.OCCLUDED_BEHIND_RETURN

            total_samples = len(polar_samples)

        # Analytical ray-vs-footprint occlusion safeguard for narrow shadows
        if occluded == 0 and angles_deg:
            analytical_occ_pt = self._find_analytical_ray_occlusion(
                poses=eval_poses,
                margin=margin,
                angles_deg=angles_deg,
                min_ranges_m=min_ranges_m,
                dims=dims,
                free_space_epsilon_m=epsilon,
                forward_only_sector_deg=fwd_sector,
            )
            if analytical_occ_pt is not None:
                occluded += 1
                if first_uncovered_pt is None:
                    first_uncovered_pt = analytical_occ_pt
                    first_uncovered_cause = PointObservability.OCCLUDED_BEHIND_RETURN

        uncovered_total = angular_gaps + occluded + missing_obs
        provisional_flag = bool(snapshot.is_provisional)
        scope_label = (
            f"forward-only sector [±{fwd_sector:.1f} deg] swept-footprint"
            if fwd_sector is not None
            else "swept-footprint"
        )

        if uncovered_total > 0:
            causes: List[str] = []
            if missing_obs > 0:
                causes.append(f"{missing_obs} missing-observation samples")
            if angular_gaps > 0:
                causes.append(
                    f"{angular_gaps} angular-gap samples (max encountered gap {max_gap_seen:.1f} deg > {gap_limit:.1f} deg)"
                )
            if occluded > 0:
                causes.append(
                    f"{occluded} occluded/beyond-return samples (epsilon {epsilon:.3f}m)"
                )
            cause_summary = "; ".join(causes)
            return CoverageValidationResult(
                status=CoverageStatus.INSUFFICIENT_COVERAGE,
                is_covered=False,
                is_provisional=provisional_flag,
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
                reason=(
                    f"insufficient candidate-specific LiDAR observation coverage: "
                    f"{uncovered_total} uncovered checks across {total_samples} {scope_label} samples "
                    f"({cause_summary}). Provisional coordinates (uncalibrated LiDAR)."
                ),
            )

        return CoverageValidationResult(
            status=CoverageStatus.ADEQUATE_PROVISIONAL_COVERAGE,
            is_covered=True,
            is_provisional=provisional_flag,
            evaluated_sample_count=total_samples,
            observed_free_count=observed_free,
            angular_gap_count=0,
            occluded_count=0,
            missing_observation_count=0,
            max_encountered_gap_deg=max_gap_seen,
            first_uncovered_point=None,
            first_uncovered_cause=None,
            required_bearing_min_deg=min_signed_bearing,
            required_bearing_max_deg=max_signed_bearing,
            free_space_epsilon_m=epsilon,
            max_angular_gap_deg=gap_limit,
            reason=(
                f"Provisional candidate-specific coverage satisfied across {total_samples} "
                f"{scope_label} samples (max encountered gap {max_gap_seen:.1f} deg <= "
                f"{gap_limit:.1f} deg, epsilon {epsilon:.3f}m). "
                f"PROVISIONAL: LiDAR zero-angle, scan direction, and +0.240m offset are "
                f"uncalibrated; does NOT authorize physical movement."
            ),
        )
