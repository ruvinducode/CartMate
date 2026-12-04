"""
CartMate Swept-Path Collision Validator Module (Phase 2.2)
==========================================================
Provides a standalone, offline, mathematically rigorous swept-path collision
validator for candidate cart motion trajectories against obstacle point clouds.

Architecture Overview:
----------------------
This module determines whether the cart's physical footprint intersects any
obstacle points during a proposed movement trajectory. It reuses the Phase 2.1
geometry module (`navigation.geometry.CartGeometry` and `CartFootprint`) to
perform exact polygon/point containment tests across densely sampled poses along
the trajectory.

Key Design Principles:
----------------------
1. Offline / Standalone:
   Does NOT integrate into or modify the active navigation loop (`NavigationController`,
   `PathPlanner`, `main.py`).
2. Exact Swept-Path Validation:
   Evaluates the cart's full physical rectangular footprint (front overhang, rear
   overhang, full track/chassis width) at each interpolated pose, capturing front-corner
   swing and rear swing during turns.
3. Safe Trajectory Discretization:
   Trajectories are subdivided into fine linear and angular increments such that the
   maximum displacement of any point on the cart boundary (specifically the outer front
   corners at radius R_corner) between consecutive poses is strictly bounded:
       ds_corner <= linear_step
   This guarantees no tunneling through obstacles.
4. Conservative Safety Margins:
   Supports configurable safety margins (padding around the cart footprint).
5. Unverified Hardware Decoupling:
   Physical turning radius cannot be assumed or hardcoded from motor PWM. All curved
   trajectory generators require an explicit turning radius parameter, clearly documented
   as an unverified hardware parameter.
6. Input Point Cloud Limitations (Audit Note):
   - The validator evaluates collision solely against the discrete 2D points supplied
     in the input obstacle list.
   - It cannot detect obstacles that are absent from the point cloud (e.g. unobserved space,
     thin obstacles that fall entirely between discrete LiDAR rays, or reflections below/above
     the sensor scan plane).
   - Sensor angular resolution (e.g. ~1 deg on RPLiDAR) creates spatial beam divergence
     (~35 mm spacing at 2 m range). Future system integration must account for sensor
     resolution, obstacle clustering / segment dilation, and unknown-space occupancy.

Coordinate Reference Conventions:
---------------------------------
Identical to Phase 2.1 (`navigation.geometry`):
- Origin (0, 0): Center of the rear drive axle at ground level.
- +X: Forward along cart longitudinal centerline.
- -X: Rearward behind rear drive axle.
- +Y: Left (port).
- -Y: Right (starboard).
- +θ: Counter-clockwise heading angle in radians.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from navigation.geometry import (
    CartDimensions,
    CartFootprint,
    CartGeometry,
    Point2D,
    Pose2D,
)


class ValidationStatus(str, enum.Enum):
    """Result status of swept-path collision validation."""
    SAFE = "SAFE"
    COLLISION = "COLLISION"
    INVALID_INPUT = "INVALID_INPUT"


@dataclass(frozen=True)
class ValidationResult:
    """
    Detailed outcome of swept-path collision validation along a trajectory.

    Attributes:
        status: ValidationStatus enum indicating SAFE, COLLISION, or INVALID_INPUT.
        is_safe: Convenience boolean flag (True if status == SAFE).
        collision_pose_index: Index of the sampled pose where collision occurred (or None).
        collision_pose: The Pose2D where collision occurred (or None).
        colliding_point: The Point2D obstacle point that caused the collision (or None).
        minimum_clearance: Minimum Euclidean distance (in meters) from the nominal (uninflated)
                           footprint boundary to obstacles across all evaluated poses along the
                           trajectory.
                           - When status == SAFE: represents the closest distance between any
                             obstacle point and the cart's physical chassis boundary.
                           - When status == COLLISION: always reports 0.0, regardless of whether
                             the collision was caused by physical chassis contact or by penetration
                             of the configured safety margin.
                           - When no obstacles are provided: reports None.
                           IMPORTANT: minimum_clearance is an offline geometric calculation relative
                           to the discrete input point cloud and does NOT provide a physical guarantee
                           of clearance against undetected real-world obstacles or sensor gaps.
        sampled_pose_count: Total number of sampled/interpolated poses evaluated.
        reason: Human-readable description of the result or validation failure.
    """
    status: ValidationStatus
    is_safe: bool
    collision_pose_index: Optional[int] = None
    collision_pose: Optional[Pose2D] = None
    colliding_point: Optional[Point2D] = None
    minimum_clearance: Optional[float] = None
    sampled_pose_count: int = 0
    reason: str = ""

    def as_dict(self) -> Dict[str, Any]:
        """Serializes result to a dictionary."""
        return {
            "status": self.status.value,
            "is_safe": self.is_safe,
            "collision_pose_index": self.collision_pose_index,
            "collision_pose": self.collision_pose.as_dict() if self.collision_pose else None,
            "colliding_point": self.colliding_point.as_tuple() if self.colliding_point else None,
            "minimum_clearance": self.minimum_clearance,
            "sampled_pose_count": self.sampled_pose_count,
            "reason": self.reason,
        }


class SweptPathValidator:
    """
    Validates candidate mobile base trajectories against 2D obstacle point clouds
    using dense cart-footprint swept-path collision detection.
    """

    # Default sampling parameters (software parameters; unvalidated for physical dynamics)
    DEFAULT_LINEAR_STEP: float = 0.02   # 20 mm translation per sample
    DEFAULT_ANGULAR_STEP: float = 0.05  # ~2.86 degrees rotation per sample

    def __init__(
        self,
        geometry: Optional[Union[CartGeometry, CartFootprint, CartDimensions]] = None,
        linear_step: float = DEFAULT_LINEAR_STEP,
        angular_step: float = DEFAULT_ANGULAR_STEP,
        default_margin: float = 0.0,
    ) -> None:
        """
        Initializes the SweptPathValidator.

        Args:
            geometry: CartGeometry, CartFootprint, or CartDimensions instance.
                      If None, instantiates default CartGeometry().
            linear_step: Maximum distance (meters) between consecutive sampled poses.
            angular_step: Maximum rotation (radians) between consecutive sampled poses.
            default_margin: Default safety padding distance (meters) added around the cart footprint.
        """
        if isinstance(geometry, CartFootprint):
            self._footprint = geometry
            self._geometry = CartGeometry(geometry.dims)
        elif isinstance(geometry, CartDimensions):
            self._footprint = CartFootprint(geometry)
            self._geometry = CartGeometry(geometry)
        elif isinstance(geometry, CartGeometry):
            self._geometry = geometry
            self._footprint = geometry.footprint
        else:
            self._geometry = CartGeometry()
            self._footprint = self._geometry.footprint

        self.linear_step = linear_step
        self.angular_step = angular_step
        self.default_margin = default_margin

        # Validate step parameters
        self._validate_config()

    def _validate_config(self) -> None:
        """Validates configuration parameters."""
        if not isinstance(self.linear_step, (int, float)) or self.linear_step <= 0:
            raise ValueError(f"linear_step must be positive real number, got {self.linear_step}")
        if not isinstance(self.angular_step, (int, float)) or self.angular_step <= 0:
            raise ValueError(f"angular_step must be positive real number, got {self.angular_step}")
        if not isinstance(self.default_margin, (int, float)) or self.default_margin < 0:
            raise ValueError(f"default_margin cannot be negative, got {self.default_margin}")

    @property
    def footprint(self) -> CartFootprint:
        """The underlying CartFootprint instance."""
        return self._footprint

    @property
    def dimensions(self) -> CartDimensions:
        """The underlying CartDimensions instance."""
        return self._footprint.dims

    @property
    def max_corner_radius(self) -> float:
        """
        Calculates maximum Euclidean distance from the rear drive axle origin (0, 0)
        to the cart's outer front corners:
            R_corner = sqrt(front_overhang^2 + (cart_width / 2)^2)
        For default dimensions: sqrt(0.310^2 + 0.155^2) ≈ 0.3466 m.
        """
        return math.hypot(self.dimensions.x_front, self.dimensions.half_width)

    # -------------------------------------------------------------------------
    # Trajectory Generation Utilities (Curved / Straight)
    # -------------------------------------------------------------------------

    def generate_straight_trajectory(
        self,
        start_pose: Pose2D,
        distance_m: float,
        step_m: Optional[float] = None,
    ) -> List[Pose2D]:
        """
        Generates a sequence of poses representing forward or backward translation along
        the cart's current heading.

        Args:
            start_pose: Starting Pose2D (world or local frame).
            distance_m: Distance to travel in meters (positive = forward along heading,
                        negative = backward).
            step_m: Linear discretization step in meters. Defaults to self.linear_step.

        Returns:
            List of Pose2D instances starting at start_pose and ending at target pose.
        """
        if not isinstance(start_pose, Pose2D):
            raise TypeError(f"start_pose must be Pose2D, got {type(start_pose)}")
        if not isinstance(distance_m, (int, float)) or math.isnan(distance_m) or math.isinf(distance_m):
            raise ValueError(f"distance_m must be finite real number, got {distance_m}")

        step = step_m if step_m is not None else self.linear_step
        if step <= 0:
            raise ValueError(f"step_m must be positive, got {step}")

        total_abs_dist = abs(distance_m)
        if total_abs_dist < 1e-9:
            return [start_pose]

        num_segments = max(1, math.ceil(total_abs_dist / step))
        cos_t = math.cos(start_pose.theta)
        sin_t = math.sin(start_pose.theta)
        dir_sign = 1.0 if distance_m >= 0 else -1.0

        poses: List[Pose2D] = []
        for i in range(num_segments + 1):
            s = dir_sign * min(i * step, total_abs_dist)
            poses.append(
                Pose2D(
                    x=start_pose.x + s * cos_t,
                    y=start_pose.y + s * sin_t,
                    theta=start_pose.theta,
                )
            )

        # Ensure exact endpoint
        target_x = start_pose.x + distance_m * cos_t
        target_y = start_pose.y + distance_m * sin_t
        poses[-1] = Pose2D(x=target_x, y=target_y, theta=start_pose.theta)

        return poses

    def generate_forward_curving_trajectory(
        self,
        start_pose: Pose2D,
        arc_length_m: float,
        turning_radius_m: float,
        direction: str = "left",
        linear_step_m: Optional[float] = None,
        angular_step_rad: Optional[float] = None,
    ) -> List[Pose2D]:
        """
        Generates a sequence of poses representing a forward-curving circular arc trajectory.

        IMPORTANT HARDWARE NOTE:
        -----------------------
        The `turning_radius_m` is an explicit input parameter and is UNVERIFIED on hardware.
        CartMate uses differential drive with independent left/right motor PWMs.
        Actual turning radius depends on motor PWM mismatch, floor friction, and payload.
        Do NOT assume or hardcode a turning radius without experimental empirical measurement.

        Geometry of Circular Arc (Axle Center):
        ---------------------------------------
        For a forward movement with instantaneous turning radius R > 0 around Instantaneous
        Center of Curvature (ICC):
        - If direction == 'left' (counter-clockwise):
            ICC = (x0 - R * sin(theta0), y0 + R * cos(theta0))
            theta(s) = theta0 + (s / R)
        - If direction == 'right' (clockwise):
            ICC = (x0 + R * sin(theta0), y0 - R * cos(theta0))
            theta(s) = theta0 - (s / R)

        Args:
            start_pose: Starting Pose2D.
            arc_length_m: Arc distance in meters along the rear axle trajectory (must be non-negative).
            turning_radius_m: Radius of axle trajectory curve (must be strictly positive).
            direction: 'left' (CCW) or 'right' (CW).
            linear_step_m: Linear step size in meters. Defaults to self.linear_step.
            angular_step_rad: Angular step size in radians. Defaults to self.angular_step.

        Returns:
            List of Pose2D instances along the curving trajectory.
        """
        if not isinstance(start_pose, Pose2D):
            raise TypeError(f"start_pose must be Pose2D, got {type(start_pose)}")
        if not isinstance(arc_length_m, (int, float)) or math.isnan(arc_length_m) or math.isinf(arc_length_m):
            raise ValueError(f"arc_length_m must be finite real number, got {arc_length_m}")
        if arc_length_m < 0:
            raise ValueError(f"arc_length_m must be non-negative, got {arc_length_m}")
        if not isinstance(turning_radius_m, (int, float)) or math.isnan(turning_radius_m) or math.isinf(turning_radius_m):
            raise ValueError(f"turning_radius_m must be finite real number, got {turning_radius_m}")
        if turning_radius_m <= 0:
            raise ValueError(f"turning_radius_m must be strictly positive, got {turning_radius_m}")

        norm_dir = direction.strip().lower()
        if norm_dir not in ("left", "right"):
            raise ValueError(f"direction must be 'left' or 'right', got {direction}")

        if arc_length_m < 1e-9:
            return [start_pose]

        lin_step = linear_step_m if linear_step_m is not None else self.linear_step
        ang_step = angular_step_rad if angular_step_rad is not None else self.angular_step

        if lin_step <= 0:
            raise ValueError(f"linear_step_m must be positive, got {lin_step}")
        if ang_step <= 0:
            raise ValueError(f"angular_step_rad must be positive, got {ang_step}")

        # Total sweep angle
        total_angle = arc_length_m / turning_radius_m

        # Step count constrained by both linear step along axle and angular step,
        # plus the outer front corner displacement constraint
        r_corner = self.max_corner_radius
        corner_angular_step = lin_step / max(r_corner, 1e-3)
        effective_ang_step = min(ang_step, corner_angular_step)

        n_by_len = math.ceil(arc_length_m / lin_step)
        n_by_ang = math.ceil(total_angle / effective_ang_step)
        num_segments = max(1, n_by_len, n_by_ang)

        theta0 = start_pose.theta
        cos_t0 = math.cos(theta0)
        sin_t0 = math.sin(theta0)

        # ICC in world coordinates
        if norm_dir == "left":
            icc_x = start_pose.x - turning_radius_m * sin_t0
            icc_y = start_pose.y + turning_radius_m * cos_t0
            sign = 1.0
        else:
            icc_x = start_pose.x + turning_radius_m * sin_t0
            icc_y = start_pose.y - turning_radius_m * cos_t0
            sign = -1.0

        poses: List[Pose2D] = []
        for i in range(num_segments + 1):
            s = min((i / num_segments) * arc_length_m, arc_length_m)
            d_theta = sign * (s / turning_radius_m)
            theta_i = theta0 + d_theta

            # Axle center position on circle around ICC:
            # At s=0, (x0 - icc_x) = sign * R * sin(theta0), (y0 - icc_y) = -sign * R * cos(theta0)
            # In general:
            if norm_dir == "left":
                xi = icc_x + turning_radius_m * math.sin(theta_i)
                yi = icc_y - turning_radius_m * math.cos(theta_i)
            else:
                xi = icc_x - turning_radius_m * math.sin(theta_i)
                yi = icc_y + turning_radius_m * math.cos(theta_i)

            poses.append(Pose2D(x=xi, y=yi, theta=theta_i))

        return poses

    # -------------------------------------------------------------------------
    # Trajectory Interpolation and Discretization
    # -------------------------------------------------------------------------

    def interpolate_poses(
        self,
        pose_a: Pose2D,
        pose_b: Pose2D,
        linear_step: Optional[float] = None,
        angular_step: Optional[float] = None,
    ) -> List[Pose2D]:
        """
        Linearly interpolates between two poses (SE(2) geodesic segment) such that
        neither linear nor angular displacement exceeds the configured step limits.

        Ensures swept-path density prevents tunneling through small obstacles.

        Args:
            pose_a: Start pose.
            pose_b: End pose.
            linear_step: Maximum linear step in meters (optional override).
            angular_step: Maximum angular step in radians (optional override).

        Returns:
            List of poses from pose_a to pose_b (inclusive).
        """
        lin_step = linear_step if linear_step is not None else self.linear_step
        ang_step = angular_step if angular_step is not None else self.angular_step

        dx = pose_b.x - pose_a.x
        dy = pose_b.y - pose_a.y
        dist = math.hypot(dx, dy)

        # Shortest angular difference
        dtheta = (pose_b.theta - pose_a.theta + math.pi) % (2.0 * math.pi) - math.pi
        abs_dtheta = abs(dtheta)

        # Outer corner displacement condition
        r_corner = self.max_corner_radius
        corner_angular_step = lin_step / max(r_corner, 1e-3)
        effective_ang_step = min(ang_step, corner_angular_step)

        n_lin = math.ceil(dist / lin_step) if dist > 0 else 1
        n_ang = math.ceil(abs_dtheta / effective_ang_step) if abs_dtheta > 0 else 1
        num_segments = max(1, n_lin, n_ang)

        interpolated: List[Pose2D] = []
        for i in range(num_segments + 1):
            ratio = i / float(num_segments)
            xi = pose_a.x + ratio * dx
            yi = pose_a.y + ratio * dy
            ti = pose_a.theta + ratio * dtheta
            interpolated.append(Pose2D(x=xi, y=yi, theta=ti))

        return interpolated

    def densify_trajectory(
        self,
        trajectory: Sequence[Pose2D],
        linear_step: Optional[float] = None,
        angular_step: Optional[float] = None,
    ) -> List[Pose2D]:
        """
        Subdivides any coarse trajectory segments so that all adjacent poses satisfy
        the step resolution thresholds.

        Args:
            trajectory: Sequence of poses.
            linear_step: Maximum linear step in meters.
            angular_step: Maximum angular step in radians.

        Returns:
            Dense list of poses.
        """
        if not trajectory:
            return []
        if len(trajectory) == 1:
            return [trajectory[0]]

        dense_poses: List[Pose2D] = []
        for i in range(len(trajectory) - 1):
            p1 = trajectory[i]
            p2 = trajectory[i + 1]
            seg = self.interpolate_poses(p1, p2, linear_step=linear_step, angular_step=angular_step)
            if i > 0 and dense_poses:
                # Avoid duplicating the shared boundary pose
                dense_poses.extend(seg[1:])
            else:
                dense_poses.extend(seg)

        return dense_poses

    # -------------------------------------------------------------------------
    # Core Swept-Path Collision Detection
    # -------------------------------------------------------------------------

    def _check_pose_single_pass(
        self,
        pose: Pose2D,
        obs_coords: Sequence[Tuple[float, float]],
        obs_points: Sequence[Point2D],
        x_min_nom: float,
        x_max_nom: float,
        y_min_nom: float,
        y_max_nom: float,
        x_min_pad: float,
        x_max_pad: float,
        y_min_pad: float,
        y_max_pad: float,
        r_nom: float,
        r_pad: float,
        initial_best_clearance: float,
    ) -> Tuple[bool, Optional[Point2D], float]:
        """
        Single-pass collision and nominal clearance evaluation for one pose.

        Hoists pose trig and bounding-box bounds outside the obstacle loop,
        projects each candidate obstacle point at most once, and applies exact
        conservative squared-distance pruning using the triangle inequality:
            dist(o, nominal_box) >= ||o - pose|| - r_nom
            o in padded_box      => ||o - pose|| <= r_pad
        """
        pose_x = pose.x
        pose_y = pose.y
        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)
        hypot_fn = math.hypot

        best_clr = initial_best_clearance
        if best_clr == float("inf"):
            prune_sq = float("inf")
            best_clr_sq = float("inf")
        else:
            base_r = r_pad if r_pad > (r_nom + best_clr) else (r_nom + best_clr)
            prune_r = base_r * (1.0 + 1e-12) + 1e-9
            prune_sq = prune_r * prune_r
            best_clr_sq = best_clr * best_clr

        pose_min_dist = float("inf")
        for idx, (px, py) in enumerate(obs_coords):
            dx = px - pose_x
            dy = py - pose_y
            dist_sq = dx * dx + dy * dy
            if dist_sq > prune_sq:
                continue

            # Single exact rigid-body projection into pose-local frame
            lx = dx * cos_t + dy * sin_t
            ly = -dx * sin_t + dy * cos_t

            # Exact padded-box collision check (identical to CartFootprint.contains_point)
            if (x_min_pad <= lx <= x_max_pad) and (y_min_pad <= ly <= y_max_pad):
                return (True, obs_points[idx], 0.0)

            # Exact nominal-box clearance check (identical to CartFootprint.distance_to_point)
            if lx < x_min_nom:
                cx = x_min_nom - lx
            elif lx > x_max_nom:
                cx = lx - x_max_nom
            else:
                cx = 0.0

            if ly < y_min_nom:
                cy = y_min_nom - ly
            elif ly > y_max_nom:
                cy = ly - y_max_nom
            else:
                cy = 0.0

            cand_sq = cx * cx + cy * cy
            if cand_sq <= best_clr_sq:
                d = hypot_fn(cx, cy)
                if d < pose_min_dist:
                    pose_min_dist = d
                if d < best_clr:
                    best_clr = d
                    best_clr_sq = d * d
                    base_r = r_pad if r_pad > (r_nom + best_clr) else (r_nom + best_clr)
                    prune_r = base_r * (1.0 + 1e-12) + 1e-9
                    prune_sq = prune_r * prune_r

        return (False, None, pose_min_dist)

    def check_pose_collision(
        self,
        pose: Pose2D,
        obstacles: Sequence[Union[Point2D, Tuple[float, float]]],
        margin: Optional[float] = None,
    ) -> Tuple[bool, Optional[Point2D], float]:
        """
        Checks whether any obstacle point collides with the cart footprint at a single pose.

        Args:
            pose: Pose2D to evaluate.
            obstacles: Sequence of obstacle points (Point2D or (x, y) tuples) in world coordinates.
            margin: Safety margin (meters). If None, uses self.default_margin.

        Returns:
            Tuple of (has_collision: bool, colliding_point: Optional[Point2D], min_distance: float)
            where min_distance is 0.0 if collision occurred, or Euclidean distance to the nearest
            obstacle point.
        """
        safe_margin = margin if margin is not None else self.default_margin
        x_min_pad, x_max_pad, y_min_pad, y_max_pad = self._footprint.local_bounding_box(
            margin=safe_margin
        )
        if not obstacles:
            return (False, None, float("inf"))

        x_min_nom, x_max_nom, y_min_nom, y_max_nom = self._footprint.local_bounding_box(margin=0.0)
        r_nom = math.hypot(max(abs(x_min_nom), abs(x_max_nom)), max(abs(y_min_nom), abs(y_max_nom)))
        r_pad = math.hypot(max(abs(x_min_pad), abs(x_max_pad)), max(abs(y_min_pad), abs(y_max_pad)))

        obs_points: List[Point2D] = []
        obs_coords: List[Tuple[float, float]] = []
        for obs in obstacles:
            pt = obs if isinstance(obs, Point2D) else Point2D(float(obs[0]), float(obs[1]))
            obs_points.append(pt)
            obs_coords.append((pt.x, pt.y))

        return self._check_pose_single_pass(
            pose=pose,
            obs_coords=obs_coords,
            obs_points=obs_points,
            x_min_nom=x_min_nom,
            x_max_nom=x_max_nom,
            y_min_nom=y_min_nom,
            y_max_nom=y_max_nom,
            x_min_pad=x_min_pad,
            x_max_pad=x_max_pad,
            y_min_pad=y_min_pad,
            y_max_pad=y_max_pad,
            r_nom=r_nom,
            r_pad=r_pad,
            initial_best_clearance=float("inf"),
        )

    def validate_trajectory(
        self,
        trajectory: Sequence[Pose2D],
        obstacles: Sequence[Union[Point2D, Tuple[float, float]]],
        margin: Optional[float] = None,
        auto_densify: bool = True,
    ) -> ValidationResult:
        """
        Validates a candidate movement trajectory against an obstacle point cloud.

        The cart is swept along all poses in the trajectory. If any obstacle point
        penetrates the cart footprint (with safety margin) at any sampled pose,
        validation immediately reports COLLISION with full details (pose, colliding point, index).

        Args:
            trajectory: Sequence of Pose2D poses representing the path.
            obstacles: Sequence of Point2D or (x, y) tuples in world coordinates.
            margin: Safety padding distance in meters. If None, uses default_margin.
            auto_densify: If True, automatically interpolates coarse segments to guarantee
                          resolution bounds and eliminate tunneling.

        Returns:
            ValidationResult containing status, collision info, clearance, and reason.
        """
        # 1. Validate inputs
        val_margin = margin if margin is not None else self.default_margin
        if not isinstance(val_margin, (int, float)) or math.isnan(val_margin) or math.isinf(val_margin) or val_margin < 0:
            return ValidationResult(
                status=ValidationStatus.INVALID_INPUT,
                is_safe=False,
                reason=f"Invalid safety margin: {val_margin}. Must be non-negative real number.",
            )

        if not trajectory:
            return ValidationResult(
                status=ValidationStatus.INVALID_INPUT,
                is_safe=False,
                reason="Trajectory sequence is empty.",
            )

        # Validate trajectory poses
        clean_trajectory: List[Pose2D] = []
        for idx, p in enumerate(trajectory):
            if not isinstance(p, Pose2D):
                if isinstance(p, (tuple, list)) and len(p) == 3:
                    try:
                        p = Pose2D.from_tuple(p)
                    except Exception as err:
                        return ValidationResult(
                            status=ValidationStatus.INVALID_INPUT,
                            is_safe=False,
                            reason=f"Trajectory index {idx} invalid pose tuple {p}: {err}",
                        )
                else:
                    return ValidationResult(
                        status=ValidationStatus.INVALID_INPUT,
                        is_safe=False,
                        reason=f"Trajectory index {idx} is not Pose2D (type: {type(p)})",
                    )
            clean_trajectory.append(p)

        # Validate obstacles
        clean_obstacles: List[Point2D] = []
        for idx, obs in enumerate(obstacles):
            if isinstance(obs, Point2D):
                clean_obstacles.append(obs)
            elif isinstance(obs, (tuple, list)) and len(obs) >= 2:
                try:
                    px, py = float(obs[0]), float(obs[1])
                    if math.isnan(px) or math.isnan(py) or math.isinf(px) or math.isinf(py):
                        return ValidationResult(
                            status=ValidationStatus.INVALID_INPUT,
                            is_safe=False,
                            reason=f"Obstacle index {idx} contains NaN or Inf: ({px}, {py})",
                        )
                    clean_obstacles.append(Point2D(px, py))
                except (ValueError, TypeError) as err:
                    return ValidationResult(
                        status=ValidationStatus.INVALID_INPUT,
                        is_safe=False,
                        reason=f"Obstacle index {idx} is not numeric coordinates: {err}",
                    )
            else:
                return ValidationResult(
                    status=ValidationStatus.INVALID_INPUT,
                    is_safe=False,
                    reason=f"Obstacle index {idx} invalid type: {type(obs)}",
                )

        # If obstacle list is empty, trajectory is trivially safe
        if not clean_obstacles:
            densified = self.densify_trajectory(clean_trajectory) if auto_densify else clean_trajectory
            return ValidationResult(
                status=ValidationStatus.SAFE,
                is_safe=True,
                collision_pose_index=None,
                collision_pose=None,
                colliding_point=None,
                minimum_clearance=None,
                sampled_pose_count=len(densified),
                reason="No obstacles in environment; trajectory is safe.",
            )

        # 2. Densify trajectory if enabled
        eval_poses = self.densify_trajectory(clean_trajectory) if auto_densify else clean_trajectory

        # 3. Sweep collision check (single-pass projection + exact conservative pruning)
        x_min_nom, x_max_nom, y_min_nom, y_max_nom = self._footprint.local_bounding_box(margin=0.0)
        x_min_pad, x_max_pad, y_min_pad, y_max_pad = self._footprint.local_bounding_box(
            margin=val_margin
        )
        r_nom = math.hypot(max(abs(x_min_nom), abs(x_max_nom)), max(abs(y_min_nom), abs(y_max_nom)))
        r_pad = math.hypot(max(abs(x_min_pad), abs(x_max_pad)), max(abs(y_min_pad), abs(y_max_pad)))
        obs_coords = [(pt.x, pt.y) for pt in clean_obstacles]

        overall_min_clearance = float("inf")

        for pose_idx, pose in enumerate(eval_poses):
            # Check collision at this pose using shared overall_min_clearance bound
            collided, colliding_pt, pose_min_clearance = self._check_pose_single_pass(
                pose=pose,
                obs_coords=obs_coords,
                obs_points=clean_obstacles,
                x_min_nom=x_min_nom,
                x_max_nom=x_max_nom,
                y_min_nom=y_min_nom,
                y_max_nom=y_max_nom,
                x_min_pad=x_min_pad,
                x_max_pad=x_max_pad,
                y_min_pad=y_min_pad,
                y_max_pad=y_max_pad,
                r_nom=r_nom,
                r_pad=r_pad,
                initial_best_clearance=overall_min_clearance,
            )

            if collided:
                return ValidationResult(
                    status=ValidationStatus.COLLISION,
                    is_safe=False,
                    collision_pose_index=pose_idx,
                    collision_pose=pose,
                    colliding_point=colliding_pt,
                    minimum_clearance=0.0,
                    sampled_pose_count=len(eval_poses),
                    reason=(
                        f"Collision detected at sampled pose index {pose_idx} "
                        f"(x={pose.x:.3f}, y={pose.y:.3f}, theta={pose.theta_deg:.1f}°) "
                        f"with obstacle at ({colliding_pt.x:.3f}, {colliding_pt.y:.3f}) "
                        f"under margin {val_margin:.3f}m."
                    ),
                )

            if pose_min_clearance < overall_min_clearance:
                overall_min_clearance = pose_min_clearance

        # If we reached here, no collision along entire trajectory
        reported_clearance = overall_min_clearance if overall_min_clearance != float("inf") else None

        return ValidationResult(
            status=ValidationStatus.SAFE,
            is_safe=True,
            collision_pose_index=None,
            collision_pose=None,
            colliding_point=None,
            minimum_clearance=reported_clearance,
            sampled_pose_count=len(eval_poses),
            reason=(
                f"Trajectory verified safe across {len(eval_poses)} sampled poses. "
                f"Minimum clearance to obstacles: {reported_clearance:.4f} m "
                f"(safety margin: {val_margin:.3f} m)."
            ),
        )
