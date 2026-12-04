"""
CartMate Navigation Geometry Module (Phase 2.1)
================================================
Provides a standalone, mathematically rigorous representation of the CartMate
chassis geometry, coordinate reference frames, bounding footprint, and spatial
transformations.

Coordinate Reference Conventions:
---------------------------------
All vehicle-local coordinates are defined relative to the REAR DRIVE AXLE CENTERLINE
at ground level:
- X positive (+X): Forward along the cart longitudinal centerline
- X negative (-X): Rearward behind the rear drive axle
- Y positive (+Y): Lateral left of the cart centerline (port)
- Y negative (-Y): Lateral right of the cart centerline (starboard)
- Theta positive (+θ): Counter-clockwise rotation (right-hand rule around +Z pointing up)
- Units: Meters for all linear distances, radians for all angular quantities.

Physical Measurements Provenance (Recorded 2026-11-22):
-------------------------------------------------------
- Wheel radius (r):       0.040 m  [CONFIRMED]
- Track width (d):        0.311 m  [CONFIRMED - rear drive wheel center-to-center]
- Cart width (W):         0.310 m  [APPROXIMATE - outside frame-to-frame width]
- Front overhang (x_f):   0.310 m  [APPROXIMATE - axle centerline to frontmost bumper]
- Rear overhang (x_r):    0.080 m  [APPROXIMATE - axle centerline to rearmost edge]
- LiDAR X offset (x_lid): +0.240 m [APPROXIMATE - forward offset from rear axle]
- LiDAR Y offset (y_lid):  0.000 m [ESTIMATED - on cart longitudinal centerline]

Footprint Boundaries (Cart-Local Axle Frame):
---------------------------------------------
- Front edge: X = +0.310 m
- Rear edge:  X = -0.080 m
- Left edge:  Y = +0.155 m (+W / 2)
- Right edge: Y = -0.155 m (-W / 2)
Total Cart Length = 0.390 m (0.310 m front + 0.080 m rear)
Total Cart Width  = 0.310 m (2 * 0.155 m)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

# Import centralized geometry parameters from config
try:
    from config import (
        WHEEL_RADIUS,
        TRACK_WIDTH,
        CART_WIDTH,
        FRONT_OVERHANG,
        REAR_OVERHANG,
        LIDAR_X_OFFSET,
        LIDAR_Y_OFFSET,
    )
except ImportError:
    # Fallback to confirmed 2026-11-22 physical measurements if config is unavailable
    WHEEL_RADIUS = 0.040
    TRACK_WIDTH = 0.311
    CART_WIDTH = 0.310
    FRONT_OVERHANG = 0.310
    REAR_OVERHANG = 0.080
    LIDAR_X_OFFSET = 0.240
    LIDAR_Y_OFFSET = 0.000


@dataclass(frozen=True)
class Point2D:
    """Immutable 2D spatial coordinate point (x, y) in meters."""
    x: float
    y: float

    def __post_init__(self) -> None:
        if not (isinstance(self.x, (int, float)) and isinstance(self.y, (int, float))):
            raise TypeError(f"Point coordinates must be numeric, got x={type(self.x)}, y={type(self.y)}")
        if math.isnan(self.x) or math.isnan(self.y) or math.isinf(self.x) or math.isinf(self.y):
            raise ValueError(f"Point coordinates must be finite real numbers, got ({self.x}, {self.y})")

    def as_tuple(self) -> Tuple[float, float]:
        """Returns point as (x, y) tuple."""
        return (self.x, self.y)

    def distance_to(self, other: Union[Point2D, Tuple[float, float]]) -> float:
        """Calculates Euclidean distance to another 2D point."""
        ox, oy = (other.x, other.y) if isinstance(other, Point2D) else other
        return math.hypot(self.x - ox, self.y - oy)

    def rotate(self, angle_rad: float) -> Point2D:
        """Rotates point around origin (0, 0) by angle_rad counter-clockwise."""
        cos_a = math.cos(angle_rad)
        sin_a = math.sin(angle_rad)
        return Point2D(
            x=self.x * cos_a - self.y * sin_a,
            y=self.x * sin_a + self.y * cos_a
        )

    def translate(self, dx: float, dy: float) -> Point2D:
        """Translates point by (dx, dy)."""
        return Point2D(x=self.x + dx, y=self.y + dy)

    def __add__(self, other: Union[Point2D, Tuple[float, float]]) -> Point2D:
        ox, oy = (other.x, other.y) if isinstance(other, Point2D) else other
        return Point2D(self.x + ox, self.y + oy)

    def __sub__(self, other: Union[Point2D, Tuple[float, float]]) -> Point2D:
        ox, oy = (other.x, other.y) if isinstance(other, Point2D) else other
        return Point2D(self.x - ox, self.y - oy)


@dataclass(frozen=True)
class Pose2D:
    """
    Immutable 2D vehicle pose representing position and orientation in a reference frame.
    
    Attributes:
        x: Position along X-axis in meters.
        y: Position along Y-axis in meters.
        theta: Heading angle in radians (counter-clockwise from +X axis).
    """
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def __post_init__(self) -> None:
        for val, name in ((self.x, 'x'), (self.y, 'y'), (self.theta, 'theta')):
            if not isinstance(val, (int, float)):
                raise TypeError(f"Pose {name} must be numeric, got {type(val)}")
            if math.isnan(val) or math.isinf(val):
                raise ValueError(f"Pose {name} must be a finite real number, got {val}")

    @property
    def theta_deg(self) -> float:
        """Returns heading in degrees."""
        return math.degrees(self.theta)

    @property
    def normalized_theta(self) -> float:
        """Returns heading angle normalized to (-pi, pi] radians."""
        angle = self.theta % (2.0 * math.pi)
        if angle > math.pi:
            angle -= 2.0 * math.pi
        elif angle <= -math.pi:
            angle += 2.0 * math.pi
        return angle

    def as_tuple(self) -> Tuple[float, float, float]:
        """Returns pose as (x, y, theta) tuple."""
        return (self.x, self.y, self.theta)

    def as_dict(self) -> Dict[str, float]:
        """Returns pose dictionary matching CartMate odometry conventions."""
        return {
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "theta": round(self.theta, 4),
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> Pose2D:
        """Constructs Pose2D from dictionary containing 'x', 'y', and 'theta'."""
        return cls(
            x=float(data.get("x", 0.0)),
            y=float(data.get("y", 0.0)),
            theta=float(data.get("theta", 0.0)),
        )

    @classmethod
    def from_tuple(cls, values: Tuple[float, float, float]) -> Pose2D:
        """Constructs Pose2D from (x, y, theta) tuple."""
        if len(values) != 3:
            raise ValueError(f"Expected 3-element tuple (x, y, theta), got {len(values)} elements")
        return cls(x=float(values[0]), y=float(values[1]), theta=float(values[2]))


@dataclass(frozen=True)
class CartDimensions:
    """
    Physical measurements and provenance metadata for the CartMate mobile base.
    All linear measurements in meters, angular measurements in radians.
    """
    wheel_radius: float = WHEEL_RADIUS
    track_width: float = TRACK_WIDTH
    cart_width: float = CART_WIDTH
    front_overhang: float = FRONT_OVERHANG
    rear_overhang: float = REAR_OVERHANG
    lidar_x_offset: float = LIDAR_X_OFFSET
    lidar_y_offset: float = LIDAR_Y_OFFSET
    lidar_yaw_offset: float = 0.0

    def __post_init__(self) -> None:
        # Validate that dimensions are positive physical lengths
        if self.wheel_radius <= 0:
            raise ValueError(f"wheel_radius must be positive, got {self.wheel_radius}")
        if self.track_width <= 0:
            raise ValueError(f"track_width must be positive, got {self.track_width}")
        if self.cart_width <= 0:
            raise ValueError(f"cart_width must be positive, got {self.cart_width}")
        if self.front_overhang <= 0:
            raise ValueError(f"front_overhang must be positive, got {self.front_overhang}")
        if self.rear_overhang < 0:
            raise ValueError(f"rear_overhang cannot be negative, got {self.rear_overhang}")

    @property
    def total_length(self) -> float:
        """Total cart length along X axis (front overhang + rear overhang)."""
        return self.front_overhang + self.rear_overhang

    @property
    def half_width(self) -> float:
        """Half of outside cart width (distance from centerline to left/right edge)."""
        return self.cart_width / 2.0

    @property
    def x_front(self) -> float:
        """Frontmost cart body boundary in axle frame (positive)."""
        return self.front_overhang

    @property
    def x_rear(self) -> float:
        """Rearmost cart body boundary in axle frame (negative)."""
        return -self.rear_overhang

    @property
    def y_left(self) -> float:
        """Leftmost cart body boundary in axle frame (positive)."""
        return self.half_width

    @property
    def y_right(self) -> float:
        """Rightmost cart body boundary in axle frame (negative)."""
        return -self.half_width

    @property
    def provenance(self) -> Dict[str, str]:
        """Documentation of measurement status per parameter."""
        return {
            "wheel_radius": "confirmed",
            "track_width": "confirmed",
            "cart_width": "approximate",
            "front_overhang": "approximate",
            "rear_overhang": "approximate",
            "lidar_x_offset": "approximate",
            "lidar_y_offset": "estimated",
            "lidar_yaw_offset": "unverified",
        }


class CartFootprint:
    """
    Oriented Bounding Polygon representation of the CartMate rectangular footprint.
    Relative to the rear drive axle centerline origin (0, 0).
    """

    def __init__(self, dimensions: Optional[CartDimensions] = None) -> None:
        self.dims = dimensions or CartDimensions()

    @property
    def x_front(self) -> float:
        return self.dims.x_front

    @property
    def x_rear(self) -> float:
        return self.dims.x_rear

    @property
    def y_left(self) -> float:
        return self.dims.y_left

    @property
    def y_right(self) -> float:
        return self.dims.y_right

    def local_bounding_box(self, margin: float = 0.0) -> Tuple[float, float, float, float]:
        """
        Returns (x_min, x_max, y_min, y_max) of cart footprint in axle-local frame,
        optionally expanded by safety margin.
        """
        if margin < 0.0:
            raise ValueError(f"Safety margin cannot be negative, got {margin}")
        return (
            self.dims.x_rear - margin,
            self.dims.x_front + margin,
            self.dims.y_right - margin,
            self.dims.y_left + margin,
        )

    def local_vertices(self, margin: float = 0.0) -> Tuple[Point2D, Point2D, Point2D, Point2D]:
        """
        Returns the 4 footprint corners in cart-local frame in counter-clockwise order:
        1. Front-Left  (+x_front, +y_left)
        2. Rear-Left   (+x_rear,  +y_left)
        3. Rear-Right  (+x_rear,  +y_right)
        4. Front-Right (+x_front, +y_right)
        """
        x_min, x_max, y_min, y_max = self.local_bounding_box(margin=margin)
        return (
            Point2D(x_max, y_max),  # Front-Left
            Point2D(x_min, y_max),  # Rear-Left
            Point2D(x_min, y_min),  # Rear-Right
            Point2D(x_max, y_min),  # Front-Right
        )

    def world_vertices(
        self, pose: Pose2D, margin: float = 0.0
    ) -> Tuple[Point2D, Point2D, Point2D, Point2D]:
        """
        Transforms all 4 cart footprint vertices into world coordinates given a cart pose.
        """
        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)
        local_pts = self.local_vertices(margin=margin)

        world_pts = []
        for pt in local_pts:
            # Rigid body transform: R * p + t
            wx = pose.x + pt.x * cos_t - pt.y * sin_t
            wy = pose.y + pt.x * sin_t + pt.y * cos_t
            world_pts.append(Point2D(wx, wy))

        return (world_pts[0], world_pts[1], world_pts[2], world_pts[3])

    def contains_point(
        self,
        point: Union[Point2D, Tuple[float, float]],
        pose: Pose2D,
        margin: float = 0.0,
    ) -> bool:
        """
        Determines whether a world coordinate point lies inside the cart's bounding footprint
        at the specified pose (with optional safety inflation margin).
        
        Uses exact inverse pose transformation into axle-local frame for O(1) rectangular check.
        """
        px, py = (point.x, point.y) if isinstance(point, Point2D) else point
        if not (isinstance(px, (int, float)) and isinstance(py, (int, float))):
            raise TypeError(f"Point coordinates must be numeric, got ({type(px)}, {type(py)})")
        if math.isnan(px) or math.isnan(py) or math.isinf(px) or math.isinf(py):
            raise ValueError(f"Point coordinates must be finite real numbers, got ({px}, {py})")

        # Transform world point into cart-local frame
        dx = px - pose.x
        dy = py - pose.y
        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)

        lx = dx * cos_t + dy * sin_t
        ly = -dx * sin_t + dy * cos_t

        x_min, x_max, y_min, y_max = self.local_bounding_box(margin=margin)
        return (x_min <= lx <= x_max) and (y_min <= ly <= y_max)

    def distance_to_point(
        self, point: Union[Point2D, Tuple[float, float]], pose: Pose2D
    ) -> float:
        """
        Calculates the Euclidean distance from a world point to the cart footprint boundary.
        Returns 0.0 if the point is strictly inside or on the boundary.
        """
        px, py = (point.x, point.y) if isinstance(point, Point2D) else point
        if not (isinstance(px, (int, float)) and isinstance(py, (int, float))):
            raise TypeError(f"Point coordinates must be numeric, got ({type(px)}, {type(py)})")
        if math.isnan(px) or math.isnan(py) or math.isinf(px) or math.isinf(py):
            raise ValueError(f"Point coordinates must be finite real numbers, got ({px}, {py})")

        # Transform to local frame
        dx = px - pose.x
        dy = py - pose.y
        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)

        lx = dx * cos_t + dy * sin_t
        ly = -dx * sin_t + dy * cos_t

        x_min, x_max, y_min, y_max = self.local_bounding_box(margin=0.0)

        # Distance to clamped box
        cx = max(x_min - lx, 0.0, lx - x_max)
        cy = max(y_min - ly, 0.0, ly - y_max)
        return math.hypot(cx, cy)


# =============================================================================
# Standalone Coordinate Transformation Functions
# =============================================================================

def local_to_world(point: Union[Point2D, Tuple[float, float]], pose: Pose2D) -> Point2D:
    """
    Transforms a point from cart-local coordinates (rear axle frame) to world coordinates.
    
    Formula:
        x_w = x_cart + x_local * cos(theta) - y_local * sin(theta)
        y_w = y_cart + x_local * sin(theta) + y_local * cos(theta)
    """
    lx, ly = (point.x, point.y) if isinstance(point, Point2D) else point
    if not (isinstance(lx, (int, float)) and isinstance(ly, (int, float))):
        raise TypeError(f"Point coordinates must be numeric, got ({type(lx)}, {type(ly)})")
    if math.isnan(lx) or math.isnan(ly) or math.isinf(lx) or math.isinf(ly):
        raise ValueError(f"Point coordinates must be finite real numbers, got ({lx}, {ly})")

    cos_t = math.cos(pose.theta)
    sin_t = math.sin(pose.theta)
    return Point2D(
        x=pose.x + lx * cos_t - ly * sin_t,
        y=pose.y + lx * sin_t + ly * cos_t,
    )


def world_to_local(point: Union[Point2D, Tuple[float, float]], pose: Pose2D) -> Point2D:
    """
    Transforms a point from world coordinates to cart-local coordinates (rear axle frame).
    
    Formula:
        dx = x_w - x_cart
        dy = y_w - y_cart
        x_local =  dx * cos(theta) + dy * sin(theta)
        y_local = -dx * sin(theta) + dy * cos(theta)
    """
    wx, wy = (point.x, point.y) if isinstance(point, Point2D) else point
    if not (isinstance(wx, (int, float)) and isinstance(wy, (int, float))):
        raise TypeError(f"Point coordinates must be numeric, got ({type(wx)}, {type(wy)})")
    if math.isnan(wx) or math.isnan(wy) or math.isinf(wx) or math.isinf(wy):
        raise ValueError(f"Point coordinates must be finite real numbers, got ({wx}, {wy})")

    dx = wx - pose.x
    dy = wy - pose.y
    cos_t = math.cos(pose.theta)
    sin_t = math.sin(pose.theta)
    return Point2D(
        x=dx * cos_t + dy * sin_t,
        y=-dx * sin_t + dy * cos_t,
    )


def lidar_to_local(
    point: Union[Point2D, Tuple[float, float]],
    dimensions: Optional[CartDimensions] = None,
) -> Point2D:
    """
    Transforms a point from LiDAR sensor Cartesian coordinates to cart-local coordinates.
    
    LiDAR Sensor Frame:
    - Origin: Center of the RPLiDAR optical assembly.
    - +X_s: Sensor forward (0 degrees scan angle)
    - +Y_s: Sensor left (90 degrees scan angle)
    
    Cart Frame:
    - Origin: Center of the rear drive axle.
    - Offset: +x_lidar forward, +y_lidar left
    """
    sx, sy = (point.x, point.y) if isinstance(point, Point2D) else point
    if not (isinstance(sx, (int, float)) and isinstance(sy, (int, float))):
        raise TypeError(f"Point coordinates must be numeric, got ({type(sx)}, {type(sy)})")
    if math.isnan(sx) or math.isnan(sy) or math.isinf(sx) or math.isinf(sy):
        raise ValueError(f"Point coordinates must be finite real numbers, got ({sx}, {sy})")

    dims = dimensions or CartDimensions()
    # Rotation if sensor is mounted with a yaw angle offset
    if dims.lidar_yaw_offset != 0.0:
        cos_y = math.cos(dims.lidar_yaw_offset)
        sin_y = math.sin(dims.lidar_yaw_offset)
        rx = sx * cos_y - sy * sin_y
        ry = sx * sin_y + sy * cos_y
    else:
        rx, ry = sx, sy

    return Point2D(
        x=rx + dims.lidar_x_offset,
        y=ry + dims.lidar_y_offset,
    )


def local_to_lidar(
    point: Union[Point2D, Tuple[float, float]],
    dimensions: Optional[CartDimensions] = None,
) -> Point2D:
    """
    Transforms a point from cart-local coordinates to LiDAR sensor Cartesian coordinates.
    Inverse of lidar_to_local.
    """
    lx, ly = (point.x, point.y) if isinstance(point, Point2D) else point
    if not (isinstance(lx, (int, float)) and isinstance(ly, (int, float))):
        raise TypeError(f"Point coordinates must be numeric, got ({type(lx)}, {type(ly)})")
    if math.isnan(lx) or math.isnan(ly) or math.isinf(lx) or math.isinf(ly):
        raise ValueError(f"Point coordinates must be finite real numbers, got ({lx}, {ly})")

    dims = dimensions or CartDimensions()
    dx = lx - dims.lidar_x_offset
    dy = ly - dims.lidar_y_offset

    if dims.lidar_yaw_offset != 0.0:
        cos_y = math.cos(-dims.lidar_yaw_offset)
        sin_y = math.sin(-dims.lidar_yaw_offset)
        return Point2D(
            x=dx * cos_y - dy * sin_y,
            y=dx * sin_y + dy * cos_y,
        )
    return Point2D(x=dx, y=dy)


def lidar_polar_to_local(
    distance_m: float,
    angle: float,
    is_degrees: bool = True,
    dimensions: Optional[CartDimensions] = None,
) -> Point2D:
    """
    Transforms a raw LiDAR polar reading (distance, angle) directly into cart-local coordinates.
    
    LiDAR Angle Convention:
    - 0 deg: Forward (+X_s)
    - 90 deg: Left (+Y_s)
    - 180 deg: Rear (-X_s)
    - 270 deg: Right (-Y_s)
    """
    if not (isinstance(distance_m, (int, float)) and isinstance(angle, (int, float))):
        raise TypeError(f"Measurement values must be numeric, got ({type(distance_m)}, {type(angle)})")
    if math.isnan(distance_m) or math.isnan(angle) or math.isinf(distance_m) or math.isinf(angle):
        raise ValueError(f"Measurement values must be finite real numbers, got ({distance_m}, {angle})")
    if distance_m < 0.0:
        raise ValueError(f"Distance cannot be negative, got {distance_m}")

    rad = math.radians(angle) if is_degrees else angle
    sx = distance_m * math.cos(rad)
    sy = distance_m * math.sin(rad)
    return lidar_to_local(Point2D(sx, sy), dimensions=dimensions)


def lidar_to_world(
    point: Union[Point2D, Tuple[float, float]],
    pose: Pose2D,
    dimensions: Optional[CartDimensions] = None,
) -> Point2D:
    """
    Transforms a point from LiDAR sensor coordinates directly to world coordinates
    using the current cart pose and LiDAR physical mounting offset.
    """
    local_pt = lidar_to_local(point, dimensions=dimensions)
    return local_to_world(local_pt, pose)


def lidar_polar_to_world(
    distance_m: float,
    angle: float,
    pose: Pose2D,
    is_degrees: bool = True,
    dimensions: Optional[CartDimensions] = None,
) -> Point2D:
    """
    Transforms a raw LiDAR polar reading directly to world coordinates given a cart pose.
    """
    local_pt = lidar_polar_to_local(distance_m, angle, is_degrees=is_degrees, dimensions=dimensions)
    return local_to_world(local_pt, pose)


# =============================================================================
# High-Level Geometry Facade
# =============================================================================

class CartGeometry:
    """
    High-level facade unifying cart dimensions, footprint representation,
    and geometric coordinate transformation functions.
    """

    def __init__(self, dimensions: Optional[CartDimensions] = None) -> None:
        self.dimensions = dimensions or CartDimensions()
        self.footprint = CartFootprint(self.dimensions)

    # Dimension properties forwarding
    @property
    def wheel_radius(self) -> float:
        return self.dimensions.wheel_radius

    @property
    def track_width(self) -> float:
        return self.dimensions.track_width

    @property
    def cart_width(self) -> float:
        return self.dimensions.cart_width

    @property
    def front_overhang(self) -> float:
        return self.dimensions.front_overhang

    @property
    def rear_overhang(self) -> float:
        return self.dimensions.rear_overhang

    @property
    def total_length(self) -> float:
        return self.dimensions.total_length

    @property
    def half_width(self) -> float:
        return self.dimensions.half_width

    @property
    def lidar_offset(self) -> Point2D:
        return Point2D(self.dimensions.lidar_x_offset, self.dimensions.lidar_y_offset)

    # Footprint methods forwarding
    def get_local_vertices(self, margin: float = 0.0) -> Tuple[Point2D, Point2D, Point2D, Point2D]:
        """Returns 4 local footprint corners (FL, RL, RR, FR)."""
        return self.footprint.local_vertices(margin=margin)

    def get_world_vertices(
        self, pose: Pose2D, margin: float = 0.0
    ) -> Tuple[Point2D, Point2D, Point2D, Point2D]:
        """Returns 4 world footprint corners transformed by cart pose."""
        return self.footprint.world_vertices(pose, margin=margin)

    def contains_point(
        self,
        point: Union[Point2D, Tuple[float, float]],
        pose: Pose2D,
        margin: float = 0.0,
    ) -> bool:
        """Checks if world point is inside the cart footprint."""
        return self.footprint.contains_point(point, pose, margin=margin)

    def distance_to_point(
        self, point: Union[Point2D, Tuple[float, float]], pose: Pose2D
    ) -> float:
        """Returns distance from world point to cart footprint boundary."""
        return self.footprint.distance_to_point(point, pose)

    # Transformation methods bound to this instance's dimensions
    def local_to_world(self, point: Union[Point2D, Tuple[float, float]], pose: Pose2D) -> Point2D:
        return local_to_world(point, pose)

    def world_to_local(self, point: Union[Point2D, Tuple[float, float]], pose: Pose2D) -> Point2D:
        return world_to_local(point, pose)

    def lidar_to_local(self, point: Union[Point2D, Tuple[float, float]]) -> Point2D:
        return lidar_to_local(point, self.dimensions)

    def local_to_lidar(self, point: Union[Point2D, Tuple[float, float]]) -> Point2D:
        return local_to_lidar(point, self.dimensions)

    def lidar_polar_to_local(
        self, distance_m: float, angle: float, is_degrees: bool = True
    ) -> Point2D:
        return lidar_polar_to_local(distance_m, angle, is_degrees=is_degrees, dimensions=self.dimensions)

    def lidar_to_world(self, point: Union[Point2D, Tuple[float, float]], pose: Pose2D) -> Point2D:
        return lidar_to_world(point, pose, self.dimensions)

    def lidar_polar_to_world(
        self, distance_m: float, angle: float, pose: Pose2D, is_degrees: bool = True
    ) -> Point2D:
        return lidar_polar_to_world(distance_m, angle, pose, is_degrees=is_degrees, dimensions=self.dimensions)


# Default module-level instance configured with CartMate physical dimensions
DEFAULT_CART_GEOMETRY = CartGeometry()
