#!/usr/bin/env python3
"""
CartMate Shelf Arrival Verifier
===============================
Provides safe target-shelf arrival verification under longitudinal localization
uncertainty (e.g. supermarket parallel aisles where X is unconstrained).

Key Principles:
1. Proximity alone is NEVER sufficient to declare arrival.
2. Verified against expected approach heading, lateral corridor alignment (Y_obs vs target_y),
   and transverse physical surface structure (point count and width).
3. Requires multi-scan temporal stability (>= 3 consecutive scans) to reject moving
   obstacles (shoppers, carts) and transient sensor noise.
4. When evidence is insufficient under uncertainty, holds position (STOP) without
   blindly reversing or initiating avoidance turns into aisle walls.
"""

import math
from typing import Dict, List, Optional, Tuple, Any


class ShelfArrivalVerifier:
    def __init__(
        self,
        min_stable_scans: int = 3,
        max_dist_jitter_m: float = 0.04,
        min_cluster_pts: int = 5,
        min_surface_width_m: float = 0.25,
        min_arrival_dist_m: float = 0.25,
        max_arrival_dist_m: float = 0.70,
        max_heading_error_deg: float = 20.0,
        max_lateral_mismatch_m: float = 0.40,
    ):
        self.min_stable_scans = min_stable_scans
        self.max_dist_jitter_m = max_dist_jitter_m
        self.min_cluster_pts = min_cluster_pts
        self.min_surface_width_m = min_surface_width_m
        self.min_arrival_dist_m = min_arrival_dist_m
        self.max_arrival_dist_m = max_arrival_dist_m
        self.max_heading_error_deg = max_heading_error_deg
        self.max_lateral_mismatch_m = max_lateral_mismatch_m

        # Rolling distance history for temporal stability check
        self.dist_history: List[float] = []

    def reset(self):
        """Resets temporal stability history."""
        self.dist_history.clear()

    def verify_shelf(
        self,
        scan_data: Optional[List[Tuple[float, float, float]]],
        cart_pose: Dict[str, float],
        target_x: float,
        target_y: float,
        min_dist: float,
        heading_error: float,
        is_blocked: bool,
        has_longitudinal_uncertainty: bool,
    ) -> Tuple[bool, str]:
        """
        Evaluates whether a front obstacle under longitudinal uncertainty matches
        the intended target shelf.

        Returns:
            Tuple[bool, str]: (is_confirmed_shelf, diagnostic_reason)
        """
        # If localization is fully certain, this uncertainty verifier is not triggered
        if not has_longitudinal_uncertainty:
            return False, "LOCALIZATION_CERTAIN"

        # 1. Basic Obstacle and Arrival Distance Window Check
        if not is_blocked or scan_data is None:
            self.dist_history.clear()
            return False, "NO_FRONT_OBSTACLE"

        if min_dist < self.min_arrival_dist_m or min_dist > self.max_arrival_dist_m:
            self.dist_history.clear()
            return False, f"OBSTACLE_OUT_OF_ARRIVAL_WINDOW ({min_dist:.2f}m not in [{self.min_arrival_dist_m}, {self.max_arrival_dist_m}])"

        # 2. Criterion A: Approach Heading Alignment
        if abs(heading_error) > self.max_heading_error_deg:
            self.dist_history.clear()
            return False, f"HEADING_MISALIGNED ({heading_error:.1f}deg > {self.max_heading_error_deg}deg)"

        # 3. Extract Front Surface Obstacle Cluster
        cart_y = cart_pose.get("y", 0.0)
        cart_theta_rad = math.radians(cart_pose.get("theta", 0.0))

        cluster_pts = []
        for pt in scan_data:
            if len(pt) < 3:
                continue
            quality, angle_deg, dist_mm = pt[0], pt[1], pt[2]
            if dist_mm <= 60 or dist_mm > 8000:
                continue
            dist_m = dist_mm / 1000.0

            # Front cone: ±25° (335° to 25°)
            if angle_deg > 25.0 and angle_deg < 335.0:
                continue

            rad = math.radians(angle_deg)
            rx = dist_m * math.cos(rad)
            ry = dist_m * math.sin(rad)

            # In front corridor near min_dist (±15cm depth, ±40cm lateral corridor)
            if abs(rx - min_dist) <= 0.15 and abs(ry) <= 0.40:
                cluster_pts.append((rx, ry))

        # 4. Criterion B: Point Count and Surface Width (Transverse Structure)
        if len(cluster_pts) < self.min_cluster_pts:
            self.dist_history.clear()
            return False, f"INSUFFICIENT_CLUSTER_POINTS ({len(cluster_pts)} < {self.min_cluster_pts})"

        ry_vals = [p[1] for p in cluster_pts]
        surface_width = max(ry_vals) - min(ry_vals)
        if surface_width < self.min_surface_width_m:
            self.dist_history.clear()
            return False, f"NARROW_OBSTACLE_NOT_SHELF (width={surface_width:.2f}m < {self.min_surface_width_m}m)"

        # 5. Criterion C: Lateral Alignment with Intended Aisle Shelf (target_y)
        rx_med = sorted([p[0] for p in cluster_pts])[len(cluster_pts) // 2]
        ry_med = sorted(ry_vals)[len(ry_vals) // 2]
        y_obs_world = cart_y + rx_med * math.sin(cart_theta_rad) + ry_med * math.cos(cart_theta_rad)

        lateral_error = abs(y_obs_world - target_y)
        if lateral_error > self.max_lateral_mismatch_m:
            self.dist_history.clear()
            return False, f"LATERAL_CORRIDOR_MISMATCH (obs_y={y_obs_world:.2f}m vs target_y={target_y:.2f}m, err={lateral_error:.2f}m)"

        # 6. Criterion D: Multi-Scan Temporal Stability (Anti-Person / Anti-Moving Obstacle)
        self.dist_history.append(min_dist)
        if len(self.dist_history) > self.min_stable_scans:
            self.dist_history.pop(0)

        if len(self.dist_history) < self.min_stable_scans:
            return False, f"ACCUMULATING_STABILITY ({len(self.dist_history)}/{self.min_stable_scans})"

        jitter = max(self.dist_history) - min(self.dist_history)
        if jitter > self.max_dist_jitter_m:
            # Distance shifting between scans indicates moving obstacle / person
            self.dist_history.pop(0)
            return False, f"MOVING_OBSTACLE_JITTER ({jitter:.3f}m > {self.max_dist_jitter_m}m)"

        return True, f"STABLE_SHELF_CONFIRMED (pts={len(cluster_pts)}, w={surface_width:.2f}m, dist={min_dist:.2f}m)"
