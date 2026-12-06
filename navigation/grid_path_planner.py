#!/usr/bin/env python3
"""
CartMate Global Occupancy-Grid A* Path Planner (LiDAR + Ultrasonic Fusion)
===========================================================================
Plans the shortest, obstacle-free, M-Line-preferring path BEFORE starting motors
when an MQTT order arrives, continuously fuses live 360-degree LiDAR scans and
front ultrasonic detections into a persistent world-frame occupancy grid, and
replans in real time (< 15 ms on Raspberry Pi) whenever obstacles appear or
ultrasonic recovery displaces the cart.

Key Properties:
- Coordinate frame: World X (forward), World Y (left), Theta (CCW degrees).
- Resolution: 0.05 m (5 cm) cells with vectorized NumPy obstacle inflation.
- Hard inflation radius: physical cart half-width (0.155 m) + safety margin.
- Soft clearance halo: gently pushes paths away from walls & dead-end pockets.
- M-Line preference: keeps paths straight along the locked start->goal line
  (`y = 0` for X-only MQTT orders) and returns immediately after bypassing any obstacle.
- Line-of-sight string-pulling smoothing: converts grid cells into clean,
  shortest straight segments for smooth Pure-Pursuit carrot tracking.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from navigation.lidar_scan_snapshot import LidarScanSnapshot


@dataclass(frozen=True)
class PlannedPathResult:
    """Immutable snapshot of a planned global path."""

    waypoints: Tuple[Tuple[float, float], ...]
    total_length_m: float
    is_valid: bool
    reason: str
    goal_adjusted: bool = False
    plan_count: int = 0


class GridPathPlanner:
    """
    Fast 2D Occupancy-Grid + Weighted A* Shortest-Path Planner with LiDAR ray-traced
    free-space clearing, ultrasonic virtual obstacle fusion, and Pure-Pursuit carrot extraction.
    """

    def __init__(
        self,
        resolution_m: float = 0.05,
        hard_inflation_m: float = 0.26,
        soft_inflation_m: float = 0.33,
        mline_weight: float = 1.50,
        soft_cost_weight: float = 0.85,
        max_lidar_range_m: float = 5.5,
        min_lidar_range_m: float = 0.16,
        occupancy_hit_inc: float = 1.15,
        occupancy_free_dec: float = 0.45,
        occupancy_max: float = 5.0,
        occupancy_threshold: float = 1.6,
        us_obstacle_radius_m: float = 0.08,
        us_obstacle_ttl_s: float = 6.0,
    ):
        self.resolution_m = float(resolution_m)
        self.hard_inflation_m = float(hard_inflation_m)
        self.soft_inflation_m = max(self.hard_inflation_m + 0.05, float(soft_inflation_m))
        self.mline_weight = float(mline_weight)
        self.soft_cost_weight = float(soft_cost_weight)
        self.max_lidar_range_m = float(max_lidar_range_m)
        self.min_lidar_range_m = float(min_lidar_range_m)
        self.occupancy_hit_inc = float(occupancy_hit_inc)
        self.occupancy_free_dec = float(occupancy_free_dec)
        self.occupancy_max = float(occupancy_max)
        self.occupancy_threshold = float(occupancy_threshold)
        self.us_obstacle_radius_m = float(us_obstacle_radius_m)
        self.us_obstacle_ttl_s = float(us_obstacle_ttl_s)

        # Grid geometry (initialized per order via reset_for_order)
        self.origin_x: float = -1.5
        self.origin_y: float = -2.0
        self.width: int = 120
        self.height: int = 80
        self._occ: np.ndarray = np.zeros((self.height, self.width), dtype=np.float32)

        # Ultrasonic virtual obstacles stamped into the grid: list of (wx, wy, expires_at)
        self._us_obstacles: List[Tuple[float, float, float]] = []

        # Cached inflated masks (recomputed lazily when map is dirty)
        self._dirty: bool = True
        self._hard_blocked: np.ndarray = np.zeros((self.height, self.width), dtype=bool)
        self._soft_penalty: np.ndarray = np.zeros((self.height, self.width), dtype=np.float32)

        # Precompute circular dilation offsets in grid coordinates
        self._hard_offsets: List[Tuple[int, int]] = self._build_disk_offsets(self.hard_inflation_m)
        self._soft_ring_offsets: List[Tuple[int, int, float]] = self._build_soft_ring_offsets(
            self.hard_inflation_m, self.soft_inflation_m
        )

        # Locked M-Line reference frame (start -> goal)
        self.start_x: float = 0.0
        self.start_y: float = 0.0
        self.goal_x: float = 0.0
        self.goal_y: float = 0.0
        self.u_fwd: Tuple[float, float] = (1.0, 0.0)
        self.u_lat: Tuple[float, float] = (0.0, 1.0)
        self.mline_len_m: float = 0.0

        # Active plan state
        self.scans_fused: int = 0
        self.plan_count: int = 0
        self.last_plan_time: float = 0.0
        self.active_path: Tuple[Tuple[float, float], ...] = ()
        self.last_plan_result: Optional[PlannedPathResult] = None

    def _build_disk_offsets(self, radius_m: float) -> List[Tuple[int, int]]:
        r_cells = int(math.ceil(radius_m / self.resolution_m))
        offsets: List[Tuple[int, int]] = []
        r2 = (radius_m + 1e-6) ** 2
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                if (dx * self.resolution_m) ** 2 + (dy * self.resolution_m) ** 2 <= r2:
                    offsets.append((dy, dx))
        return offsets

    def _build_soft_ring_offsets(
        self, inner_r_m: float, outer_r_m: float
    ) -> List[Tuple[int, int, float]]:
        r_cells = int(math.ceil(outer_r_m / self.resolution_m))
        offsets: List[Tuple[int, int, float]] = []
        span = max(1e-3, outer_r_m - inner_r_m)
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                dist = math.hypot(dx * self.resolution_m, dy * self.resolution_m)
                if inner_r_m < dist <= outer_r_m:
                    # Linearly decays from 1.0 right outside hard margin to 0.0 at soft edge
                    weight = max(0.0, min(1.0, (outer_r_m - dist) / span))
                    offsets.append((dy, dx, weight))
        return offsets

    def reset_for_order(
        self,
        start_x: float,
        start_y: float,
        goal_x: float,
        goal_y: float,
        margin_x_m: float = 1.6,
        margin_y_m: float = 2.0,
    ) -> None:
        """Initializes a clean occupancy grid bounding the start->goal corridor."""
        self.start_x = float(start_x)
        self.start_y = float(start_y)
        self.goal_x = float(goal_x)
        self.goal_y = float(goal_y)

        dx = self.goal_x - self.start_x
        dy = self.goal_y - self.start_y
        self.mline_len_m = math.hypot(dx, dy)
        if self.mline_len_m > 1e-6:
            self.u_fwd = (dx / self.mline_len_m, dy / self.mline_len_m)
        else:
            self.u_fwd = (1.0, 0.0)
        self.u_lat = (-self.u_fwd[1], self.u_fwd[0])

        min_x = min(self.start_x, self.goal_x) - margin_x_m
        max_x = max(self.start_x, self.goal_x) + margin_x_m
        min_y = min(self.start_y, self.goal_y) - margin_y_m
        max_y = max(self.start_y, self.goal_y) + margin_y_m

        self.origin_x = math.floor(min_x / self.resolution_m) * self.resolution_m
        self.origin_y = math.floor(min_y / self.resolution_m) * self.resolution_m
        self.width = max(40, min(320, int(math.ceil((max_x - self.origin_x) / self.resolution_m)) + 1))
        self.height = max(40, min(320, int(math.ceil((max_y - self.origin_y) / self.resolution_m)) + 1))

        self._occ = np.zeros((self.height, self.width), dtype=np.float32)
        self._hard_blocked = np.zeros((self.height, self.width), dtype=bool)
        self._soft_penalty = np.zeros((self.height, self.width), dtype=np.float32)
        self._us_obstacles = []
        self._dirty = True
        self.scans_fused = 0
        self.plan_count = 0
        self.last_plan_time = 0.0
        self.active_path = ()
        self.last_plan_result = None

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        gx = int(math.floor((wx - self.origin_x) / self.resolution_m))
        gy = int(math.floor((wy - self.origin_y) / self.resolution_m))
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        wx = self.origin_x + (gx + 0.5) * self.resolution_m
        wy = self.origin_y + (gy + 0.5) * self.resolution_m
        return wx, wy

    def _in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width and 0 <= gy < self.height

    def update_from_lidar(
        self,
        snapshot: Optional[LidarScanSnapshot],
        cart_pose: Dict[str, float],
        *,
        filter_self_return_pins: bool = True,
    ) -> None:
        """
        Fuses a fresh 360-degree LiDAR scan into the persistent world occupancy grid:
        - Ray-traces free cells along each beam before the measured hit (clears departed obstacles).
        - Increments occupancy on measured external obstacle hit cells.
        """
        if snapshot is None:
            return

        snap = snapshot.without_self_return_rays() if filter_self_return_pins else snapshot
        pts = snap.external_obstacle_points
        if not pts:
            return

        cx = float(cart_pose["x"])
        cy = float(cart_pose["y"])
        rad = math.radians(float(cart_pose["theta"]))
        cos_t = math.cos(rad)
        sin_t = math.sin(rad)

        # Build local (N, 2) array and transform to world coordinates in NumPy (ultra-fast)
        lx = np.fromiter((p.x for p in pts), dtype=np.float32, count=len(pts))
        ly = np.fromiter((p.y for p in pts), dtype=np.float32, count=len(pts))
        dists = np.hypot(lx, ly)
        valid_mask = (dists >= self.min_lidar_range_m) & (dists <= self.max_lidar_range_m)
        if not np.any(valid_mask):
            return

        lx = lx[valid_mask]
        ly = ly[valid_mask]
        dists = dists[valid_mask]

        wx = cx + (lx * cos_t - ly * sin_t)
        wy = cy + (lx * sin_t + ly * cos_t)

        # 1. Vectorized free-space ray clearing along sampled fractions [0.25 .. 0.90]
        #    (keeps obstacle hit cells intact while clearing space where moving obstacles departed)
        hit_gx = np.floor((wx - self.origin_x) / self.resolution_m).astype(np.int32)
        hit_gy = np.floor((wy - self.origin_y) / self.resolution_m).astype(np.int32)
        in_hit = (hit_gx >= 0) & (hit_gx < self.width) & (hit_gy >= 0) & (hit_gy < self.height)

        # Sample free points at fixed 0.08m step intervals along rays up to (dist - 0.12m)
        if self.scans_fused > 0:
            step_m = 0.08
            max_clear_d = float(np.max(dists)) - 0.12
            if max_clear_d > 0.20:
                ray_steps = np.arange(0.20, min(max_clear_d, self.max_lidar_range_m), step_m, dtype=np.float32)
                if ray_steps.size > 0:
                    ux = (wx - cx) / dists
                    uy = (wy - cy) / dists
                    # Broadcast (M_rays, K_steps)
                    valid_step = ray_steps[None, :] < (dists[:, None] - 0.12)
                    fx = cx + ux[:, None] * ray_steps[None, :]
                    fy = cy + uy[:, None] * ray_steps[None, :]
                    fgx = np.floor((fx[valid_step] - self.origin_x) / self.resolution_m).astype(np.int32)
                    fgy = np.floor((fy[valid_step] - self.origin_y) / self.resolution_m).astype(np.int32)
                    in_f = (fgx >= 0) & (fgx < self.width) & (fgy >= 0) & (fgy < self.height)
                    if np.any(in_f):
                        # Decrement each cleared cell at most once per scan
                        self._occ[fgy[in_f], fgx[in_f]] = np.maximum(
                            0.0,
                            self._occ[fgy[in_f], fgx[in_f]] - self.occupancy_free_dec,
                        )

        # 2. Increment unique hit cells once per scan (prevents single-beam bursts from over-weighting)
        if np.any(in_hit):
            h_gy = hit_gy[in_hit]
            h_gx = hit_gx[in_hit]
            # Deduplicate cell indices within this scan
            flat_idx = np.unique(h_gy * self.width + h_gx)
            uy_idx = flat_idx // self.width
            ux_idx = flat_idx % self.width
            self._occ[uy_idx, ux_idx] = np.minimum(
                self.occupancy_max,
                self._occ[uy_idx, ux_idx] + self.occupancy_hit_inc,
            )

        self.scans_fused += 1
        self._dirty = True

    def add_ultrasonic_obstacles(
        self,
        world_points: Sequence[Tuple[float, float]],
        now_time: float,
    ) -> bool:
        """
        Stamps ultrasonic-detected obstacles (e.g. low boxes / glass invisible to LiDAR)
        into the planner grid with TTL expiration. Returns True if new obstacles were added.
        """
        self._prune_ultrasonic(now_time)
        added = False
        exp = now_time + self.us_obstacle_ttl_s
        for wx, wy in world_points:
            # Deduplicate within 5cm
            replaced = False
            for idx, (ex, ey, _) in enumerate(self._us_obstacles):
                if math.hypot(wx - ex, wy - ey) < 0.05:
                    self._us_obstacles[idx] = (float(wx), float(wy), exp)
                    replaced = True
                    break
            if not replaced:
                self._us_obstacles.append((float(wx), float(wy), exp))
                added = True
        if world_points:
            self._dirty = True
        return added

    def _prune_ultrasonic(self, now_time: float) -> None:
        before = len(self._us_obstacles)
        self._us_obstacles = [(x, y, t) for (x, y, t) in self._us_obstacles if t > now_time]
        if len(self._us_obstacles) != before:
            self._dirty = True

    def _rebuild_inflated_costmap(self, now_time: float) -> None:
        self._prune_ultrasonic(now_time)
        if not self._dirty:
            return

        # During initial 1-scan planning, a single scan gives occupancy_hit_inc (1.15);
        # once >= 2 scans are fused, require >= occupancy_threshold (1.6) to reject single-frame noise.
        eff_thresh = (
            min(self.occupancy_threshold, self.occupancy_hit_inc * 0.9)
            if self.scans_fused <= 1
            else self.occupancy_threshold
        )
        raw_occ = self._occ >= eff_thresh

        # Stamp active ultrasonic virtual obstacles directly into raw occupancy mask
        if self._us_obstacles:
            raw_occ = raw_occ.copy()
            r_us = max(1, int(round(self.us_obstacle_radius_m / self.resolution_m)))
            for wx, wy, _ in self._us_obstacles:
                gx, gy = self.world_to_grid(wx, wy)
                for dy in range(-r_us, r_us + 1):
                    for dx in range(-r_us, r_us + 1):
                        nx, ny = gx + dx, gy + dy
                        if self._in_bounds(nx, ny):
                            raw_occ[ny, nx] = True

        hard = np.zeros((self.height, self.width), dtype=bool)
        soft = np.zeros((self.height, self.width), dtype=np.float32)

        if np.any(raw_occ):
            h, w = self.height, self.width
            # Vectorized morphological dilation for hard inflation
            for dy, dx in self._hard_offsets:
                src_y0 = max(0, -dy)
                src_y1 = min(h, h - dy)
                src_x0 = max(0, -dx)
                src_x1 = min(w, w - dx)
                if src_y0 < src_y1 and src_x0 < src_x1:
                    hard[src_y0 + dy : src_y1 + dy, src_x0 + dx : src_x1 + dx] |= raw_occ[
                        src_y0:src_y1, src_x0:src_x1
                    ]

            # Vectorized soft clearance halo outside hard inflation
            for dy, dx, weight in self._soft_ring_offsets:
                src_y0 = max(0, -dy)
                src_y1 = min(h, h - dy)
                src_x0 = max(0, -dx)
                src_x1 = min(w, w - dx)
                if src_y0 < src_y1 and src_x0 < src_x1:
                    shifted = raw_occ[src_y0:src_y1, src_x0:src_x1]
                    dst = soft[src_y0 + dy : src_y1 + dy, src_x0 + dx : src_x1 + dx]
                    np.maximum(dst, shifted * weight, out=dst)

        self._hard_blocked = hard
        self._soft_penalty = soft
        self._dirty = False

    def _find_nearest_free_cell(
        self,
        gx: int,
        gy: int,
        max_radius_cells: int,
        *,
        prefer_before_goal: bool = False,
    ) -> Optional[Tuple[int, int]]:
        if self._in_bounds(gx, gy) and not self._hard_blocked[gy, gx]:
            return (gx, gy)

        best: Optional[Tuple[float, int, int]] = None
        for r in range(1, max_radius_cells + 1):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    nx, ny = gx + dx, gy + dy
                    if not self._in_bounds(nx, ny) or self._hard_blocked[ny, nx]:
                        continue
                    dist = math.hypot(dx, dy)
                    score = dist
                    if prefer_before_goal:
                        wx, wy = self.grid_to_world(nx, ny)
                        rel_x = wx - self.start_x
                        rel_y = wy - self.start_y
                        ps = rel_x * self.u_fwd[0] + rel_y * self.u_fwd[1]
                        pel = abs(rel_x * self.u_lat[0] + rel_y * self.u_lat[1])
                        # Prefer stopping right in front of the target along the M-Line
                        if ps > self.mline_len_m + 0.05:
                            score += 4.0
                        score += pel * 2.5
                    if best is None or score < best[0]:
                        best = (score, nx, ny)
            if best is not None:
                return (best[1], best[2])
        return None

    def _has_line_of_sight(self, c0: Tuple[int, int], c1: Tuple[int, int]) -> bool:
        """Bresenham + soft-safety check for path string-pulling without clipping obstacle corners."""
        x0, y0 = c0
        x1, y1 = c1
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        steps = max(dx, dy, 1)
        for k in range(steps + 1):
            t = k / steps
            gx = int(round(x0 + t * (x1 - x0)))
            gy = int(round(y0 + t * (y1 - y0)))
            if not self._in_bounds(gx, gy) or self._hard_blocked[gy, gx]:
                return False
            # Also forbid pulling a shortcut tightly through high-penalty wall boundary (>0.65)
            if 0 < k < steps and self._soft_penalty[gy, gx] > 0.65:
                return False
        return True

    def _smooth_grid_path(
        self,
        cells: List[Tuple[int, int]],
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        goal_adjusted: bool,
    ) -> Tuple[Tuple[float, float], ...]:
        """String-pulling line-of-sight smoothing followed by light 0.25m waypoint resampling."""
        if not cells:
            return ()
        if len(cells) <= 2:
            if not goal_adjusted:
                return (start_xy, goal_xy)
            end_w = self.grid_to_world(cells[-1][0], cells[-1][1])
            return (start_xy, end_w)

        smoothed_cells = [cells[0]]
        anchor_idx = 0
        n = len(cells)
        while anchor_idx < n - 1:
            # Greedily advance to the furthest cell with unobstructed line-of-sight,
            # while preserving M-Line rejoin anchors so the path returns promptly onto
            # the original straight line `y = 0` after passing an obstacle!
            next_idx = anchor_idx + 1
            ax_w, ay_w = self.grid_to_world(cells[anchor_idx][0], cells[anchor_idx][1])
            for probe in range(n - 1, anchor_idx, -1):
                if not self._has_line_of_sight(cells[anchor_idx], cells[probe]):
                    continue
                if probe > anchor_idx + 1:
                    px_w, py_w = self.grid_to_world(cells[probe][0], cells[probe][1])
                    # Check if shortcut skips over a point already on M-Line (|e_lat| <= 0.08m)
                    # by floating > 0.12m off the line
                    skips_mline_anchor = False
                    for mid in range(anchor_idx + 1, probe):
                        mx, my = self.grid_to_world(cells[mid][0], cells[mid][1])
                        mid_elat = abs((mx - self.start_x) * self.u_lat[0] + (my - self.start_y) * self.u_lat[1])
                        if mid_elat <= 0.07:
                            frac = (mid - anchor_idx) / float(probe - anchor_idx)
                            sx_m = ax_w + frac * (px_w - ax_w)
                            sy_m = ay_w + frac * (py_w - ay_w)
                            short_elat = abs((sx_m - self.start_x) * self.u_lat[0] + (sy_m - self.start_y) * self.u_lat[1])
                            if short_elat > 0.08:
                                skips_mline_anchor = True
                                break
                    if skips_mline_anchor:
                        continue
                next_idx = probe
                break
            smoothed_cells.append(cells[next_idx])
            anchor_idx = next_idx

        world_pts: List[Tuple[float, float]] = [start_xy]
        for idx in range(1, len(smoothed_cells) - 1):
            wx, wy = self.grid_to_world(smoothed_cells[idx][0], smoothed_cells[idx][1])
            world_pts.append((round(wx, 3), round(wy, 3)))
        if goal_adjusted:
            end_wx, end_wy = self.grid_to_world(smoothed_cells[-1][0], smoothed_cells[-1][1])
            world_pts.append((round(end_wx, 3), round(end_wy, 3)))
        else:
            world_pts.append((round(goal_xy[0], 3), round(goal_xy[1], 3)))

        # Deduplicate near-identical consecutive points (< 3cm)
        clean: List[Tuple[float, float]] = [world_pts[0]]
        for pt in world_pts[1:]:
            if math.hypot(pt[0] - clean[-1][0], pt[1] - clean[-1][1]) >= 0.03:
                clean.append(pt)
        if len(clean) == 1:
            clean.append(world_pts[-1])
        return tuple(clean)

    def plan_path(
        self,
        start_x: float,
        start_y: float,
        goal_x: float,
        goal_y: float,
        *,
        now_time: float,
        reach_tolerance_m: float = 0.25,
    ) -> PlannedPathResult:
        """
        Computes the shortest obstacle-free, M-Line-preferring path from `(start_x, start_y)`
        to `(goal_x, goal_y)` using 8-connected Weighted A* on the live LiDAR + Ultrasonic grid.
        """
        self._rebuild_inflated_costmap(now_time)

        sx, sy = self.world_to_grid(start_x, start_y)
        gx, gy = self.world_to_grid(goal_x, goal_y)

        # Clamp out-of-bounds start/goal to grid edges gracefully
        sx = max(0, min(self.width - 1, sx))
        sy = max(0, min(self.height - 1, sy))
        gx = max(0, min(self.width - 1, gx))
        gy = max(0, min(self.height - 1, gy))

        # Allow escaping if cart starts slightly inside an obstacle inflation ring (up to 35cm)
        start_cell = self._find_nearest_free_cell(sx, sy, max_radius_cells=7)
        if start_cell is None:
            res = PlannedPathResult(
                waypoints=(),
                total_length_m=0.0,
                is_valid=False,
                reason="Start cell surrounded by inflated obstacles",
                plan_count=self.plan_count,
            )
            self.last_plan_result = res
            return res

        goal_adjusted = False
        goal_cell = (gx, gy)
        if self._hard_blocked[gy, gx]:
            # If destination itself sits on a shelf/wall surface, plan to closest free cell
            # within reach_tolerance so CartMate approaches cleanly on y=0 and arrives!
            tol_cells = max(4, int(math.ceil((reach_tolerance_m + 0.15) / self.resolution_m)))
            alt_goal = self._find_nearest_free_cell(gx, gy, max_radius_cells=tol_cells, prefer_before_goal=True)
            if alt_goal is None:
                res = PlannedPathResult(
                    waypoints=(),
                    total_length_m=0.0,
                    is_valid=False,
                    reason="Goal region completely blocked by inflated obstacles",
                    plan_count=self.plan_count,
                )
                self.last_plan_result = res
                return res
            goal_cell = alt_goal
            goal_adjusted = True

        # Fast-path: ONLY when already on the M-Line (`|start_e_lat| <= 0.08m`) AND direct
        # line-of-sight to goal is completely clear with low soft penalty. When the cart has
        # stepped off `y = 0` to bypass an obstacle, NEVER emit a lazy diagonal straight line
        # to goal — run Weighted A* so the path immediately curves back onto `y = 0` first!
        start_e_lat = abs(
            (start_x - self.start_x) * self.u_lat[0] + (start_y - self.start_y) * self.u_lat[1]
        )
        if (not goal_adjusted) and start_e_lat <= 0.08 and self._has_line_of_sight(start_cell, goal_cell):
            # Verify no cell along the straight segment has high soft obstacle proximity
            x0, y0 = start_cell
            x1, y1 = goal_cell
            steps = max(abs(x1 - x0), abs(y1 - y0), 1)
            straight_clean = True
            for k in range(1, steps):
                t = k / steps
                ix = int(round(x0 + t * (x1 - x0)))
                iy = int(round(y0 + t * (y1 - y0)))
                if self._soft_penalty[iy, ix] > 0.35:
                    straight_clean = False
                    break
            if straight_clean:
                pts = ((round(start_x, 3), round(start_y, 3)), (round(goal_x, 3), round(goal_y, 3)))
                length = math.hypot(goal_x - start_x, goal_y - start_y)
                self.plan_count += 1
                self.last_plan_time = now_time
                self.active_path = pts
                res = PlannedPathResult(
                    waypoints=pts,
                    total_length_m=round(length, 3),
                    is_valid=True,
                    reason="Direct obstacle-free straight line",
                    goal_adjusted=False,
                    plan_count=self.plan_count,
                )
                self.last_plan_result = res
                return res

        # 8-connected Weighted A* search
        h = self.height
        w = self.width
        hard = self._hard_blocked
        soft = self._soft_penalty
        res_m = self.resolution_m
        ox = self.origin_x
        oy = self.origin_y
        msx = self.start_x
        msy = self.start_y
        ulat_x, ulat_y = self.u_lat
        mline_w = self.mline_weight
        soft_w = self.soft_cost_weight

        gx_t, gy_t = goal_cell
        start_idx = start_cell[1] * w + start_cell[0]
        goal_idx = gy_t * w + gx_t

        INF = 1e18
        g_score = [INF] * (h * w)
        parent = [-1] * (h * w)
        closed = bytearray(h * w)

        g_score[start_idx] = 0.0
        SQRT2 = 1.41421356
        neighbors = (
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, SQRT2),
            (1, -1, SQRT2),
            (-1, 1, SQRT2),
            (-1, -1, SQRT2),
        )

        # Octile distance heuristic (admissible in cell units)
        def _heur(cx_i: int, cy_i: int) -> float:
            dx_i = abs(cx_i - gx_t)
            dy_i = abs(cy_i - gy_t)
            return (dx_i + dy_i) + (SQRT2 - 2.0) * min(dx_i, dy_i)

        open_heap: List[Tuple[float, int]] = [(_heur(start_cell[0], start_cell[1]), start_idx)]
        found = False
        max_expansions = min(h * w, 14000)
        expansions = 0

        while open_heap and expansions < max_expansions:
            _, cur_idx = heapq.heappop(open_heap)
            if closed[cur_idx]:
                continue
            closed[cur_idx] = 1
            if cur_idx == goal_idx:
                found = True
                break
            expansions += 1

            cx_i = cur_idx % w
            cy_i = cur_idx // w
            cur_g = g_score[cur_idx]

            for dx_i, dy_i, step_c in neighbors:
                nx_i = cx_i + dx_i
                ny_i = cy_i + dy_i
                if nx_i < 0 or nx_i >= w or ny_i < 0 or ny_i >= h:
                    continue
                if hard[ny_i, nx_i]:
                    continue
                # Prevent diagonal corner-cutting between two occupied cells
                if dx_i != 0 and dy_i != 0:
                    if hard[cy_i, nx_i] or hard[ny_i, cx_i]:
                        continue
                n_idx = ny_i * w + nx_i
                if closed[n_idx]:
                    continue

                # Step cost = Euclidean distance + gentle M-Line return bias + wall clearance halo
                wx = ox + (nx_i + 0.5) * res_m
                wy = oy + (ny_i + 0.5) * res_m
                e_lat = abs((wx - msx) * ulat_x + (wy - msy) * ulat_y)
                mline_pen = mline_w * min(1.5, e_lat / 0.50)
                wall_pen = soft_w * float(soft[ny_i, nx_i])
                tentative_g = cur_g + step_c * (1.0 + mline_pen + wall_pen)

                if tentative_g < g_score[n_idx]:
                    g_score[n_idx] = tentative_g
                    parent[n_idx] = cur_idx
                    heapq.heappush(open_heap, (tentative_g + _heur(nx_i, ny_i), n_idx))

        if not found:
            res = PlannedPathResult(
                waypoints=(),
                total_length_m=0.0,
                is_valid=False,
                reason=f"No collision-free A* path found (expanded {expansions} cells)",
                plan_count=self.plan_count,
            )
            self.last_plan_result = res
            return res

        # Reconstruct grid path
        cells: List[Tuple[int, int]] = []
        idx = goal_idx
        while idx != -1:
            cells.append((idx % w, idx // w))
            idx = parent[idx]
        cells.reverse()

        waypoints = self._smooth_grid_path(
            cells,
            start_xy=(round(start_x, 3), round(start_y, 3)),
            goal_xy=(round(goal_x, 3), round(goal_y, 3)),
            goal_adjusted=goal_adjusted,
        )
        total_len = sum(
            math.hypot(waypoints[i + 1][0] - waypoints[i][0], waypoints[i + 1][1] - waypoints[i][1])
            for i in range(len(waypoints) - 1)
        )
        self.plan_count += 1
        self.last_plan_time = now_time
        self.active_path = waypoints
        res = PlannedPathResult(
            waypoints=waypoints,
            total_length_m=round(total_len, 3),
            is_valid=True,
            reason=f"A* shortest path planned ({len(waypoints)} pts, {total_len:.2f}m)",
            goal_adjusted=goal_adjusted,
            plan_count=self.plan_count,
        )
        self.last_plan_result = res
        return res

    def distance_to_active_path(self, cx: float, cy: float) -> float:
        """Returns shortest Euclidean distance from `(cx, cy)` to the active planned polyline."""
        pts = self.active_path
        if len(pts) < 2:
            return 0.0
        best_d = 1e9
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            if seg_len2 < 1e-9:
                d = math.hypot(cx - ax, cy - ay)
            else:
                t = max(0.0, min(1.0, ((cx - ax) * dx + (cy - ay) * dy) / seg_len2))
                px = ax + t * dx
                py = ay + t * dy
                d = math.hypot(cx - px, cy - py)
            if d < best_d:
                best_d = d
        return best_d

    def is_active_path_blocked_ahead(
        self,
        cx: float,
        cy: float,
        now_time: float,
        check_distance_m: float = 1.60,
    ) -> bool:
        """
        Checks if any newly detected LiDAR or ultrasonic obstacle now blocks the remaining
        active planned path within `check_distance_m` ahead of the cart.
        """
        pts = self.active_path
        if len(pts) < 2:
            return True
        self._rebuild_inflated_costmap(now_time)

        # Find closest segment on the active path
        best_seg = 0
        best_t = 0.0
        best_d = 1e9
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            t = 0.0 if seg_len2 < 1e-9 else max(0.0, min(1.0, ((cx - ax) * dx + (cy - ay) * dy) / seg_len2))
            d = math.hypot(cx - (ax + t * dx), cy - (ay + t * dy))
            if d < best_d:
                best_d = d
                best_seg = i
                best_t = t

        # Walk forward along remaining polyline up to check_distance_m
        walked = 0.0
        for i in range(best_seg, len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            seg_len = math.hypot(bx - ax, by - ay)
            if seg_len < 1e-6:
                continue
            start_s = best_t * seg_len if i == best_seg else 0.0
            s = start_s
            while s <= seg_len and walked <= check_distance_m:
                frac = s / seg_len
                px = ax + frac * (bx - ax)
                py = ay + frac * (by - ay)
                gx, gy = self.world_to_grid(px, py)
                # Ignore cells right next to cart (< 0.15m) so minor jitter doesn't spam replans
                if walked >= 0.15 and self._in_bounds(gx, gy) and self._hard_blocked[gy, gx]:
                    return True
                s += self.resolution_m
                walked += self.resolution_m
            if walked > check_distance_m:
                break
        return False

    def get_pure_pursuit_target(
        self,
        cx: float,
        cy: float,
        lookahead_m: float = 0.55,
    ) -> Optional[Tuple[float, float]]:
        """
        Computes a smooth Pure-Pursuit lookahead carrot `(tx, ty)` `lookahead_m` ahead of
        the cart's projection along `self.active_path`.
        """
        pts = self.active_path
        if len(pts) < 2:
            return None

        # 1. Project (cx, cy) onto closest point along polyline
        best_seg = 0
        best_t = 0.0
        best_d = 1e9
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            t = 0.0 if seg_len2 < 1e-9 else max(0.0, min(1.0, ((cx - ax) * dx + (cy - ay) * dy) / seg_len2))
            d = math.hypot(cx - (ax + t * dx), cy - (ay + t * dy))
            if d < best_d:
                best_d = d
                best_seg = i
                best_t = t

        # 2. Advance `lookahead_m` forward along the polyline from the projected point
        remaining = max(0.15, float(lookahead_m))
        cur_seg = best_seg
        cur_t = best_t
        while cur_seg < len(pts) - 1:
            ax, ay = pts[cur_seg]
            bx, by = pts[cur_seg + 1]
            seg_len = math.hypot(bx - ax, by - ay)
            rem_seg = seg_len * (1.0 - cur_t)
            if rem_seg >= remaining and seg_len > 1e-6:
                new_t = cur_t + (remaining / seg_len)
                return (round(ax + new_t * (bx - ax), 4), round(ay + new_t * (by - ay), 4))
            remaining -= rem_seg
            cur_seg += 1
            cur_t = 0.0

        return pts[-1]
