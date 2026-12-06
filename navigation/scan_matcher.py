#!/usr/bin/env python3
"""
CartMate 2D Point-to-Line ICP LiDAR Scan Matcher
=================================================
High-performance scan-to-scan matching for RPLiDAR data on CartMate.
Estimates relative 2D rigid-body displacement (dx, dy, dtheta) between
successive 360-degree LiDAR scans to provide drift-correcting odometry,
especially during forward-curving turns.

Key Features:
- 2D Point-to-Line metric for rapid quadratic convergence.
- Pure NumPy implementation (no SciPy / external C++ dependency).
- Vectorized surface normal estimation and nearest-neighbor correspondence.
- Huber robust loss to reject dynamic obstacles (e.g. shoppers, carts).
- Geometric degeneracy detection (unconstrained axes in supermarket aisles).
- Graceful failure handling on sparse or invalid scans.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple, Union
import numpy as np

from navigation.geometry import CartDimensions, Point2D
from navigation.lidar_scan_snapshot import is_chassis_self_return


@dataclass
class ScanMatchResult:
    """Diagnostic and transformation output of scan-to-scan matching."""
    valid: bool
    dx: float = 0.0              # Reference-frame forward displacement (meters)
    dy: float = 0.0              # Reference-frame lateral displacement (meters)
    dtheta_deg: float = 0.0      # Angular rotation (degrees, CCW positive)
    dtheta_rad: float = 0.0      # Angular rotation (radians, CCW positive)
    dx_local: float = 0.0        # Local robot body forward displacement (meters)
    dy_local: float = 0.0        # Local robot body lateral displacement (meters)
    rmse: float = 0.0            # Root-mean-square residual error (meters)
    inliers: int = 0             # Number of matched correspondence inliers
    inlier_ratio: float = 0.0    # Inlier count / downsampled point count
    iterations: int = 0          # Number of ICP iterations executed
    is_degenerate: bool = False  # True if geometric degeneracy detected
    degeneracy_axis: Optional[str] = None  # 'x' (longitudinal), 'y' (lateral), 'theta', or None
    condition_number: float = 1.0          # Hessian matrix condition number
    min_eigenvalue: float = 0.0            # Minimum eigenvalue of normal equation Hessian
    message: str = ""            # Status or failure description


class ScanMatcher2D:
    """
    2D Point-to-Line Iterative Closest Point (ICP) Scan Matcher.
    Designed for RPLiDAR A1/A2 scans formatted as (quality, angle_deg, distance_mm).
    """

    def __init__(
        self,
        voxel_size: float = 0.05,
        min_range_m: float = 0.06,
        max_range_m: float = 8.0,
        max_iterations: int = 15,
        convergence_tol: float = 1e-4,
        max_correspondence_dist: float = 0.40,
        huber_delta: float = 0.05,
        min_inliers: int = 15,
        min_inlier_ratio: float = 0.25,
        max_rmse: float = 0.12,
        degeneracy_min_eigenvalue: float = 5.0,
        degeneracy_condition_threshold: float = 100.0,
        max_plausible_dx: float = 0.35,
        max_plausible_dy: float = 0.35,
        max_plausible_dtheta_deg: float = 60.0,
        filter_chassis_self_returns: bool = True,
        cart_dimensions: Optional[CartDimensions] = None,
    ):
        self.voxel_size = voxel_size
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.max_iterations = max_iterations
        self.convergence_tol = convergence_tol
        self.max_correspondence_dist = max_correspondence_dist
        self.huber_delta = huber_delta
        self.min_inliers = min_inliers
        self.min_inlier_ratio = min_inlier_ratio
        self.max_rmse = max_rmse
        self.degeneracy_min_eigenvalue = degeneracy_min_eigenvalue
        self.degeneracy_condition_threshold = degeneracy_condition_threshold
        self.max_plausible_dx = max_plausible_dx
        self.max_plausible_dy = max_plausible_dy
        self.max_plausible_dtheta_deg = max_plausible_dtheta_deg
        self.filter_chassis_self_returns = bool(filter_chassis_self_returns)
        self.cart_dimensions = cart_dimensions or CartDimensions()

    def preprocess_scan(
        self,
        scan_data: Union[List[Tuple[float, float, float]], np.ndarray],
    ) -> np.ndarray:
        """
        Converts raw RPLiDAR polar readings to Cartesian coordinates (x, y) in meters,
        filters noise/blind zones, and applies voxel-grid downsampling.

        CartMate Robot Coordinate Convention:
        - 0.0 deg: Forward (+X)
        - 90.0 deg: Left (+Y)
        - 180.0 deg: Rear (-X)
        - 270.0 deg: Right (-Y)

        Returns:
            np.ndarray: (N, 2) array of Cartesian points in meters, sorted by angle.
        """
        if scan_data is None:
            return np.empty((0, 2), dtype=np.float64)

        # Allow passing existing (N, 2) Cartesian array
        if isinstance(scan_data, np.ndarray) and scan_data.ndim == 2 and scan_data.shape[1] == 2:
            return self.voxel_downsample(scan_data)

        if len(scan_data) == 0:
            return np.empty((0, 2), dtype=np.float64)

        pts = []
        for entry in scan_data:
            if len(entry) < 3:
                continue
            quality, angle_deg, dist_mm = entry[0], entry[1], entry[2]

            # Quality and range validity check
            if dist_mm <= 0 or quality < 0:
                continue

            dist_m = dist_mm / 1000.0
            if dist_m < self.min_range_m or dist_m > self.max_range_m:
                continue

            # Convert to Cartesian (0° = +X, 90° = +Y)
            angle_rad = math.radians(angle_deg)
            x = dist_m * math.cos(angle_rad)
            y = dist_m * math.sin(angle_rad)
            # Exclude physical cart-chassis self-returns (support bars / Pi mount) that
            # rigidly travel with the robot and otherwise bias ICP displacement toward zero.
            if self.filter_chassis_self_returns:
                local_pt = Point2D(
                    x + self.cart_dimensions.lidar_x_offset,
                    y + self.cart_dimensions.lidar_y_offset,
                )
                if is_chassis_self_return(local_pt, dimensions=self.cart_dimensions):
                    continue
            pts.append((x, y))

        if not pts:
            return np.empty((0, 2), dtype=np.float64)

        points = np.array(pts, dtype=np.float64)
        return self.voxel_downsample(points)

    def voxel_downsample(self, points: np.ndarray) -> np.ndarray:
        """
        Downsamples 2D points using a regular 2D grid. Keeps points uniformly distributed
        and guarantees predictable execution time regardless of raw scan density.
        """
        if len(points) == 0:
            return np.empty((0, 2), dtype=np.float64)

        # Compute integer grid indices
        grid_coords = np.floor(points / self.voxel_size).astype(np.int64)

        # Unique grid cells (fast 1D integer hashing)
        # Using a structured view or lexsort
        _, unique_indices = np.unique(grid_coords, axis=0, return_index=True)
        downsampled = points[unique_indices]

        # Sort circularly by polar angle around sensor origin for robust normal estimation
        angles = np.arctan2(downsampled[:, 1], downsampled[:, 0])
        sort_order = np.argsort(angles)
        return downsampled[sort_order]

    def compute_normals(self, points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        Computes 2D unit surface normal vectors for reference point cloud.
        Uses angular neighbor tangents with jump-edge discontinuity detection.

        Returns:
            normals: (N, 2) array of unit normals pointing toward sensor origin (0, 0).
            valid_mask: (N,) boolean mask indicating points with reliable planar normals.
        """
        n_pts = len(points)
        if n_pts < 3:
            return np.zeros((n_pts, 2), dtype=np.float64), np.zeros(n_pts, dtype=bool)

        # Angular neighbors (cyclically rolled)
        q_prev = np.roll(points, 1, axis=0)
        q_next = np.roll(points, -1, axis=0)

        # Jump-edge detection: distance between adjacent points must be continuous (< 0.30m)
        dist_prev = np.linalg.norm(points - q_prev, axis=-1)
        dist_next = np.linalg.norm(q_next - points, axis=-1)
        max_jump = 0.30
        valid_mask = (dist_prev < max_jump) & (dist_next < max_jump)

        # Tangent vector: q_next - q_prev
        tangents = q_next - q_prev

        # Surface normal perpendicular to tangent: [-tangent_y, tangent_x]
        normals = np.column_stack([-tangents[:, 1], tangents[:, 0]])
        norms = np.linalg.norm(normals, axis=-1, keepdims=True)
        norms = np.where(norms > 1e-6, norms, 1.0)
        normals = normals / norms

        # Orient normals toward sensor origin: n . (-q) > 0 => n . q < 0
        dots = (normals * points).sum(axis=-1, keepdims=True)
        normals = np.where(dots > 0, -normals, normals)

        return normals, valid_mask

    def match(
        self,
        current_scan: Union[List[Tuple[float, float, float]], np.ndarray],
        reference_scan: Union[List[Tuple[float, float, float]], np.ndarray],
        initial_guess: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> ScanMatchResult:
        """
        Executes Point-to-Line ICP scan matching.

        Args:
            current_scan: Scan at time t (points to be aligned).
            reference_scan: Scan at time t-1 (fixed target map).
            initial_guess: Initial motion estimate (dx_m, dy_m, dtheta_deg).

        Returns:
            ScanMatchResult containing transformation, RMSE, inliers, and diagnostics.
        """
        # 1. Preprocess and downsample both point clouds
        p_curr = self.preprocess_scan(current_scan)
        p_ref = self.preprocess_scan(reference_scan)

        n_curr = len(p_curr)
        n_ref = len(p_ref)

        if n_curr < self.min_inliers or n_ref < self.min_inliers:
            return ScanMatchResult(
                valid=False,
                message=f"Insufficient points: current={n_curr}, reference={n_ref} (min={self.min_inliers})"
            )

        # 2. Compute reference surface normals
        ref_normals, ref_normal_valid = self.compute_normals(p_ref)

        # 3. Initialize transformation state (tx, ty, theta_rad)
        tx = float(initial_guess[0])
        ty = float(initial_guess[1])
        theta = math.radians(float(initial_guess[2]))

        iterations_run = 0
        converged = False
        final_inliers = 0
        final_rmse = float("inf")
        is_degenerate = False
        degeneracy_axis = None
        condition_num = 1.0
        min_eigval = 0.0

        # 4. ICP Optimization Loop
        for iteration in range(self.max_iterations):
            iterations_run = iteration + 1

            # Transform current points using current pose estimate
            c_th = math.cos(theta)
            s_th = math.sin(theta)
            R = np.array([[c_th, -s_th], [s_th, c_th]], dtype=np.float64)
            p_transformed = p_curr @ R.T + np.array([tx, ty], dtype=np.float64)

            # Vectorized Nearest-Neighbor search: (M, N, 2) -> (M, N)
            diffs = p_transformed[:, None, :] - p_ref[None, :, :]
            dists = np.linalg.norm(diffs, axis=-1)
            nn_indices = np.argmin(dists, axis=-1)
            nn_distances = np.min(dists, axis=-1)

            # Coarse-to-fine correspondence radius: widen capture basin to 0.75m on early
            # iterations (0..3) so fast turns or lag spikes converge cleanly, then tighten
            # to strict `self.max_correspondence_dist` (0.40m) for fine convergence & validation.
            eff_corr_dist = (
                max(self.max_correspondence_dist, 0.75)
                if iteration < 4
                else self.max_correspondence_dist
            )
            corr_mask = (nn_distances < eff_corr_dist) & ref_normal_valid[nn_indices]
            n_matched = int(np.sum(corr_mask))

            if n_matched < self.min_inliers:
                break

            matched_p = p_transformed[corr_mask]
            matched_q = p_ref[nn_indices[corr_mask]]
            matched_n = ref_normals[nn_indices[corr_mask]]

            # Point-to-line signed residual: r_i = n_j . (p'_i - q_j)
            residuals = (matched_n * (matched_p - matched_q)).sum(axis=-1)

            # Huber robust loss weighting
            abs_res = np.abs(residuals)
            weights = np.where(abs_res <= self.huber_delta, 1.0, self.huber_delta / np.maximum(abs_res, 1e-6))

            # Jacobian of point-to-line error with respect to [dx, dy, dtheta]:
            # J_i = [n_jx, n_jy, p'_ix * n_jy - p'_iy * n_jx]
            cross_terms = matched_p[:, 0] * matched_n[:, 1] - matched_p[:, 1] * matched_n[:, 0]
            J = np.column_stack([matched_n[:, 0], matched_n[:, 1], cross_terms])

            # Normal equations: (J^T W J) delta = - J^T W r
            A = (J[:, :, None] * J[:, None, :] * weights[:, None, None]).sum(axis=0)
            b = -(weights * residuals)[:, None] * J
            b = b.sum(axis=0)

            # Eigenvalue analysis on Hessian A for degeneracy detection.
            # Evaluated fresh on EACH iteration so an early unconverged iteration
            # cannot permanently latch degeneracy across the rest of the match.
            eigvals, eigvecs = np.linalg.eigh(A)
            min_eig_idx = int(np.argmin(eigvals))
            min_eigval = float(eigvals[min_eig_idx])
            max_eigval = float(np.max(eigvals))
            condition_num = max_eigval / max(min_eigval, 1e-9)

            iter_degenerate = (
                min_eigval < self.degeneracy_min_eigenvalue
                or condition_num > self.degeneracy_condition_threshold
            )
            if iter_degenerate:
                is_degenerate = True
                min_vec = np.abs(eigvecs[:, min_eig_idx])
                if min_vec[0] >= min_vec[1] and min_vec[0] >= min_vec[2]:
                    degeneracy_axis = "x"
                elif min_vec[1] >= min_vec[0] and min_vec[1] >= min_vec[2]:
                    degeneracy_axis = "y"
                else:
                    degeneracy_axis = "theta"
            else:
                is_degenerate = False
                degeneracy_axis = None

            # Solve damped normal equation (Levenberg-Marquardt regularization)
            damping = 1e-5 if not is_degenerate else 1.0
            A_reg = A + damping * np.eye(3)
            try:
                delta = np.linalg.solve(A_reg, b)
            except np.linalg.LinAlgError:
                break

            # Update transformation parameters
            tx += float(delta[0])
            ty += float(delta[1])
            theta += float(delta[2])
            # Normalize angle to [-pi, pi]
            theta = (theta + math.pi) % (2.0 * math.pi) - math.pi

            # Check convergence
            step_norm = float(np.linalg.norm(delta))
            if step_norm < self.convergence_tol:
                converged = True
                break

        # 5. Compute Final Metrics with converged transformation
        c_th = math.cos(theta)
        s_th = math.sin(theta)
        R = np.array([[c_th, -s_th], [s_th, c_th]], dtype=np.float64)
        p_final = p_curr @ R.T + np.array([tx, ty], dtype=np.float64)

        diffs = p_final[:, None, :] - p_ref[None, :, :]
        dists = np.linalg.norm(diffs, axis=-1)
        nn_indices = np.argmin(dists, axis=-1)
        nn_distances = np.min(dists, axis=-1)

        corr_mask = (nn_distances < self.max_correspondence_dist) & ref_normal_valid[nn_indices]
        final_inliers = int(np.sum(corr_mask))
        inlier_ratio = final_inliers / max(n_curr, 1)

        if final_inliers >= self.min_inliers:
            matched_p = p_final[corr_mask]
            matched_q = p_ref[nn_indices[corr_mask]]
            matched_n = ref_normals[nn_indices[corr_mask]]
            residuals = (matched_n * (matched_p - matched_q)).sum(axis=-1)
            final_rmse = float(np.sqrt(np.mean(residuals ** 2)))

            # Recompute final Hessian degeneracy strictly at the converged pose
            # so early unconverged ICP steps can never misclassify the final match.
            abs_res_final = np.abs(residuals)
            weights_final = np.where(
                abs_res_final <= self.huber_delta,
                1.0,
                self.huber_delta / np.maximum(abs_res_final, 1e-6),
            )
            cross_final = matched_p[:, 0] * matched_n[:, 1] - matched_p[:, 1] * matched_n[:, 0]
            J_final = np.column_stack([matched_n[:, 0], matched_n[:, 1], cross_final])
            A_final = (J_final[:, :, None] * J_final[:, None, :] * weights_final[:, None, None]).sum(axis=0)
            eigvals_f, eigvecs_f = np.linalg.eigh(A_final)
            min_eig_idx_f = int(np.argmin(eigvals_f))
            min_eigval = float(eigvals_f[min_eig_idx_f])
            max_eigval_f = float(np.max(eigvals_f))
            condition_num = max_eigval_f / max(min_eigval, 1e-9)
            if (
                min_eigval < self.degeneracy_min_eigenvalue
                or condition_num > self.degeneracy_condition_threshold
            ):
                is_degenerate = True
                min_vec_f = np.abs(eigvecs_f[:, min_eig_idx_f])
                if min_vec_f[0] >= min_vec_f[1] and min_vec_f[0] >= min_vec_f[2]:
                    degeneracy_axis = "x"
                elif min_vec_f[1] >= min_vec_f[0] and min_vec_f[1] >= min_vec_f[2]:
                    degeneracy_axis = "y"
                else:
                    degeneracy_axis = "theta"
            else:
                is_degenerate = False
                degeneracy_axis = None
        else:
            final_rmse = float("inf")

        dtheta_deg = math.degrees(theta)

        # Compute local robot body displacements:
        # dx_local = dx * cos(theta) + dy * sin(theta)
        # dy_local = -dx * sin(theta) + dy * cos(theta)
        dx_local = tx * c_th + ty * s_th
        dy_local = -tx * s_th + ty * c_th

        # 6. Assess match validity
        valid = True
        reject_reasons = []

        if final_inliers < self.min_inliers:
            valid = False
            reject_reasons.append(f"insufficient inliers ({final_inliers} < {self.min_inliers})")

        if inlier_ratio < self.min_inlier_ratio:
            valid = False
            reject_reasons.append(f"low inlier ratio ({inlier_ratio:.2f} < {self.min_inlier_ratio})")

        if final_rmse > self.max_rmse:
            valid = False
            reject_reasons.append(f"excessive RMSE ({final_rmse:.3f}m > {self.max_rmse}m)")

        if abs(tx) > self.max_plausible_dx or abs(ty) > self.max_plausible_dy:
            valid = False
            reject_reasons.append(f"implausible translation (dx={tx:.2f}m, dy={ty:.2f}m)")

        if abs(dtheta_deg) > self.max_plausible_dtheta_deg:
            valid = False
            reject_reasons.append(f"implausible rotation ({dtheta_deg:.1f}deg)")

        msg = "Match converged successfully" if valid else f"Rejected: {', '.join(reject_reasons)}"
        if is_degenerate:
            msg += f" [Degenerate along {degeneracy_axis} axis]"

        return ScanMatchResult(
            valid=valid,
            dx=tx,
            dy=ty,
            dtheta_deg=dtheta_deg,
            dtheta_rad=theta,
            dx_local=dx_local,
            dy_local=dy_local,
            rmse=final_rmse,
            inliers=final_inliers,
            inlier_ratio=inlier_ratio,
            iterations=iterations_run,
            is_degenerate=is_degenerate,
            degeneracy_axis=degeneracy_axis,
            condition_number=condition_num,
            min_eigenvalue=min_eigval,
            message=msg,
        )
