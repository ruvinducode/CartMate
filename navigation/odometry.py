"""
Odometry Integrator Module (CartMate Subsystem 1)
=================================================
Calculates real-time Cart Pose (x, y, theta) using:
1. Differential wheel encoder ticks (CartOdometry).
2. Scan-to-Scan 2D Point-to-Line ICP LiDAR Matching (LidarOdometryTracker).

Phase 2B Enhancement:
Integrates ScanMatcher2D to recover physical (dx, dy, dtheta) from consecutive
360-degree RPLiDAR scans without fake clock-based coordinate drift.
Guarantees robust geometric degeneracy detection, aisle uncertainty preservation,
and zero-drift stationary freezing.
"""

import math
import time
import logging
from typing import Dict, List, Optional, Tuple, Any

from config import WHEEL_RADIUS, TRACK_WIDTH, ENCODER_TPR
from navigation.scan_matcher import ScanMatcher2D, ScanMatchResult

logger = logging.getLogger("CartMate.Odometry")


class CartOdometry:
    def __init__(self, wheel_radius=WHEEL_RADIUS, track_width=TRACK_WIDTH, tpr=ENCODER_TPR):
        self.R = wheel_radius
        self.L = track_width
        self.TPR = tpr

        # Robot Pose State: x (m), y (m), theta (rad)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Encoder tracking
        self.last_left_ticks = 0
        self.last_right_ticks = 0
        self.is_first_update = True
        self.last_time = time.time()

        # Distance per pulse
        self.dist_per_tick = (2.0 * math.pi * self.R) / float(self.TPR)

    def update(self, current_left_ticks: int, current_right_ticks: int, imu_yaw_rad: float = None):
        """
        Updates the cart pose based on new encoder tick measurements.
        Optionally fuses external IMU yaw angle if available.
        """
        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        if self.is_first_update:
            self.last_left_ticks = current_left_ticks
            self.last_right_ticks = current_right_ticks
            self.is_first_update = False
            return self.get_pose()

        # Calculate pulse differences
        delta_left_ticks = current_left_ticks - self.last_left_ticks
        delta_right_ticks = current_right_ticks - self.last_right_ticks

        self.last_left_ticks = current_left_ticks
        self.last_right_ticks = current_right_ticks

        # Distance traveled by each wheel
        d_left = delta_left_ticks * self.dist_per_tick
        d_right = delta_right_ticks * self.dist_per_tick

        # Center displacement and angular change
        d_center = (d_right + d_left) / 2.0
        d_theta = (d_right - d_left) / self.L

        # Pose integration using Midpoint Method
        if imu_yaw_rad is not None:
            # Fuse IMU heading directly for orientation correction
            self.theta = imu_yaw_rad
        else:
            self.theta += d_theta

        # Normalize theta between -pi and +pi
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        # Update spatial coordinates (x, y)
        self.x += d_center * math.cos(self.theta)
        self.y += d_center * math.sin(self.theta)

        return self.get_pose()

    def get_pose(self):
        """Returns current pose dictionary."""
        return {
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "theta": round(self.theta, 3)
        }

    def reset_pose(self, x=0.0, y=0.0, theta=0.0):
        """Resets pose coordinates to specified baseline."""
        self.x = x
        self.y = y
        self.theta = theta
        self.is_first_update = True
        logger.info(f"Odometry pose reset to x:{x}, y:{y}, theta:{theta}")


class LidarOdometryTracker:
    """
    Physical Real-Time Motion & Displacement Tracker using RPLiDAR 360° Scans.
    Phase 2B: Full 2D Point-to-Line ICP Scan Matching Integration.

    Key Guarantees:
    1. Zero-Drift Freeze: If cart is stationary or unacknowledged, pose is completely locked.
    2. True 2D Displacement: Recovers (dx, dy, dtheta) from consecutive scans during curved turns.
    3. Degeneracy Safety: Detects supermarket parallel-wall ambiguity. Never treats degenerate
       scan matches as reliable unconstrained 2D motion.
    4. Constrained Aisle Corrections: In long aisles, uses LiDAR to correct lateral drift and
       heading while preserving longitudinal uncertainty.
    5. Backward Compatible: Seamlessly falls back to robust sector medians when scans are sparse.
    """

    def __init__(
        self,
        initial_x: float = 0.0,
        initial_y: float = 0.0,
        initial_theta: float = 0.0,
        voxel_size: float = 0.05,
    ):
        self.x = float(initial_x)
        self.y = float(initial_y)
        self.theta = float(initial_theta)  # in degrees, [-180.0, 180.0]

        # Scan matching engine
        self.scan_matcher = ScanMatcher2D(voxel_size=voxel_size)
        self.last_scan = None
        self.last_match_result: Optional[ScanMatchResult] = None

        # Degeneracy and uncertainty state
        self.is_degenerate: bool = False
        self.degeneracy_axis: Optional[str] = None
        self.has_longitudinal_uncertainty: bool = False

        # Motion & Sector tracking
        self.last_front_dist = None
        self.last_rear_dist = None
        self.last_left_dist = None
        self.last_right_dist = None
        self.total_distance_moved: float = 0.0
        self.is_moving: bool = False
        self.last_action: Optional[str] = None
        self.last_update_time = time.time()

        # Scan-sequence deduplication & stationary localization recovery state
        self.last_processed_scan_seq: Optional[int] = None
        self.last_recovery_scan_seq: Optional[int] = None
        self.last_update_was_duplicate: bool = False
        self.last_update_attempted_match: bool = False
        self.last_update_match_valid: bool = False
        self.last_match_source: str = "NONE"
        self._transient_ack_loss_dt: float = 0.0
        self._consecutive_failed_matches: int = 0

    def reset(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        """Resets tracker state and coordinate baseline."""
        self.x = float(x)
        self.y = float(y)
        self.theta = float(theta)
        self.last_scan = None
        self.last_match_result = None
        self.is_degenerate = False
        self.degeneracy_axis = None
        self.has_longitudinal_uncertainty = False
        self.last_front_dist = None
        self.last_rear_dist = None
        self.last_left_dist = None
        self.last_right_dist = None
        self.total_distance_moved = 0.0
        self.is_moving = False
        self.last_action = None
        self.last_processed_scan_seq = None
        self.last_recovery_scan_seq = None
        self.last_update_was_duplicate = False
        self.last_update_attempted_match = False
        self.last_update_match_valid = False
        self.last_match_source = "NONE"
        self._transient_ack_loss_dt = 0.0
        self._consecutive_failed_matches = 0

    def get_pose(self) -> Dict[str, float]:
        """Returns standard CartMate pose dictionary."""
        return {
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "theta": round(self.theta, 1)
        }

    def get_diagnostics(self) -> Dict[str, Any]:
        """Returns comprehensive diagnostic telemetry for web visualizer and testing."""
        return {
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "theta_deg": round(self.theta, 2),
            "is_moving": self.is_moving,
            "is_degenerate": self.is_degenerate,
            "degeneracy_axis": self.degeneracy_axis,
            "has_longitudinal_uncertainty": self.has_longitudinal_uncertainty,
            "total_distance_moved": round(self.total_distance_moved, 3),
            "last_match_valid": self.last_match_result.valid if self.last_match_result else False,
            "last_match_rmse": round(self.last_match_result.rmse, 4) if self.last_match_result else 0.0,
            "last_match_inliers": self.last_match_result.inliers if self.last_match_result else 0,
            "last_match_message": self.last_match_result.message if self.last_match_result else "No match yet",
            "last_processed_scan_seq": self.last_processed_scan_seq,
            "last_update_was_duplicate": self.last_update_was_duplicate,
            "last_match_source": self.last_match_source,
        }

    def evaluate_localization_recovery(
        self,
        scan_data,
        *,
        scan_sequence: Optional[int] = None,
        min_points: int = 36,
        max_stationary_shift_m: float = 0.05,
    ) -> Tuple[bool, Optional[ScanMatchResult], str]:
        """
        Safely evaluates whether localization can recover while the cart is STOPPED,
        without commanding blind motion and without mutating (x, y, theta).

        Recovery requires:
        1. A sufficiently populated, non-duplicate scan (`>= min_points`).
        2. A valid reference baseline scan (`>= min_points`). If the stored baseline
           was partial/missing, this scan seeds the new baseline and requires a
           subsequent distinct scan to verify match stability (never self-matches).
        3. A valid, non-degenerate `ScanMatcher2D.match()` result against the baseline
           consistent with a stationary cart (`hypot(dx, dy) <= max_stationary_shift_m`).

        Returns:
            (recovered: bool, match_result: Optional[ScanMatchResult], reason: str)
        """
        if scan_data is None or len(scan_data) < min_points:
            n_pts = len(scan_data) if scan_data is not None else 0
            return False, None, f"Recovery scan insufficient ({n_pts} < {min_points} pts)"

        if scan_sequence is not None and scan_sequence == self.last_recovery_scan_seq:
            return False, self.last_match_result, f"Duplicate scan sequence {scan_sequence}; awaiting new revolution"

        # Seed a fresh complete reference scan if the prior baseline was missing or partial
        if self.last_scan is None or len(self.last_scan) < min_points:
            self.last_scan = scan_data
            self.last_recovery_scan_seq = scan_sequence
            f_med, r_med, l_med, rt_med = self._extract_sector_medians(scan_data)
            if f_med is not None:
                self.last_front_dist = f_med
            if r_med is not None:
                self.last_rear_dist = r_med
            if l_med is not None:
                self.last_left_dist = l_med
            if rt_med is not None:
                self.last_right_dist = rt_med
            return False, None, "Seeded fresh complete reference scan; awaiting next revolution to verify match"

        # Never self-match an identical object reference
        if scan_data is self.last_scan:
            return False, self.last_match_result, "Identical scan object; awaiting distinct revolution"

        match_result = self.scan_matcher.match(
            current_scan=scan_data,
            reference_scan=self.last_scan,
            initial_guess=(0.0, 0.0, 0.0),
        )
        self.last_match_result = match_result
        self.last_recovery_scan_seq = scan_sequence
        self.last_match_source = "STATIONARY_RECOVERY"

        # Advance baseline to latest complete scan so future recovery checks stay current
        self.last_scan = scan_data
        f_med, r_med, l_med, rt_med = self._extract_sector_medians(scan_data)
        if f_med is not None:
            self.last_front_dist = f_med
        if r_med is not None:
            self.last_rear_dist = r_med
        if l_med is not None:
            self.last_left_dist = l_med
        if rt_med is not None:
            self.last_right_dist = rt_med

        if not match_result.valid:
            self.has_longitudinal_uncertainty = True
            return False, match_result, f"Recovery scan match invalid: {match_result.message}"

        if match_result.is_degenerate:
            self.is_degenerate = True
            self.degeneracy_axis = match_result.degeneracy_axis
            self.has_longitudinal_uncertainty = True
            return (
                False,
                match_result,
                f"Recovery scan match degenerate ({match_result.degeneracy_axis}): {match_result.message}",
            )

        shift = math.hypot(match_result.dx, match_result.dy)
        if shift > max_stationary_shift_m:
            self.has_longitudinal_uncertainty = True
            return (
                False,
                match_result,
                f"Recovery scan inconsistent with stationary cart (shift={shift:.3f}m > {max_stationary_shift_m:.3f}m)",
            )

        # Verified valid, non-degenerate stationary localization recovery!
        self.is_degenerate = False
        self.degeneracy_axis = None
        self.has_longitudinal_uncertainty = False
        self.is_moving = False
        self.last_action = "IDLE"
        if scan_sequence is not None:
            self.last_processed_scan_seq = scan_sequence
        return (
            True,
            match_result,
            f"Localization recovered (inliers={match_result.inliers}, rmse={match_result.rmse:.4f}m)",
        )

    def _extract_sector_medians(self, scan_data):
        """Extracts median distances from front, rear, left, and right cones."""
        front_pts = []
        rear_pts = []
        left_pts = []
        right_pts = []

        for pt in scan_data:
            if len(pt) < 3:
                continue
            q, angle, dist_mm = pt[0], pt[1], pt[2]
            if dist_mm < 150 or dist_mm > 8000:
                continue
            dist_m = dist_mm / 1000.0

            # Front cone: 340° to 20°
            if angle >= 340.0 or angle <= 20.0:
                front_pts.append(dist_m)
            # Rear cone: 160° to 200°
            elif 160.0 <= angle <= 200.0:
                rear_pts.append(dist_m)
            # Left cone: 70° to 110°
            elif 70.0 <= angle <= 110.0:
                left_pts.append(dist_m)
            # Right cone: 250° to 290°
            elif 250.0 <= angle <= 290.0:
                right_pts.append(dist_m)

        f_med = sorted(front_pts)[len(front_pts) // 2] if front_pts else None
        r_med = sorted(rear_pts)[len(rear_pts) // 2] if rear_pts else None
        l_med = sorted(left_pts)[len(left_pts) // 2] if left_pts else None
        rt_med = sorted(right_pts)[len(right_pts) // 2] if right_pts else None

        return f_med, r_med, l_med, rt_med

    def _compute_sector_displacement(self, f_med, r_med) -> Optional[float]:
        """Calculates 1D forward displacement from front/rear physical wall distance changes."""
        df = None
        dr = None
        if self.last_front_dist is not None and f_med is not None:
            val = self.last_front_dist - f_med
            if -0.25 <= val <= 0.25:
                df = val

        if self.last_rear_dist is not None and r_med is not None:
            val = r_med - self.last_rear_dist
            if -0.25 <= val <= 0.25:
                dr = val

        if df is not None and dr is not None:
            # Physical consistency check: both walls must move in consistent direction.
            # If front gets closer (df > 0.02) and rear gets closer (dr < -0.02),
            # that is impossible rigid-body motion (compression/scatter noise).
            if (df > 0.02 and dr < -0.02) or (df < -0.02 and dr > 0.02):
                return None
            delta = (df + dr) / 2.0
            if abs(delta) < 0.008:
                return 0.0
            return delta

        elif df is not None:
            if abs(df) < 0.008:
                return 0.0
            if abs(df) <= 0.10:
                return df
            return None

        elif dr is not None:
            if abs(dr) < 0.008:
                return 0.0
            if abs(dr) <= 0.10:
                return dr
            return None

        return None

    def update_from_scan(
        self,
        scan_data,
        commanded_action: str = "IDLE",
        dt: float = 0.1,
        is_executing: bool = False,
        scan_sequence: Optional[int] = None,
        *,
        preserve_history_on_ack_loss: bool = False,
    ) -> Tuple[float, bool, Dict[str, float]]:
        """
        Updates real-time Cart Pose (x, y, theta) from RPLiDAR scans.

        Safety Guarantees:
        - Duplicate `scan_sequence` values are ignored so polling faster than the
          LiDAR scan rate never re-runs ICP or fabricates progress.
        - Never fabricates translation or turn rotation purely from an Arduino ACK
          when scan matching fails or is rotationally degenerate.

        Returns:
            Tuple: (delta_forward_m, is_moving, pose_dict)
        """
        now = time.time()
        if dt <= 0:
            dt = max(0.01, min(now - self.last_update_time, 0.5))
        self.last_update_time = now
        self.last_update_was_duplicate = False
        self.last_update_attempted_match = False
        self.last_update_match_valid = False

        # ---------------------------------------------------------------------
        # 0. Duplicate Scan Sequence Guard
        # ---------------------------------------------------------------------
        if (
            scan_sequence is not None
            and self.last_processed_scan_seq is not None
            and scan_sequence == self.last_processed_scan_seq
        ):
            self.last_update_was_duplicate = True
            self.is_moving = False
            if (not is_executing or commanded_action == "IDLE") and not preserve_history_on_ack_loss:
                self.last_action = commanded_action
            return 0.0, False, self.get_pose()

        f_med, r_med, l_med, rt_med = (
            self._extract_sector_medians(scan_data) if scan_data else (None, None, None, None)
        )

        # ---------------------------------------------------------------------
        # 1. Non-Executing / Stationary Gate
        # ---------------------------------------------------------------------
        # If cart is stationary or command is not actively executing (ACK gating):
        # Freeze pose completely. On a bounded transient ACK timeout during an
        # already-executing movement command (`preserve_history_on_ack_loss=True`),
        # keep the pose frozen (never fabricate motion) WITHOUT clobbering
        # `last_scan` or `last_action`, so the next ACKed cycle matches cleanly
        # against the pre-dropout baseline instead of starving ScanMatcher2D.
        if not is_executing or commanded_action == "IDLE":
            self.is_moving = False
            if (
                preserve_history_on_ack_loss
                and self.last_scan is not None
                and len(self.last_scan) >= 15
                and self.last_action in ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT")
            ):
                self._transient_ack_loss_dt = min(
                    self._transient_ack_loss_dt + max(0.0, float(dt)),
                    1.0,
                )
                if scan_sequence is not None:
                    self.last_processed_scan_seq = scan_sequence
                return 0.0, False, self.get_pose()

            self._transient_ack_loss_dt = 0.0
            if scan_data is not None and len(scan_data) >= 15:
                self.last_scan = scan_data
                if scan_sequence is not None:
                    self.last_processed_scan_seq = scan_sequence
            if f_med is not None: self.last_front_dist = f_med
            if r_med is not None: self.last_rear_dist = r_med
            if l_med is not None: self.last_left_dist = l_med
            if rt_med is not None: self.last_right_dist = rt_med
            self.last_action = commanded_action
            return 0.0, False, self.get_pose()

        # ---------------------------------------------------------------------
        # 2. Action Transition Gate
        # ---------------------------------------------------------------------
        # Re-seed baseline ONLY when starting from IDLE/STOP/None (stationary start or
        # after a STOP/rejected ACK). On continuous MOVING -> MOVING transitions
        # (e.g. MOVE_FORWARD <-> TURN_RIGHT <-> TURN_LEFT <-> MOVE_BACKWARD, including
        # gentle drift-steering pulses), keep running full 2D ScanMatcher2D continuously
        # so real physical (dx, dy, dtheta) is NEVER dropped (fixes ORD_0172 pose drift
        # where 103/103 moving transitions were discarded!).
        moving_actions = ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT")
        prev_action = getattr(self, "last_action", None)
        is_moving_transition = bool(
            prev_action in moving_actions
            and commanded_action in moving_actions
            and prev_action != commanded_action
            and self.last_scan is not None
            and len(self.last_scan) >= 15
        )
        # Also match immediately on STOP/IDLE -> MOVING when a valid stationary baseline
        # scan (`self.last_scan`) already exists (fixes ORD_0243 motion loss on pause/resume
        # cycles while preserving 100% zero-drift stationary freeze!).
        is_resume_from_stop = bool(
            prev_action in ("IDLE", "STOP")
            and commanded_action in moving_actions
            and self.last_scan is not None
            and len(self.last_scan) >= 15
        )
        if prev_action != commanded_action and not is_moving_transition and not is_resume_from_stop:
            self._transient_ack_loss_dt = 0.0
            self.last_action = commanded_action
            if scan_data is not None and len(scan_data) >= 15:
                self.last_scan = scan_data
                if scan_sequence is not None:
                    self.last_processed_scan_seq = scan_sequence
            self.last_front_dist = f_med
            self.last_rear_dist = r_med
            self.last_left_dist = l_med
            self.last_right_dist = rt_med
            self.is_moving = False
            return 0.0, False, self.get_pose()

        self.last_action = commanded_action
        effective_dt = min(max(0.0, float(dt)) + self._transient_ack_loss_dt, 1.0)
        self._transient_ack_loss_dt = 0.0

        # Sector displacement (used for fallback or longitudinal assistance)
        sector_delta = None if (is_moving_transition or is_resume_from_stop) else self._compute_sector_displacement(f_med, r_med)

        delta_forward = 0.0
        used_scan_matcher = False

        # ---------------------------------------------------------------------
        # 3. 2D Scan Matching Evaluation
        # ---------------------------------------------------------------------
        can_match = (
            scan_data is not None
            and len(scan_data) >= 15
            and self.last_scan is not None
            and len(self.last_scan) >= 15
        )

        if can_match:
            # Realistic CartMate kinematic initial guess to accelerate ICP convergence even
            # across faster turns or longer dt ticks (neutral guess on transitions/resumes).
            if is_moving_transition or is_resume_from_stop:
                guess = (0.0, 0.0, 0.0)
            elif commanded_action == "MOVE_FORWARD":
                guess = (0.48 * effective_dt, 0.0, 0.0)
            elif commanded_action == "MOVE_BACKWARD":
                guess = (-0.38 * effective_dt, 0.0, 0.0)
            elif commanded_action == "TURN_LEFT":
                guess = (0.36 * effective_dt, 0.0, 48.0 * effective_dt)
            elif commanded_action == "TURN_RIGHT":
                guess = (0.36 * effective_dt, 0.0, -48.0 * effective_dt)
            else:
                guess = (0.0, 0.0, 0.0)

            match_result = self.scan_matcher.match(
                current_scan=scan_data,
                reference_scan=self.last_scan,
                initial_guess=guess
            )
            self.last_match_result = match_result
            self.last_match_source = "ACTIVE_MOTION"
            self.last_update_attempted_match = True
            if match_result.valid and not match_result.is_degenerate:
                self.last_update_match_valid = True
            elif match_result.valid and match_result.is_degenerate:
                self.last_update_match_valid = bool(
                    (match_result.degeneracy_axis == "theta" and commanded_action in ("MOVE_FORWARD", "MOVE_BACKWARD"))
                    or (match_result.degeneracy_axis == "x" and commanded_action in ("TURN_LEFT", "TURN_RIGHT"))
                )
            else:
                self.last_update_match_valid = False

            # -----------------------------------------------------------------
            # Branch 3A: Valid, Fully Constrained 2D Scan Match
            # -----------------------------------------------------------------
            if match_result.valid and not match_result.is_degenerate:
                used_scan_matcher = True
                self.is_degenerate = False
                self.degeneracy_axis = None
                self.has_longitudinal_uncertainty = False

                dx_ref = match_result.dx
                dy_ref = match_result.dy
                dtheta = match_result.dtheta_deg

                # Sensor jitter deadband (< 5mm translation, < 0.2 deg rotation)
                disp = math.hypot(dx_ref, dy_ref)
                if disp < 0.005 and abs(dtheta) < 0.2:
                    dx_ref = 0.0
                    dy_ref = 0.0
                    dtheta = 0.0
                    disp = 0.0

                delta_forward = dx_ref
                self.is_moving = (disp > 0.005) or (abs(dtheta) > 0.2)

                # World frame pose integration
                rad = math.radians(self.theta)
                self.x += dx_ref * math.cos(rad) - dy_ref * math.sin(rad)
                self.y += dx_ref * math.sin(rad) + dy_ref * math.cos(rad)
                self.theta += dtheta
                self.total_distance_moved += disp

            # -----------------------------------------------------------------
            # Branch 3B: Valid, but Geometrically Degenerate Match
            # -----------------------------------------------------------------
            elif match_result.valid and match_result.is_degenerate:
                used_scan_matcher = True
                self.is_degenerate = True
                self.degeneracy_axis = match_result.degeneracy_axis

                if match_result.degeneracy_axis == "x":
                    # Supermarket Aisle: Longitudinal (X) axis is unconstrained.
                    # Lateral (Y) drift and heading (theta) ARE constrained by aisle walls!
                    self.has_longitudinal_uncertainty = True
                    dy_ref = match_result.dy
                    dtheta = match_result.dtheta_deg
                    dx_ref = 0.0  # Do not pretend LiDAR knows unconstrained forward translation

                    disp = abs(dy_ref)
                    if disp < 0.005 and abs(dtheta) < 0.2:
                        dy_ref = 0.0
                        dtheta = 0.0
                        disp = 0.0

                    delta_forward = 0.0
                    self.is_moving = (disp > 0.005) or (abs(dtheta) > 0.2)

                    rad = math.radians(self.theta)
                    self.x += -dy_ref * math.sin(rad)
                    self.y += dy_ref * math.cos(rad)
                    self.theta += dtheta
                    self.total_distance_moved += disp

                elif match_result.degeneracy_axis == "theta":
                    # Circular room symmetry: rotation unconstrained, translation constrained.
                    # Do NOT fabricate +/-20 deg/s rotation from ACK alone!
                    self.has_longitudinal_uncertainty = (
                        commanded_action in ("TURN_LEFT", "TURN_RIGHT")
                    )
                    dx_ref = match_result.dx
                    dy_ref = match_result.dy
                    disp = math.hypot(dx_ref, dy_ref)
                    if disp < 0.005:
                        dx_ref = 0.0
                        dy_ref = 0.0
                        disp = 0.0

                    delta_forward = dx_ref
                    rad = math.radians(self.theta)
                    self.x += dx_ref * math.cos(rad) - dy_ref * math.sin(rad)
                    self.y += dx_ref * math.sin(rad) + dy_ref * math.cos(rad)
                    self.total_distance_moved += disp
                    self.is_moving = (disp > 0.005)

                else:
                    # General degeneracy (e.g. 'y' axis)
                    self.has_longitudinal_uncertainty = True
                    delta_forward = 0.0
                    self.is_moving = False

        # ---------------------------------------------------------------------
        # 4. Fallback: Scan Match Unavailable / Rejected
        # ---------------------------------------------------------------------
        # Never fabricate turn rotation (+/-20 deg/s) or movement purely from ACK.
        if not used_scan_matcher:
            self.has_longitudinal_uncertainty = True
            delta_forward = sector_delta if sector_delta is not None else 0.0
            self.is_moving = abs(delta_forward) > 0.005

            if abs(delta_forward) > 0.0 and commanded_action in ("MOVE_FORWARD", "MOVE_BACKWARD"):
                rad = math.radians(self.theta)
                self.x += delta_forward * math.cos(rad)
                self.y += delta_forward * math.sin(rad)
                self.total_distance_moved += abs(delta_forward)

        # ---------------------------------------------------------------------
        # 5. Baseline State Update
        # ---------------------------------------------------------------------
        # Preserve `last_scan` across a single transient rejected match during active
        # motion so one noisy/glitched revolution (ORD_0243 i=166/252) does not erase
        # real displacement; re-seed normally on valid matches or >=2 consecutive misses.
        if used_scan_matcher:
            self._consecutive_failed_matches = 0
            if scan_data is not None and len(scan_data) >= 15:
                self.last_scan = scan_data
        else:
            self._consecutive_failed_matches += 1
            if (
                self._consecutive_failed_matches >= 2
                and scan_data is not None
                and len(scan_data) >= 15
            ):
                self.last_scan = scan_data
                self._consecutive_failed_matches = 0
        if scan_sequence is not None:
            self.last_processed_scan_seq = scan_sequence
        if f_med is not None: self.last_front_dist = f_med
        if r_med is not None: self.last_rear_dist = r_med
        if l_med is not None: self.last_left_dist = l_med
        if rt_med is not None: self.last_right_dist = rt_med

        # Normalize heading to [-180.0, 180.0]
        while self.theta > 180.0: self.theta -= 360.0
        while self.theta < -180.0: self.theta += 360.0

        return delta_forward, self.is_moving, self.get_pose()
