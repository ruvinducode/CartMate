#!/usr/bin/env python3
import time
import math
import threading
from typing import Any, NamedTuple, Optional, Tuple, Union
from rplidar import (
    BOOST_PROVISIONAL_ANGLE_OFFSET_DEG,
    RPLidar,
    _SCAN_TYPE,
)


def _is_valid_scalar(value: Any) -> bool:
    """Returns True only for immutable numeric scalar primitives (int/float, excluding bool)."""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _freeze_raw_points(
    raw_points: Any,
) -> Tuple[Tuple[Union[int, float], Union[int, float], Union[int, float]], ...]:
    """
    Validates and deep-freezes a scan sequence into an immutable tuple of
    3-element `(quality, angle_deg, distance_mm)` scalar tuples.

    Accepts `int` and `float` scalar primitives (preserving raw NaN/Inf/range
    values for downstream snapshot filtering without silent conversion).
    Explicitly rejects `bool`, `list`, `dict`, `set`, `bytearray`, nested
    containers, strings, and any non-3-element measurement structure.
    """
    if not isinstance(raw_points, (tuple, list)):
        raise ValueError(
            f"raw_points must be a tuple or list of 3-element measurements, "
            f"got {type(raw_points).__name__}"
        )
    frozen = []
    for idx, pt in enumerate(raw_points):
        if not isinstance(pt, (tuple, list)) or len(pt) != 3:
            raise ValueError(
                f"Malformed measurement at index {idx}: expected 3-element "
                f"tuple/list (quality, angle_deg, distance_mm), got {pt!r}"
            )
        q, a, d = pt[0], pt[1], pt[2]
        if not (_is_valid_scalar(q) and _is_valid_scalar(a) and _is_valid_scalar(d)):
            raise ValueError(
                f"Malformed scalar value in measurement at index {idx}: "
                f"expected numeric int/float (excluding bool), got ({q!r}, {a!r}, {d!r})"
            )
        frozen.append((q, a, d))
    return tuple(frozen)


class _LidarScanRecordBase(NamedTuple):
    raw_points: Tuple[Tuple[Union[int, float], Union[int, float], Union[int, float]], ...]
    timestamp_monotonic: float
    sequence_number: int


class LidarScanRecord(_LidarScanRecordBase):
    """
    Deeply immutable raw LiDAR scan record published by ObstacleDetector upon
    completion of a full 360-degree scan revolution.

    Implemented as a 3-element NamedTuple subclass `(raw_points,
    timestamp_monotonic, sequence_number)` with runtime validation so it provides:
    - Deep immutability (frozen outer tuple and validated 3-scalar inner tuples).
    - Named attribute access plus derived `point_count`.
    - Direct compatibility with `LidarScanSnapshot.from_raw_scan()` and
      `ShadowEvaluationWorker._coerce_scan_record()` without upward imports.

    Timestamp Semantics:
    - `sequence_number` is strictly increasing for successive accepted scans.
    - `timestamp_monotonic` comes from `time.monotonic()` and is non-decreasing
      (not guaranteed strictly increasing for rapid back-to-back calls).

    NOTE: This record carries raw sensor measurements only. It performs no
    coordinate transformation or coverage check and never authorizes movement.
    """

    def __new__(
        cls,
        raw_points: Any,
        timestamp_monotonic: float,
        sequence_number: int,
    ) -> "LidarScanRecord":
        frozen_points = _freeze_raw_points(raw_points)
        if (
            not _is_valid_scalar(timestamp_monotonic)
            or math.isnan(timestamp_monotonic)
            or math.isinf(timestamp_monotonic)
        ):
            raise ValueError(
                f"timestamp_monotonic must be a finite numeric scalar, got {timestamp_monotonic!r}"
            )
        if (
            not isinstance(sequence_number, int)
            or isinstance(sequence_number, bool)
            or sequence_number < 0
        ):
            raise ValueError(
                f"sequence_number must be a non-negative int, got {sequence_number!r}"
            )
        return super().__new__(cls, frozen_points, float(timestamp_monotonic), sequence_number)

    @classmethod
    def _from_validated(
        cls,
        frozen_points: Tuple[Tuple[Union[int, float], Union[int, float], Union[int, float]], ...],
        timestamp_monotonic: float,
        sequence_number: int,
    ) -> "LidarScanRecord":
        """O(1) internal constructor for already-validated frozen scan points."""
        return super().__new__(cls, frozen_points, timestamp_monotonic, sequence_number)

    @property
    def point_count(self) -> int:
        """Number of raw measurement tuples in this completed scan."""
        return len(self.raw_points)

# Safe patch for RPLidar upstream bug where get_health() returns a warning string
# when input buffer is non-empty. NEVER fabricate ('Good', 0) on genuine serial or
# protocol errors (e.g. Descriptor length mismatch, disconnect, hardware fault).
_orig_rplidar_get_health = RPLidar.get_health
_orig_rplidar_start = RPLidar.start


def _disable_serial_hupcl(serial_obj: Any) -> bool:
    """
    Clears Linux `termios.HUPCL` on a real serial file descriptor when supported so
    `close()` / `disconnect()` does not drop DTR to False (which on RPLiDAR A1
    CP2102 adapters would re-energize the turret motor after `stop_motor()`).
    No-op for mocked serial objects without a numeric `fileno()`.
    """
    if serial_obj is None or not hasattr(serial_obj, "fileno"):
        return False
    try:
        import termios
        fd = serial_obj.fileno()
        if not isinstance(fd, int) or fd < 0:
            return False
        attrs = termios.tcgetattr(fd)
        attrs[2] &= ~termios.HUPCL
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return True
    except Exception:
        return False


def _safe_get_health(self):
    if hasattr(self, '_serial') and self._serial and self._serial.inWaiting() > 0:
        self._serial.flushInput()
    health = _orig_rplidar_get_health(self)
    if isinstance(health, tuple) and len(health) == 2:
        return health
    # Only retry once for the upstream string-return buffer-not-empty bug
    if hasattr(self, '_serial') and self._serial:
        self._serial.flushInput()
    health = _orig_rplidar_get_health(self)
    if isinstance(health, tuple) and len(health) == 2:
        return health
    raise RuntimeError(f"RPLiDAR get_health() returned invalid response: {health!r}")


def _safe_start(self, scan_type='normal'):
    if hasattr(self, '_serial') and self._serial and self._serial.inWaiting() > 0:
        self._serial.flushInput()
    try:
        return _orig_rplidar_start(self, scan_type)
    except ValueError as e:
        if "too many values to unpack" in str(e):
            if hasattr(self, '_serial') and self._serial:
                self._serial.flushInput()
            return _orig_rplidar_start(self, scan_type)
        raise

RPLidar.get_health = _safe_get_health
RPLidar.start = _safe_start

# Validated scan-completeness defaults aligned with Phase 2.6.B.1 / 2.7
DEFAULT_MIN_COMPLETE_POSITIVE_POINTS = 36
DEFAULT_MIN_COMPLETE_ANGULAR_SPAN_DEG = 300.0
DEFAULT_MAX_COMPLETE_CIRCULAR_GAP_DEG = 60.0

# Forward-only straight-travel scan-readiness defaults (matches CandidateCoverageValidator
# forward corridor [-60.0, +60.0] deg so side metal support bars and rear Raspberry Pi
# self-occlusion outside the forward corridor do not falsely reject synchronized frames;
# strict 10.0 deg coverage gap enforcement remains inside CandidateCoverageValidator).
DEFAULT_FORWARD_READINESS_HALF_ANGLE_DEG = 60.0
DEFAULT_MIN_FORWARD_READINESS_POINTS = 12
DEFAULT_MIN_FORWARD_READINESS_SPAN_DEG = 90.0
DEFAULT_MAX_FORWARD_READINESS_GAP_DEG = 60.0


def _compute_angular_span_and_max_gap(angles_deg) -> Tuple[float, float]:
    """
    Computes `(angular_span_deg, max_circular_gap_deg)` for finite angles in [0, 360).
    Returns `(0.0, 360.0)` when fewer than 2 valid angles are present.
    """
    if len(angles_deg) < 2:
        return 0.0, 360.0
    sorted_ang = sorted(a % 360.0 for a in angles_deg)
    max_gap = 0.0
    for idx in range(len(sorted_ang) - 1):
        gap = sorted_ang[idx + 1] - sorted_ang[idx]
        if gap > max_gap:
            max_gap = gap
    wrap_gap = (360.0 - sorted_ang[-1]) + sorted_ang[0]
    if wrap_gap > max_gap:
        max_gap = wrap_gap
    span = max(0.0, 360.0 - max_gap)
    return span, max_gap


# Production default RPLiDAR A1M8-R6 scan mode: Boost (mode 2, descriptor 0x84, ~7.87 kHz).
# Standard mode ('normal', 0x81) remains supported via explicit scan_type='normal'.
DEFAULT_LIDAR_SCAN_TYPE = 'boost'
MAX_SINGLE_REVOLUTION_SWEEP_DEG = 390.0  # Reject merged multi-revolution frames fail-closed


class ObstacleDetector:
    def __init__(
        self,
        port='/dev/ttyUSB0',
        safe_distance_m=0.20,
        lidar_angle_offset=0.0,
        motor_settle_delay_s=0.50,
        min_complete_points=DEFAULT_MIN_COMPLETE_POSITIVE_POINTS,
        min_complete_span_deg=DEFAULT_MIN_COMPLETE_ANGULAR_SPAN_DEG,
        max_complete_gap_deg=DEFAULT_MAX_COMPLETE_CIRCULAR_GAP_DEG,
        scan_type=DEFAULT_LIDAR_SCAN_TYPE,
        boost_angle_offset_deg=BOOST_PROVISIONAL_ANGLE_OFFSET_DEG,
        clockwise_angles: bool = False,
    ):
        norm_scan_type = str(scan_type).strip().lower()
        if norm_scan_type not in _SCAN_TYPE:
            raise ValueError(
                f"Unsupported scan_type {scan_type!r}; expected one of {sorted(_SCAN_TYPE.keys())}"
            )
        if (
            not _is_valid_scalar(boost_angle_offset_deg)
            or not math.isfinite(boost_angle_offset_deg)
        ):
            raise ValueError(f"boost_angle_offset_deg must be finite, got {boost_angle_offset_deg!r}")
        self.port = port
        self.safe_distance_m = safe_distance_m
        self.safe_distance_mm = safe_distance_m * 1000.0  # Convert meters to mm (20cm default)
        # Physical mounting boresight offset (0.0 deg until CAL-01..CAL-05 calibration).
        # Separate from `boost_angle_offset_deg` (applied ONCE inside RPLidar 0x84 decoder)
        # so Boost mode alignment is never double-applied.
        self.lidar_angle_offset = float(lidar_angle_offset)
        self.scan_type = norm_scan_type
        self.boost_angle_offset_deg = float(boost_angle_offset_deg)
        self.clockwise_angles = bool(clockwise_angles)
        self.motor_settle_delay_s = float(motor_settle_delay_s)
        self.min_complete_points = int(min_complete_points)
        self.min_complete_span_deg = float(min_complete_span_deg)
        self.max_complete_gap_deg = float(max_complete_gap_deg)
        self.lidar = None
        self.is_running = False
        self.lock = threading.Lock()
        self.latest_scan = []
        self.last_scan_time = 0.0
        self.last_scan_monotonic = 0.0
        self.scan_count = 0
        self._latest_scan_record: Optional[LidarScanRecord] = None
        self.scan_thread = None

        # Synchronization, reliability, and cleanup diagnostics
        self.is_synchronized: bool = False
        self._sync_announced: bool = False
        self.pre_sync_discarded_count = 0
        self.incomplete_revolutions_rejected = 0
        self.merged_revolutions_rejected = 0
        self.descriptor_error_count = 0
        self.checksum_error_count = 0
        self.resync_count = 0
        self.last_stream_error: Optional[str] = None
        self.last_cleanup_status: Optional[dict] = None

    def connect(self):
        try:
            print(f"🛰️ Initializing RPLiDAR on {self.port} (mode={self.scan_type})...")
            self.lidar = RPLidar(
                self.port,
                use_pwm=False,
                boost_angle_offset_deg=self.boost_angle_offset_deg,
            )
            serial_obj = getattr(self.lidar, '_serial', None)
            _disable_serial_hupcl(serial_obj)
            # Clear any residual scanning state from a previous session before starting
            try:
                self.lidar.stop()
            except Exception:
                pass
            if serial_obj is not None and hasattr(serial_obj, 'flushInput'):
                serial_obj.flushInput()
            print(
                f"✅ RPLiDAR Connected for Obstacle Detection "
                f"(mode={self.scan_type}, {self.safe_distance_m * 100:.0f}cm Safety Threshold)!"
            )
            self.is_running = True

            # Start persistent background scanning thread for synchronized 360° coverage
            self.scan_thread = threading.Thread(target=self._scan_loop, daemon=True)
            self.scan_thread.start()
            return True
        except Exception as e:
            print(f"❌ Failed to connect RPLiDAR: {e}")
            return False

    def assess_scan_completeness(
        self,
        scan_data,
        *,
        min_positive_points: Optional[int] = None,
        min_angular_span_deg: Optional[float] = None,
        max_circular_gap_deg: Optional[float] = None,
        require_front_sector: bool = True,
    ) -> dict:
        """
        Evaluates whether a scan represents a valid, sufficiently complete 360-degree
        revolution (never relying on scalar point count alone).
        """
        req_pts = self.min_complete_points if min_positive_points is None else int(min_positive_points)
        req_span = self.min_complete_span_deg if min_angular_span_deg is None else float(min_angular_span_deg)
        req_gap = self.max_complete_gap_deg if max_circular_gap_deg is None else float(max_circular_gap_deg)

        if not scan_data or isinstance(scan_data, (str, bytes, bytearray, dict)):
            return {
                "is_complete": False,
                "valid_point_count": 0,
                "angular_span_deg": 0.0,
                "max_circular_gap_deg": 360.0,
                "front_points_count": 0,
                "reasons": ["empty_or_invalid_scan"],
            }

        valid_angles = []
        front_pts = 0
        for pt in scan_data:
            if not isinstance(pt, (tuple, list)) or len(pt) < 3:
                continue
            q, raw_angle, dist_mm = pt[0], pt[1], pt[2]
            if not (_is_valid_scalar(q) and _is_valid_scalar(raw_angle) and _is_valid_scalar(dist_mm)):
                continue
            if not (math.isfinite(q) and math.isfinite(raw_angle) and math.isfinite(dist_mm)):
                continue
            if dist_mm <= 60.0 or dist_mm > 8000.0:
                continue
            angle = (float(raw_angle) + self.lidar_angle_offset) % 360.0
            valid_angles.append(angle)
            if angle >= 335.0 or angle <= 25.0:
                front_pts += 1

        span_deg, max_gap_deg = _compute_angular_span_and_max_gap(valid_angles)
        reasons = []
        if len(valid_angles) < req_pts:
            reasons.append(f"insufficient_valid_points({len(valid_angles)}<{req_pts})")
        if span_deg < req_span:
            reasons.append(f"insufficient_angular_span({span_deg:.1f}<{req_span:.1f}deg)")
        if max_gap_deg > req_gap:
            reasons.append(f"excessive_circular_gap({max_gap_deg:.1f}>{req_gap:.1f}deg)")
        if require_front_sector and front_pts <= 0:
            reasons.append("zero_front_sector_points")

        return {
            "is_complete": len(reasons) == 0,
            "valid_point_count": len(valid_angles),
            "angular_span_deg": round(span_deg, 2),
            "max_circular_gap_deg": round(max_gap_deg, 2),
            "front_points_count": front_pts,
            "reasons": reasons,
        }

    def assess_forward_scan_readiness(
        self,
        scan_data,
        *,
        forward_half_angle_deg: float = DEFAULT_FORWARD_READINESS_HALF_ANGLE_DEG,
        min_forward_points: int = DEFAULT_MIN_FORWARD_READINESS_POINTS,
        min_forward_span_deg: float = DEFAULT_MIN_FORWARD_READINESS_SPAN_DEG,
        max_forward_gap_deg: float = DEFAULT_MAX_FORWARD_READINESS_GAP_DEG,
        require_front_sector: bool = True,
    ) -> dict:
        """
        Evaluates whether a synchronized LiDAR scan provides valid observations across
        the required forward travel sector `[-forward_half_angle_deg, +forward_half_angle_deg]`
        WITHOUT requiring full 360-degree coverage behind or beside the cart (ignoring
        blind sectors caused by the left/right metal support bars and rear Raspberry Pi).

        NOTE: This is a frame-readiness gate only; candidate-specific ray-level coverage
        with the unchanged 10.0-degree max angular gap is still strictly enforced by
        `CandidateCoverageValidator` before authorizing straight-forward motion, and full
        swept-path coverage is still strictly enforced for turning/curved paths.
        """
        half_ang = float(forward_half_angle_deg)
        req_pts = int(min_forward_points)
        req_span = float(min_forward_span_deg)
        req_gap = float(max_forward_gap_deg)

        if (
            not scan_data
            or isinstance(scan_data, (str, bytes, bytearray, dict))
            or not math.isfinite(half_ang)
            or half_ang <= 0.0
            or half_ang > 180.0
        ):
            return {
                "is_ready": False,
                "forward_half_angle_deg": half_ang if math.isfinite(half_ang) else 0.0,
                "forward_point_count": 0,
                "front_points_count": 0,
                "forward_span_deg": 0.0,
                "max_forward_gap_deg": round(2.0 * half_ang, 2) if math.isfinite(half_ang) and half_ang > 0 else 360.0,
                "reasons": ["empty_or_invalid_scan"],
            }

        fwd_signed_angles = []
        front_pts = 0
        for pt in scan_data:
            if not isinstance(pt, (tuple, list)) or len(pt) < 3:
                continue
            q, raw_angle, dist_mm = pt[0], pt[1], pt[2]
            if not (_is_valid_scalar(q) and _is_valid_scalar(raw_angle) and _is_valid_scalar(dist_mm)):
                continue
            if not (math.isfinite(q) and math.isfinite(raw_angle) and math.isfinite(dist_mm)):
                continue
            if dist_mm <= 60.0 or dist_mm > 8000.0:
                continue
            angle = (float(raw_angle) + self.lidar_angle_offset) % 360.0
            signed = ((angle + 180.0) % 360.0) - 180.0
            if signed == -180.0:
                signed = 180.0
            if abs(signed) <= half_ang + 1e-9:
                fwd_signed_angles.append(signed)
            if abs(signed) <= 25.0 + 1e-9:
                front_pts += 1

        if len(fwd_signed_angles) < 2:
            span_deg = 0.0
            max_gap_deg = 2.0 * half_ang
        else:
            fwd_signed_angles.sort()
            span_deg = fwd_signed_angles[-1] - fwd_signed_angles[0]
            max_gap_deg = max(
                0.0,
                fwd_signed_angles[0] - (-half_ang),
                half_ang - fwd_signed_angles[-1],
            )
            for idx in range(len(fwd_signed_angles) - 1):
                gap = fwd_signed_angles[idx + 1] - fwd_signed_angles[idx]
                if gap > max_gap_deg:
                    max_gap_deg = gap

        reasons = []
        if len(fwd_signed_angles) < req_pts:
            reasons.append(f"insufficient_forward_points({len(fwd_signed_angles)}<{req_pts})")
        if span_deg < req_span:
            reasons.append(f"insufficient_forward_span({span_deg:.1f}<{req_span:.1f}deg)")
        if max_gap_deg > req_gap:
            reasons.append(f"excessive_forward_gap({max_gap_deg:.1f}>{req_gap:.1f}deg)")
        if require_front_sector and front_pts <= 0:
            reasons.append("zero_front_sector_points")

        return {
            "is_ready": len(reasons) == 0,
            "forward_half_angle_deg": half_ang,
            "forward_point_count": len(fwd_signed_angles),
            "front_points_count": front_pts,
            "forward_span_deg": round(span_deg, 2),
            "max_forward_gap_deg": round(max_gap_deg, 2),
            "reasons": reasons,
        }

    def _publish_completed_scan(self, scan) -> bool:
        """
        Validates a completed raw LiDAR scan and atomically publishes it to
        both legacy storage and the immutable `LidarScanRecord` slot under
        `self.lock`.

        Validation and deep freezing execute completely before acquiring
        `self.lock` or mutating any state. Empty scans, undersized scans
        (`len <= 5`), and scans containing any malformed or non-scalar
        measurement are rejected (returning `False`) without modifying
        `latest_scan`, `last_scan_time`, `last_scan_monotonic`, `scan_count`,
        or `_latest_scan_record`.

        Timestamp Semantics:
        - `sequence_number` is strictly increasing for each accepted scan.
        - `timestamp_monotonic` uses `time.monotonic()` and is non-decreasing
          (not guaranteed strictly increasing across rapid back-to-back calls).

        Performs zero coordinate transformations or coverage calculations.
        """
        if not scan or isinstance(scan, (str, bytes, bytearray, dict)):
            return False
        try:
            raw_list = list(scan)
        except TypeError:
            return False
        if len(raw_list) <= 5:
            return False

        # Validate & deep-freeze all measurements outside self.lock before any state mutation
        try:
            frozen_points = _freeze_raw_points(raw_list)
        except ValueError:
            return False

        legacy_copy = list(frozen_points)

        with self.lock:
            t_mono = time.monotonic()
            t_wall = time.time()
            self.latest_scan = legacy_copy
            self.last_scan_time = t_wall
            self.last_scan_monotonic = t_mono
            self.scan_count += 1
            self._latest_scan_record = LidarScanRecord._from_validated(
                frozen_points=frozen_points,
                timestamp_monotonic=t_mono,
                sequence_number=self.scan_count,
            )
        return True

    def _drain_serial_quietly(self) -> None:
        """Drains residual USB-UART bytes before sending GET_HEALTH or SCAN."""
        if not self.lidar:
            return
        if hasattr(self.lidar, '_drain_input'):
            try:
                self.lidar._drain_input()
                return
            except Exception:
                pass
        serial_obj = getattr(self.lidar, '_serial', None)
        if serial_obj is not None and hasattr(serial_obj, 'flushInput'):
            try:
                serial_obj.flushInput()
            except Exception:
                pass

    def _prepare_motor_and_stream(self) -> None:
        """
        Ensures clean motor spin-up and serial synchronization before starting a scan
        stream so stale bytes or immediate A2 PWM commands do not collide with
        GET_HEALTH / SCAN descriptor reads.
        """
        if not self.lidar:
            return
        serial_obj = getattr(self.lidar, '_serial', None)
        _disable_serial_hupcl(serial_obj)
        if hasattr(self.lidar, 'stop'):
            try:
                self.lidar.stop()
            except Exception:
                pass
        self._drain_serial_quietly()
        if hasattr(self.lidar, 'start_motor') and not getattr(self.lidar, 'motor_running', False):
            self.lidar.start_motor()
            print(
                "🛰️ [RPLiDAR] Motor started (A1 DTR); waiting for turret RPM lock & "
                "first synchronized 360° scan (typical A1 startup ~6.5s)..."
            )
            if self.motor_settle_delay_s > 0.0:
                time.sleep(self.motor_settle_delay_s)
            self._drain_serial_quietly()

    def _iter_synchronized_scans(self):
        """
        Reads raw measurements from `iter_measures(scan_type=self.scan_type)`, explicitly
        discarding all pre-synchronization measurements before the FIRST genuine
        `new_scan=True` boundary, resetting sync state after any internal buffer-overflow
        stream reset, rejecting merged multi-revolution frames (cumulative forward angular
        sweep > 390 deg), and yielding only clean single synchronized revolutions that
        satisfy either full 360-deg completeness or forward-sector readiness.
        """
        synced = False
        self.is_synchronized = False
        current_scan = []
        last_angle_deg: Optional[float] = None
        cumulative_sweep_deg: float = 0.0
        rev_merged: bool = False
        last_reset_count = getattr(self.lidar, 'stream_reset_count', 0)
        for new_scan, quality, angle, distance in self.lidar.iter_measures(
            scan_type=self.scan_type, max_buf_meas=6000
        ):
            if not self.is_running:
                break
            cur_reset_count = getattr(self.lidar, 'stream_reset_count', 0)
            if cur_reset_count != last_reset_count:
                # Stream reset occurred inside driver (e.g. buffer overflow):
                # discard in-progress revolution and re-sync on next new_scan=True.
                last_reset_count = cur_reset_count
                synced = False
                self.is_synchronized = False
                current_scan = []
                last_angle_deg = None
                cumulative_sweep_deg = 0.0
                rev_merged = False
                self.resync_count += 1

            is_new = bool(new_scan)
            if not synced:
                if not is_new:
                    self.pre_sync_discarded_count += 1
                    continue
                # First genuine new_scan=True boundary begins revolution 1
                synced = True
                current_scan = []
                last_angle_deg = None
                cumulative_sweep_deg = 0.0
                rev_merged = False
            elif is_new:
                # Closing sync boundary for the completed synchronized revolution.
                # Reject merged multi-revolution frames fail-closed; otherwise accept
                # revolutions that satisfy full 360-deg completeness OR forward-sector
                # readiness (so side metal-bar / rear Raspberry Pi blind sectors do not
                # discard valid forward scans while partial startup revolutions are rejected).
                if rev_merged or cumulative_sweep_deg > MAX_SINGLE_REVOLUTION_SWEEP_DEG:
                    self.merged_revolutions_rejected += 1
                    self.incomplete_revolutions_rejected += 1
                else:
                    comp = self.assess_scan_completeness(
                        current_scan, require_front_sector=False
                    )
                    fwd_ready = self.assess_forward_scan_readiness(
                        current_scan, require_front_sector=True
                    )
                    if comp["is_complete"] or fwd_ready["is_ready"]:
                        self.is_synchronized = True
                        yield current_scan
                    else:
                        self.incomplete_revolutions_rejected += 1
                current_scan = []
                last_angle_deg = None
                cumulative_sweep_deg = 0.0
                rev_merged = False

            if _is_valid_scalar(angle) and math.isfinite(angle):
                norm_a = float(angle) % 360.0
                if last_angle_deg is not None:
                    da = ((norm_a - last_angle_deg + 180.0) % 360.0) - 180.0
                    cumulative_sweep_deg += da
                    if cumulative_sweep_deg > MAX_SINGLE_REVOLUTION_SWEEP_DEG:
                        rev_merged = True
                last_angle_deg = norm_a

            if (
                _is_valid_scalar(distance)
                and math.isfinite(distance)
                and distance > 0
                and _is_valid_scalar(quality)
                and math.isfinite(quality)
                and _is_valid_scalar(angle)
                and math.isfinite(angle)
            ):
                out_angle = (360.0 - float(angle)) % 360.0 if self.clockwise_angles else angle
                current_scan.append((quality, out_angle, distance))

    def _scan_loop(self):
        """Continuously reads synchronized 360° scans from RPLiDAR with clean resynchronization."""
        consecutive_errors = 0
        while self.is_running and self.lidar:
            try:
                if hasattr(self.lidar, 'iter_measures'):
                    self._prepare_motor_and_stream()
                    scan_iter = self._iter_synchronized_scans()
                else:
                    # Compatibility path for mocked test doubles exposing only iter_scans()
                    self.is_synchronized = True
                    scan_iter = self.lidar.iter_scans(max_buf_meas=6000)

                for scan in scan_iter:
                    if not self.is_running:
                        break
                    if self._publish_completed_scan(scan):
                        consecutive_errors = 0
                        self.last_stream_error = None
                        self.checksum_error_count = getattr(
                            self.lidar, 'checksum_error_count', self.checksum_error_count
                        )
                        if not self._sync_announced:
                            self._sync_announced = True
                            print(
                                f"✅ [RPLiDAR] Synchronized {self.scan_type.upper()} scan stream active ({len(scan)} pts)."
                            )
            except Exception as e:
                if not self.is_running:
                    break
                self.is_synchronized = False
                self._sync_announced = False
                consecutive_errors += 1
                self.resync_count += 1
                self.checksum_error_count = getattr(
                    self.lidar, 'checksum_error_count', self.checksum_error_count
                )
                err_text = str(e)
                if "descriptor" in err_text.lower():
                    self.descriptor_error_count += 1
                self.last_stream_error = f"{type(e).__name__}: {e}"
                if consecutive_errors in (1, 3, 6) or consecutive_errors % 5 == 0:
                    print(
                        f"⚠️ [RPLiDAR] Scan interrupted ({e}) "
                        f"[mode={self.scan_type}, attempt={consecutive_errors}, "
                        f"desc_errs={self.descriptor_error_count}, csum_errs={self.checksum_error_count}]. "
                        f"Resynchronizing stream..."
                    )

                # Clean and resynchronize serial buffer
                try:
                    if self.lidar:
                        self.lidar.stop()
                        self._drain_serial_quietly()
                        if hasattr(self.lidar, 'clean_input'):
                            self.lidar.clean_input()
                except Exception:
                    pass

                # On repeated descriptor/sync errors (attempt 3), issue clean sensor core reset
                if consecutive_errors == 3 and hasattr(self.lidar, 'reset'):
                    print("🔄 [RPLiDAR] Issuing clean sensor core reset to recover descriptor sync...")
                    try:
                        self.lidar.reset()
                        self._drain_serial_quietly()
                        if hasattr(self.lidar, 'start_motor'):
                            self.lidar.start_motor()
                            time.sleep(max(0.3, self.motor_settle_delay_s))
                            self._drain_serial_quietly()
                    except Exception as reset_err:
                        print(f"⚠️ [RPLiDAR] Core reset warning: {reset_err}")
                # If desync persists (6+ consecutive errors), cleanly reconnect serial link
                elif consecutive_errors >= 6:
                    print("🔄 [RPLiDAR] Persistent desync detected. Reconnecting serial link cleanly...")
                    try:
                        self.lidar.disconnect()
                        time.sleep(0.5)
                        self.lidar.connect()
                        _disable_serial_hupcl(getattr(self.lidar, '_serial', None))
                        if hasattr(self.lidar, 'stop'):
                            try:
                                self.lidar.stop()
                            except Exception:
                                pass
                        self._drain_serial_quietly()
                        self.lidar.start_motor()
                        time.sleep(max(0.5, self.motor_settle_delay_s))
                        self._drain_serial_quietly()
                        consecutive_errors = 0
                    except Exception as re_err:
                        print(f"❌ [RPLiDAR] Reconnection failed: {re_err}")
                        time.sleep(1.0)
                else:
                    time.sleep(0.15)

    def get_latest_scan(self):
        """Returns thread-safe latest complete 360° scan"""
        with self.lock:
            return list(self.latest_scan)

    def get_latest_scan_record(self) -> Optional[LidarScanRecord]:
        """
        Returns the latest completed immutable `LidarScanRecord`, or `None` if
        no completed scan has been received yet.

        Non-blocking O(1) retrieval: never waits for a new LiDAR revolution and
        returns a frozen record so callers cannot mutate detector state.
        """
        with self.lock:
            return self._latest_scan_record

    def is_scanning_active(self, max_stale_sec=1.5, now_monotonic=None):
        """Checks if LiDAR is actively producing fresh scan frames using monotonic time."""
        if (
            not isinstance(max_stale_sec, (int, float))
            or isinstance(max_stale_sec, bool)
            or not math.isfinite(max_stale_sec)
            or max_stale_sec <= 0.0
        ):
            return False
        now_mono = now_monotonic if now_monotonic is not None else time.monotonic()
        if (
            not isinstance(now_mono, (int, float))
            or isinstance(now_mono, bool)
            or not math.isfinite(now_mono)
        ):
            return False
        with self.lock:
            ts_mono = self.last_scan_monotonic
            count = self.scan_count
        if (
            count <= 0
            or not isinstance(ts_mono, (int, float))
            or isinstance(ts_mono, bool)
            or not math.isfinite(ts_mono)
            or ts_mono <= 0.0
        ):
            return False
        age = now_mono - ts_mono
        return 0.0 <= age <= max_stale_sec

    def assess_front_obstacle(self, scan_data, threshold_m=None, corridor_half_width_m=0.32) -> dict:
        """
        Fail-closed assessment of the cart's forward driving corridor.

        Guarantees:
        - Empty/None/invalid scans or scans with ZERO valid points in the forward
          zone NEVER return Clear; they return `is_blocked=True`,
          `status='UNKNOWN_NO_FRONT_POINTS'` (or `'UNKNOWN_INVALID_SCAN'`), and
          `min_dist_m=None`.
        - Real obstacles within `threshold_m` inside the lateral corridor return
          `is_blocked=True`, `status='OBSTACLE_BLOCKED'`, and exact `min_dist_m`.
        """
        if not scan_data or isinstance(scan_data, (str, bytes, bytearray, dict)):
            return {
                "is_blocked": True,
                "status": "UNKNOWN_INVALID_SCAN",
                "min_dist_m": None,
                "front_points_count": 0,
                "reason": "LiDAR scan is empty or invalid (fail-closed).",
            }

        threshold_mm = (threshold_m * 1000.0) if threshold_m is not None else self.safe_distance_mm
        corridor_min_distance = float('inf')
        cone_min_distance = float('inf')
        blocking_min_distance = float('inf')
        obstacle_detected = False
        front_valid_pts = 0

        min_chassis_dist_mm = 60.0  # Ignore robot frame/noise within 6cm
        corridor_half_width_mm = corridor_half_width_m * 1000.0

        for point in scan_data:
            if not isinstance(point, (tuple, list)) or len(point) < 3:
                continue
            quality, raw_angle, distance_mm = point[0], point[1], point[2]
            if not (_is_valid_scalar(raw_angle) and _is_valid_scalar(distance_mm)):
                continue
            if not (math.isfinite(raw_angle) and math.isfinite(distance_mm)):
                continue

            # Ignore invalid readings or cart's own body frame (< 6cm)
            if distance_mm <= min_chassis_dist_mm or distance_mm > 8000.0:
                continue

            # Apply LiDAR mounting offset
            angle = (float(raw_angle) + self.lidar_angle_offset) % 360.0
            signed_angle = ((angle + 180.0) % 360.0) - 180.0
            if signed_angle == -180.0:
                signed_angle = 180.0

            # Forward Cartesian projection: rx = forward distance, ry = lateral distance
            rad = math.radians(angle)
            rx_mm = distance_mm * math.cos(rad)
            ry_mm = distance_mm * math.sin(rad)

            # Only points in FRONT of the chassis
            if rx_mm <= min_chassis_dist_mm:
                continue

            in_lateral_corridor = abs(ry_mm) <= corridor_half_width_mm
            in_forward_sector = abs(signed_angle) <= DEFAULT_FORWARD_READINESS_HALF_ANGLE_DEG + 1e-9
            is_in_front_corridor = (rx_mm <= threshold_mm and in_lateral_corridor and in_forward_sector)
            is_in_front_cone = (angle >= 335.0 or angle <= 25.0)

            # Count all valid measurements across the genuine +-25 deg forward cone
            # (consistent with assess_scan_completeness and get_sector_clearances) as
            # well as close front-corridor returns, without truncating distant cone
            # points to a narrow lateral pinhole.
            if is_in_front_corridor or is_in_front_cone:
                front_valid_pts += 1
                if distance_mm < cone_min_distance:
                    cone_min_distance = distance_mm
                if in_lateral_corridor and distance_mm < corridor_min_distance:
                    corridor_min_distance = distance_mm

                # Trigger obstacle flag strictly when obstructing the forward driving corridor
                if distance_mm <= threshold_mm and in_lateral_corridor:
                    obstacle_detected = True
                    if distance_mm < blocking_min_distance:
                        blocking_min_distance = distance_mm

        if front_valid_pts == 0:
            return {
                "is_blocked": True,
                "status": "UNKNOWN_NO_FRONT_POINTS",
                "min_dist_m": None,
                "front_points_count": 0,
                "reason": "Zero valid LiDAR points in forward cone; unknown space treated as blocked.",
            }

        if obstacle_detected:
            min_dist_m = blocking_min_distance / 1000.0
            return {
                "is_blocked": True,
                "status": "OBSTACLE_BLOCKED",
                "min_dist_m": min_dist_m,
                "front_points_count": front_valid_pts,
                "reason": f"Front LiDAR obstacle at {min_dist_m:.3f}m (<= {threshold_mm/1000.0:.2f}m).",
            }
        front_min_distance = (
            corridor_min_distance if corridor_min_distance < float('inf') else cone_min_distance
        )
        min_dist_m = front_min_distance / 1000.0
        return {
            "is_blocked": False,
            "status": "CLEAR",
            "min_dist_m": min_dist_m,
            "front_points_count": front_valid_pts,
            "reason": f"Forward cone clear ({front_valid_pts} pts, min={min_dist_m:.3f}m).",
        }

    def check_front_obstacle(self, scan_data, threshold_m=None, corridor_half_width_m=0.32):
        """
        Backward-compatible tuple interface `(is_blocked, min_dist_m)` backed by
        fail-closed `assess_front_obstacle()`.
        When zero valid front points exist, returns `(True, 0.0)` instead of `(False, 9.99)`.
        """
        res = self.assess_front_obstacle(
            scan_data,
            threshold_m=threshold_m,
            corridor_half_width_m=corridor_half_width_m,
        )
        min_d = res["min_dist_m"] if res["min_dist_m"] is not None else 0.0
        return res["is_blocked"], min_d

    def get_avoidance_direction(self, scan_data, min_clearance_m=0.35, current_cmd=None):
        """
        Determines whether steering left or right provides safe verified clearance.
        Safety requirements:
        1. Sector data must be known (has active points; missing sector != free space).
        2. Verified clearance must be >= min_clearance_m.
        3. Do not choose a direction solely based on larger numerical clearance if unsafe.
        4. If neither direction is safe or data is uncertain, returns ("STOP", 0.0).
        5. Supports hysteresis (current_cmd) to prevent chattering/oscillation between left and right.
        Returns: ('TURN_LEFT', 'TURN_RIGHT', or 'STOP', clearance_m)
        """
        sectors = self.get_sector_clearances(scan_data)
        left_clear = sectors.get("left", 0.0)
        right_clear = sectors.get("right", 0.0)
        left_known = sectors.get("left_known", False)
        right_known = sectors.get("right_known", False)

        left_safe = left_known and (left_clear >= min_clearance_m)
        right_safe = right_known and (right_clear >= min_clearance_m)

        if left_safe and right_safe:
            # Hysteresis: stick with active turn if it remains safe to prevent oscillation
            if current_cmd == "TURN_LEFT":
                return "TURN_LEFT", left_clear
            elif current_cmd == "TURN_RIGHT":
                return "TURN_RIGHT", right_clear

            # Otherwise prefer the side with greater verified clearance
            if left_clear >= right_clear:
                return "TURN_LEFT", left_clear
            else:
                return "TURN_RIGHT", right_clear
        elif left_safe:
            return "TURN_LEFT", left_clear
        elif right_safe:
            return "TURN_RIGHT", right_clear
        else:
            return "STOP", 0.0

    def get_sector_clearances(self, scan_data):
        """
        Returns minimum distance in Front, Left, Right, and Rear sectors (in meters).
        Tracks point counts and data presence so missing sector data is treated
        as UNKNOWN rather than verified free space.
        """
        front_min = float('inf')
        left_min = float('inf')
        right_min = float('inf')
        rear_min = float('inf')
        front_pts = 0
        left_pts = 0
        right_pts = 0
        rear_pts = 0

        if scan_data:
            for point in scan_data:
                quality, raw_angle, dist_mm = point
                if dist_mm <= 60.0 or dist_mm > 8000.0:
                    continue

                angle = (raw_angle + self.lidar_angle_offset) % 360.0

                if angle >= 335.0 or angle <= 25.0:
                    front_pts += 1
                    if dist_mm < front_min: front_min = dist_mm
                elif 25.0 < angle <= 110.0:
                    left_pts += 1
                    if dist_mm < left_min: left_min = dist_mm
                elif 250.0 <= angle < 335.0:
                    right_pts += 1
                    if dist_mm < right_min: right_min = dist_mm
                elif 145.0 <= angle <= 215.0:
                    rear_pts += 1
                    if dist_mm < rear_min: rear_min = dist_mm

        return {
            "front": front_min / 1000.0 if front_min != float('inf') else 9.99,
            "left": left_min / 1000.0 if left_min != float('inf') else 9.99,
            "right": right_min / 1000.0 if right_min != float('inf') else 9.99,
            "rear": rear_min / 1000.0 if rear_min != float('inf') else 9.99,
            "front_pts": front_pts,
            "left_pts": left_pts,
            "right_pts": right_pts,
            "rear_pts": rear_pts,
            "front_known": front_pts > 0,
            "left_known": left_pts > 0,
            "right_known": right_pts > 0,
            "rear_known": rear_pts > 0,
        }

    def stop(self):
        """
        Exception-safe, nested try/finally RPLiDAR shutdown:
        1. Attempt `lidar.stop()`.
        2. Clear Linux `termios.HUPCL` so `disconnect()` does not drop DTR=False
           (RPLiDAR A1 motor-start polarity).
        3. Attempt `lidar.stop_motor()`, with explicit A1 `serial.setDTR(True)`
           fallback if `stop_motor()` raises.
        4. Attempt `lidar.disconnect()` regardless of earlier failures.

        Records software-level cleanup evidence in `self.last_cleanup_status` and
        never claims a confirmed safe motor stop if both `stop_motor()` and the A1
        DTR fallback fail.
        """
        self.is_running = False
        cleanup = {
            "scan_stop_attempted": False,
            "scan_stop_ok": False,
            "hupcl_cleared": False,
            "motor_stop_attempted": False,
            "motor_stop_ok": False,
            "a1_dtr_fallback_attempted": False,
            "a1_dtr_fallback_ok": False,
            "motor_stop_command_completed": False,
            "motor_stop_unconfirmed": False,
            "motor_stop_state": "not_applicable",
            "disconnect_attempted": False,
            "disconnect_ok": False,
            "errors": [],
        }

        if self.scan_thread is not None and self.scan_thread.is_alive():
            try:
                self.scan_thread.join(timeout=1.0)
            except Exception:
                pass

        lidar = self.lidar
        if lidar is None:
            self.last_cleanup_status = cleanup
            return cleanup

        try:
            try:
                cleanup["scan_stop_attempted"] = True
                lidar.stop()
                cleanup["scan_stop_ok"] = True
            except Exception as exc:
                cleanup["errors"].append({
                    "step": "stop",
                    "error_type": type(exc).__name__,
                    "message": str(exc),
                })
            finally:
                serial_obj = getattr(lidar, "_serial", None)
                cleanup["hupcl_cleared"] = _disable_serial_hupcl(serial_obj)
                try:
                    cleanup["motor_stop_attempted"] = True
                    lidar.stop_motor()
                    cleanup["motor_stop_ok"] = True
                except Exception as exc:
                    cleanup["errors"].append({
                        "step": "stop_motor",
                        "error_type": type(exc).__name__,
                        "message": str(exc),
                    })
                    if serial_obj is not None and hasattr(serial_obj, "setDTR"):
                        cleanup["a1_dtr_fallback_attempted"] = True
                        try:
                            serial_obj.setDTR(True)
                            cleanup["a1_dtr_fallback_ok"] = True
                        except Exception as dtr_exc:
                            cleanup["errors"].append({
                                "step": "a1_dtr_fallback",
                                "error_type": type(dtr_exc).__name__,
                                "message": str(dtr_exc),
                            })
                    else:
                        cleanup["errors"].append({
                            "step": "a1_dtr_fallback",
                            "error_type": "Unavailable",
                            "message": "No serial handle with setDTR() available for A1 fallback.",
                        })
        finally:
            cleanup["disconnect_attempted"] = True
            try:
                lidar.disconnect()
                cleanup["disconnect_ok"] = True
            except Exception as exc:
                cleanup["errors"].append({
                    "step": "disconnect",
                    "error_type": type(exc).__name__,
                    "message": str(exc),
                })

        if cleanup["motor_stop_ok"]:
            cleanup["motor_stop_command_completed"] = True
            cleanup["motor_stop_state"] = "stop_command_completed"
        elif cleanup["a1_dtr_fallback_ok"]:
            cleanup["motor_stop_command_completed"] = True
            cleanup["motor_stop_state"] = "a1_dtr_fallback_completed"
        else:
            cleanup["motor_stop_command_completed"] = False
            cleanup["motor_stop_unconfirmed"] = True
            cleanup["motor_stop_state"] = "unconfirmed"

        self.last_cleanup_status = cleanup
        if cleanup["motor_stop_unconfirmed"]:
            print(f"⚠️ [RPLiDAR] Motor stop UNCONFIRMED! Cleanup errors: {cleanup['errors']}")
        elif cleanup["errors"]:
            print(f"⚠️ [RPLiDAR] Stopped with cleanup warnings: {cleanup['errors']}")
        else:
            print("🛑 RPLiDAR stop & disconnect commands completed.")
        return cleanup