#!/usr/bin/env python3
"""
CartMate Phase 2.6.B — Standalone Stationary Raw LiDAR Diagnostic Utility
=========================================================================

Strictly observational diagnostic tool for a FUTURE, SEPARATELY AUTHORIZED
stationary hardware capture session on the CartMate RPLiDAR A1.

Safety & Scope Guarantees:
--------------------------
1. Zero motor control, zero Arduino serial access, zero navigation execution,
   zero movement authorization, zero automatic firmware or config changes.
2. Requires explicit CLI opt-in (`--confirm-stationary-capture`) before opening
   any serial device; without it, exits cleanly without touching hardware.
3. Supported scan mode: `normal` (`0x20`) ONLY. Legacy `express` (`0x82`) mode
   is disabled/unsupported until driver compatibility is established.
4. Uses `RPLidar.iter_measures()` instead of `iter_scans()` so zero-distance
   (`distance == 0`) no-return measurements are counted rather than silently
   discarded.
5. Synchronizes strictly on observed `new_scan=True` boundaries: all samples
   arriving before the first `new_scan=True` are discarded and counted as
   `pre_sync_discarded_measurements`.
6. Nested `try/finally` LiDAR cleanup (`stop()`, `stop_motor()`, A1 `setDTR(True)`
   fallback on `stop_motor()` failure, and guaranteed `disconnect()` attempt)
   recording cleanup errors while preserving the original capture exception.

Known Installed Driver Limitations (`rplidar.py`, NOT modified here):
---------------------------------------------------------------------
- Blocking reads without timeout: `rplidar.py:_read_response()` loops on
  `while self._serial.inWaiting() < dsize: time.sleep(0.001)` with NO timeout.
  Accordingly, `--max-duration-s` is checked on every yielded measurement
  iteration, but CANNOT enforce a hard wall-clock timeout while the driver is
  blocked waiting for bytes on a stalled or disconnected serial stream.
- Silent buffer-overflow reset: `rplidar.py:iter_measures()` calls
  `self.stop(); self.start()` when `inWaiting() > max_buf_meas` without
  signaling the caller, which can split an in-progress revolution mid-sweep.
  Complete-revolution validation below is designed to reject resulting
  truncated/incomplete revolutions.
- A1 motor stop ordering: `rplidar.py:stop_motor()` sends A2-only `_set_pwm(0)`
  before A1 `setDTR(True)`. If `_set_pwm(0)` raises, `setDTR(True)` is skipped;
  this utility therefore attempts `lidar._serial.setDTR(True)` as an explicit
  fallback whenever `stop_motor()` raises.
- Legacy Express mode (`0x82`) unsupported: `rplidar.py:_process_express_scan()`
  ignores the hardware `ExpressPacket.new_scan` bit, shifts interpolated angles
  by 1/32 of a cabin step (`trame` vs `trame - 1`), returns `quality=None`, and
  assumes legacy 84-byte express packets. Express capture is disabled here.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

SUPPORTED_SCAN_MODES: Tuple[str, ...] = ("normal",)
HISTOGRAM_BIN_DEG: float = 5.0
HISTOGRAM_BIN_COUNT: int = 72  # 72 x 5 deg = 360 deg
DUPLICATE_ANGLE_EPS_DEG: float = 1e-4

# Explicit complete-revolution validation thresholds.
# These are diagnostic completeness filters only — they do NOT claim or
# guarantee physical RPLiDAR A1 hardware RPM, range, or angular resolution.
#
# Reasoning:
# - MIN_COMPLETE_REV_MEASUREMENTS (120): Normal-mode A1M8 samples at ~2 kHz
#   (~200-400 raw slots/rev across typical ~5-10 Hz spin). Requiring >= 120 raw
#   measurements (and >= 120 valid-angle slots) rejects severely truncated
#   fragments without locking to a narrow RPM assumption.
# - MIN_COMPLETE_REV_ANGULAR_SPAN_DEG (300.0) &
#   MAX_COMPLETE_REV_CIRCULAR_GAP_DEG (60.0): Evaluated on all valid-angle slots
#   (both positive-distance and distance==0 no-return slots) using circular span
#   `360.0 - max_circular_gap_deg`. This distinguishes genuine 360-degree sweeps
#   (including open-space no-return sectors) from mid-sweep partial/truncated
#   revolutions (e.g., spin-up or buffer-overflow splits) that miss a large arc.
# - MIN_COMPLETE_REV_DURATION_S (0.05) & MAX_COMPLETE_REV_DURATION_S (0.50):
#   Corresponds to 2.0-20.0 Hz plausible single-revolution timing, wide enough
#   to avoid assuming a fixed RPM while rejecting zero-duration/buffered splits
#   (< 0.05 s), spin-up stalls, or merged multi-revolution frames (> 0.50 s).
# - STARTUP_REVOLUTION_WINDOW (2): Synchronized revolutions 1..2 that fail
#   completeness checks are explicitly tagged `startup_partial`.
MIN_COMPLETE_REV_MEASUREMENTS: int = 120
MIN_COMPLETE_REV_VALID_ANGLES: int = 120
MIN_COMPLETE_REV_POSITIVE_COUNT: int = 1
MIN_COMPLETE_REV_ANGULAR_SPAN_DEG: float = 300.0
MAX_COMPLETE_REV_CIRCULAR_GAP_DEG: float = 60.0
MIN_COMPLETE_REV_DURATION_S: float = 0.05
MAX_COMPLETE_REV_DURATION_S: float = 0.50
STARTUP_REVOLUTION_WINDOW: int = 2

DRIVER_LIMITATIONS: Tuple[str, ...] = (
    "rplidar.py:_read_response() blocks in a busy-wait loop without a timeout; "
    "--max-duration-s is checked on every yielded measurement iteration and "
    "cannot interrupt a blocked serial read inside the driver.",
    "rplidar.py:iter_measures() silently executes stop()/start() on input buffer "
    "overflow (> max_buf_meas) without notifying callers; truncated revolutions "
    "are rejected by complete-revolution validation rather than counted.",
    "rplidar.py:stop_motor() issues A2-only _set_pwm(0) before A1 setDTR(True); "
    "this utility runs an explicit _serial.setDTR(True) fallback if stop_motor() raises.",
    "Legacy Express mode (0x82) is disabled/unsupported because rplidar.py ignores "
    "the hardware ExpressPacket.new_scan flag, shifts interpolated angles, omits "
    "quality values, and assumes legacy 84-byte packets.",
)


def _percentile(sorted_values: Sequence[float], pct: float) -> Optional[float]:
    """Computes linear-interpolated percentile over a non-empty sorted sequence."""
    if not sorted_values:
        return None
    if len(sorted_values) == 1:
        return float(sorted_values[0])
    rank = (pct / 100.0) * (len(sorted_values) - 1)
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return float(sorted_values[lo])
    frac = rank - lo
    return float(sorted_values[lo] + frac * (sorted_values[hi] - sorted_values[lo]))


def _make_population_counts(
    population: str,
    total_raw: int,
    positive: int,
    zero: int,
    invalid: int,
    extra: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Formats reconciled measurement totals for an explicitly named population."""
    result: Dict[str, Any] = {
        "population": population,
        "total_raw_measurements": total_raw,
        "positive_distance_measurements": positive,
        "zero_distance_no_return_measurements": zero,
        "invalid_measurements": invalid,
        "positive_fraction": round(positive / total_raw, 4) if total_raw > 0 else 0.0,
        "zero_distance_fraction": round(zero / total_raw, 4) if total_raw > 0 else 0.0,
        "invalid_fraction": round(invalid / total_raw, 4) if total_raw > 0 else 0.0,
    }
    if extra:
        result.update(extra)
    return result


def classify_raw_measurement(
    quality: Any,
    angle: Any,
    distance: Any,
) -> Tuple[str, Optional[int], Optional[float], Optional[float]]:
    """
    Classifies a single raw `iter_measures()` tuple without discarding
    zero-distance returns.

    Categories:
    - `POSITIVE`: finite angle >= 0 and finite distance > 0.
    - `NO_RETURN_ZERO`: finite angle >= 0 and distance == 0 (optical no-return).
    - `INVALID`: non-finite, boolean, non-numeric, or negative angle/distance/quality.
    """
    if isinstance(angle, bool) or isinstance(distance, bool) or isinstance(quality, bool):
        return "INVALID", None, None, None

    try:
        a = float(angle)
        d = float(distance)
    except (TypeError, ValueError):
        return "INVALID", None, None, None

    q: Optional[int] = None
    if quality is not None:
        try:
            qf = float(quality)
            if not math.isfinite(qf) or qf < 0.0:
                return "INVALID", None, None, None
            q = int(qf)
        except (TypeError, ValueError):
            return "INVALID", None, None, None

    if not (math.isfinite(a) and math.isfinite(d)):
        return "INVALID", q, None, None
    if a < 0.0 or d < 0.0:
        return "INVALID", q, None, None

    norm_a = a % 360.0
    if d == 0.0:
        return "NO_RETURN_ZERO", q, norm_a, 0.0
    return "POSITIVE", q, norm_a, d


def compute_circular_gaps(
    angles_deg: Sequence[float],
) -> Tuple[List[float], Optional[Tuple[float, float]], int]:
    """
    Computes circular angular gaps across angles in [0, 360), exact
    `(start_deg, end_deg)` endpoints of the largest gap, and duplicate-angle
    count (angles within `DUPLICATE_ANGLE_EPS_DEG`).
    """
    if not angles_deg:
        return [], None, 0

    sorted_a = sorted(a % 360.0 for a in angles_deg)
    dedup: List[float] = [sorted_a[0]]
    duplicates = 0
    for a in sorted_a[1:]:
        if abs(a - dedup[-1]) <= DUPLICATE_ANGLE_EPS_DEG:
            duplicates += 1
        else:
            dedup.append(a)

    if len(dedup) >= 2 and ((360.0 - dedup[-1]) + dedup[0]) <= DUPLICATE_ANGLE_EPS_DEG:
        duplicates += 1
        dedup.pop()

    if len(dedup) < 2:
        return [360.0], None, duplicates

    gaps: List[float] = []
    best_gap = -1.0
    best_pair: Optional[Tuple[float, float]] = None

    for i in range(len(dedup) - 1):
        g = dedup[i + 1] - dedup[i]
        gaps.append(g)
        if g > best_gap:
            best_gap = g
            best_pair = (round(dedup[i], 3), round(dedup[i + 1], 3))

    wrap_gap = (360.0 - dedup[-1]) + dedup[0]
    gaps.append(wrap_gap)
    if wrap_gap > best_gap:
        best_pair = (round(dedup[-1], 3), round(dedup[0], 3))

    return gaps, best_pair, duplicates


def summarize_revolution(
    rev_index: int,
    t_start: float,
    t_end: float,
    records: Sequence[Tuple[str, Optional[int], Optional[float], Optional[float]]],
    *,
    started_at_sync: bool = True,
    ended_at_sync: bool = True,
    interrupted: bool = False,
) -> Dict[str, Any]:
    """
    Computes per-revolution diagnostic metrics and applies multi-criteria
    completeness validation to every revolution.
    """
    pos_angles: List[float] = []
    all_valid_angles: List[float] = []
    pos_dists: List[float] = []
    qualities: List[int] = []
    n_pos = 0
    n_zero = 0
    n_inv = 0

    for cat, q, a, d in records:
        if cat == "POSITIVE":
            n_pos += 1
            if a is not None:
                pos_angles.append(a)
                all_valid_angles.append(a)
            if d is not None:
                pos_dists.append(d)
            if q is not None:
                qualities.append(q)
        elif cat == "NO_RETURN_ZERO":
            n_zero += 1
            if a is not None:
                all_valid_angles.append(a)
        else:
            n_inv += 1

    total = len(records)
    pos_gaps, pos_max_gap_pair, dup_count = compute_circular_gaps(pos_angles)
    sorted_pos_gaps = sorted(pos_gaps)
    pos_max_gap = float(sorted_pos_gaps[-1]) if sorted_pos_gaps else 360.0
    pos_mean_gap = float(sum(sorted_pos_gaps) / len(sorted_pos_gaps)) if sorted_pos_gaps else 360.0
    pos_median_gap = _percentile(sorted_pos_gaps, 50.0)
    pos_p90_gap = _percentile(sorted_pos_gaps, 90.0)
    pos_p95_gap = _percentile(sorted_pos_gaps, 95.0)

    all_gaps, all_max_gap_pair, _ = compute_circular_gaps(all_valid_angles)
    all_max_gap = float(max(all_gaps)) if all_gaps else 360.0
    # On the [0, 360) circle, angular coverage (span) is the complement of the
    # largest circular gap (including the wrap-around gap across 359 -> 0 deg).
    angular_span_deg = max(0.0, 360.0 - all_max_gap) if len(all_valid_angles) >= 2 else 0.0

    duration_s = max(0.0, t_end - t_start)

    rejection_reasons: List[str] = []
    if not started_at_sync:
        rejection_reasons.append("missing_opening_sync_boundary")
    if not ended_at_sync:
        rejection_reasons.append("missing_closing_sync_boundary")
    if interrupted:
        rejection_reasons.append("capture_interrupted")
    if total < MIN_COMPLETE_REV_MEASUREMENTS:
        rejection_reasons.append("below_min_measurement_count")
    if len(all_valid_angles) < MIN_COMPLETE_REV_VALID_ANGLES:
        rejection_reasons.append("below_min_valid_angle_count")
    if n_pos < MIN_COMPLETE_REV_POSITIVE_COUNT:
        rejection_reasons.append("no_positive_returns")
    if angular_span_deg < MIN_COMPLETE_REV_ANGULAR_SPAN_DEG:
        rejection_reasons.append("insufficient_angular_span")
    if all_max_gap > MAX_COMPLETE_REV_CIRCULAR_GAP_DEG:
        rejection_reasons.append("excessive_angular_gap")
    if duration_s < MIN_COMPLETE_REV_DURATION_S:
        rejection_reasons.append("duration_too_short")
    elif duration_s > MAX_COMPLETE_REV_DURATION_S:
        rejection_reasons.append("duration_too_long")

    is_complete = len(rejection_reasons) == 0

    if is_complete:
        classification = "complete"
    elif interrupted:
        classification = "interrupted_incomplete"
    elif not ended_at_sync:
        classification = "trailing_incomplete"
    elif rev_index <= STARTUP_REVOLUTION_WINDOW:
        classification = "startup_partial"
    else:
        classification = "incomplete"

    is_startup_partial = classification == "startup_partial"

    return {
        "revolution_index": rev_index,
        "started_at_sync": bool(started_at_sync),
        "ended_at_sync": bool(ended_at_sync),
        "timestamp_start_monotonic": round(t_start, 4),
        "timestamp_end_monotonic": round(t_end, 4),
        "duration_s": round(duration_s, 4),
        "instant_hz": round(1.0 / duration_s, 2) if duration_s > 0.0 else None,
        "total_measurements": total,
        "valid_angle_count": len(all_valid_angles),
        "positive_distance_count": n_pos,
        "zero_distance_count": n_zero,
        "invalid_count": n_inv,
        "positive_ratio": round(n_pos / total, 4) if total > 0 else 0.0,
        "duplicate_angle_count": dup_count,
        "angular_span_deg": round(angular_span_deg, 3),
        "all_valid_max_angular_gap_deg": round(all_max_gap, 3),
        "all_valid_max_gap_endpoints_deg": list(all_max_gap_pair) if all_max_gap_pair is not None else None,
        "max_angular_gap_deg": round(pos_max_gap, 3),
        "max_gap_endpoints_deg": list(pos_max_gap_pair) if pos_max_gap_pair is not None else None,
        "mean_angular_gap_deg": round(pos_mean_gap, 3),
        "median_angular_gap_deg": round(pos_median_gap, 3) if pos_median_gap is not None else None,
        "p90_angular_gap_deg": round(pos_p90_gap, 3) if pos_p90_gap is not None else None,
        "p95_angular_gap_deg": round(pos_p95_gap, 3) if pos_p95_gap is not None else None,
        "min_distance_mm": round(min(pos_dists), 2) if pos_dists else None,
        "max_distance_mm": round(max(pos_dists), 2) if pos_dists else None,
        "quality_supported": len(qualities) > 0,
        "quality_min": min(qualities) if qualities else None,
        "quality_max": max(qualities) if qualities else None,
        "quality_mean": round(sum(qualities) / len(qualities), 2) if qualities else None,
        "classification": classification,
        "is_startup_partial": is_startup_partial,
        "is_complete_revolution": is_complete,
        "rejection_reasons": rejection_reasons,
    }


def _disable_serial_hupcl(serial_obj: Any) -> bool:
    """
    Clears Linux `termios.HUPCL` on a real serial file descriptor when supported
    so `close()` / `disconnect()` does not drop DTR to False (which on RPLiDAR A1
    CP210x adapters would re-energize the motor after `stop_motor()`).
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


def _cleanup_lidar(lidar: Any) -> Dict[str, Any]:
    """
    Executes bounded, nested `try/finally` LiDAR cleanup.

    Sequence:
    1. Attempt `lidar.stop()`.
    2. In inner `finally`, attempt `lidar.stop_motor()`.
       If `stop_motor()` raises (e.g., A2 `_set_pwm(0)` fails inside `rplidar.py`
       before A1 `setDTR(True)` runs), explicitly attempt `lidar._serial.setDTR(True)`.
    3. In outer `finally`, attempt `lidar.disconnect()` regardless of earlier errors.

    Records every cleanup error in `errors` without raising over the caller's
    original capture exception. Distinguishes command completion from physical
    confirmation and explicitly reports `motor_stop_unconfirmed=True` /
    `motor_stop_state="unconfirmed"` whenever both `stop_motor()` and the A1
    DTR fallback fail (or DTR is unavailable).
    """
    cleanup: Dict[str, Any] = {
        "cleanup_attempts": 0,
        "scan_stop_attempted": False,
        "scan_stop_ok": False,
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
    if lidar is None:
        return cleanup

    cleanup["cleanup_attempts"] = 1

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
            _disable_serial_hupcl(getattr(lidar, "_serial", None))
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
                serial_obj = getattr(lidar, "_serial", None)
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
                        "message": "No serial handle with setDTR() available for A1 motor-stop fallback.",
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
        cleanup["motor_stop_unconfirmed"] = False
        cleanup["motor_stop_state"] = "stop_command_completed"
    elif cleanup["a1_dtr_fallback_ok"]:
        cleanup["motor_stop_command_completed"] = True
        cleanup["motor_stop_unconfirmed"] = False
        cleanup["motor_stop_state"] = "dtr_fallback_command_completed"
    else:
        cleanup["motor_stop_command_completed"] = False
        cleanup["motor_stop_unconfirmed"] = True
        cleanup["motor_stop_state"] = "unconfirmed"

    return cleanup


class _SingleUseLidarCleanup:
    """Ensures LiDAR cleanup is attempted at most once per capture lifecycle."""

    def __init__(self) -> None:
        self._executed: bool = False
        self.status: Dict[str, Any] = _cleanup_lidar(None)

    def run_once(self, lidar: Any) -> Dict[str, Any]:
        if not self._executed:
            self._executed = True
            self.status = _cleanup_lidar(lidar)
        return self.status


def build_diagnostic_report(
    *,
    mode: str,
    port: str,
    target_complete_revolutions: int,
    revolution_summaries: Sequence[Dict[str, Any]],
    complete_histogram_positive: Sequence[int],
    complete_histogram_zero: Sequence[int],
    complete_positive_gaps: Sequence[float],
    complete_qualities: Sequence[int],
    all_observed_counts: Tuple[int, int, int, int],
    pre_sync_counts: Tuple[int, int, int, int],
    complete_counts: Tuple[int, int, int, int],
    incomplete_counts: Tuple[int, int, int, int],
    capture_duration_s: float,
    stop_reason: str = "completed",
    capture_exception: Optional[Dict[str, str]] = None,
    cleanup_status: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """
    Builds the structured JSON diagnostic report with strictly separated
    measurement populations:
    - all_observed_measurements
    - pre_sync_measurements (discarded before first new_scan=True)
    - complete_revolutions_measurements
    - incomplete_revolutions_measurements

    Histogram, quality distribution, frequency, point variation, and angular
    gap summaries are computed strictly over complete revolutions only and
    explicitly labeled with `"population": "complete_revolutions_only"`.
    """
    complete_revs = [r for r in revolution_summaries if r["is_complete_revolution"]]
    incomplete_revs = [r for r in revolution_summaries if not r["is_complete_revolution"]]
    startup_partials = [r for r in incomplete_revs if r["classification"] == "startup_partial"]

    incomplete_breakdown: Dict[str, int] = {
        "startup_partial": 0,
        "incomplete": 0,
        "trailing_incomplete": 0,
        "interrupted_incomplete": 0,
    }
    for r in incomplete_revs:
        cls_name = r.get("classification", "incomplete")
        incomplete_breakdown[cls_name] = incomplete_breakdown.get(cls_name, 0) + 1

    sorted_gaps = sorted(complete_positive_gaps)
    pos_counts = [r["positive_distance_count"] for r in complete_revs]
    tot_counts = [r["total_measurements"] for r in complete_revs]
    freqs = [r["instant_hz"] for r in complete_revs if r["instant_hz"] is not None]

    bins_report = []
    for b in range(HISTOGRAM_BIN_COUNT):
        lo = b * HISTOGRAM_BIN_DEG
        hi = lo + HISTOGRAM_BIN_DEG
        pos_c = int(complete_histogram_positive[b])
        zero_c = int(complete_histogram_zero[b])
        bins_report.append({
            "bin_start_deg": lo,
            "bin_end_deg": hi,
            "positive_count": pos_c,
            "zero_distance_count": zero_c,
            "total_in_bin": pos_c + zero_c,
        })

    quality_dist: Optional[Dict[str, Any]] = None
    if complete_qualities:
        q_sorted = sorted(complete_qualities)
        quality_dist = {
            "population": "complete_revolutions_only",
            "count": len(q_sorted),
            "min": int(q_sorted[0]),
            "max": int(q_sorted[-1]),
            "mean": round(sum(q_sorted) / len(q_sorted), 2),
            "median": round(_percentile(q_sorted, 50.0) or 0.0, 2),
            "below_10_count": sum(1 for q in q_sorted if q < 10),
            "ge_10_count": sum(1 for q in q_sorted if q >= 10),
        }

    all_tot, all_pos, all_zero, all_inv = all_observed_counts
    pre_tot, pre_pos, pre_zero, pre_inv = pre_sync_counts
    cmp_tot, cmp_pos, cmp_zero, cmp_inv = complete_counts
    inc_tot, inc_pos, inc_zero, inc_inv = incomplete_counts

    return {
        "tool": "CartMate Phase 2.6.B Stationary Raw LiDAR Diagnostic",
        "observational_only": True,
        "authorizes_movement": False,
        "port": port,
        "scan_mode": mode,
        "supported_scan_modes": list(SUPPORTED_SCAN_MODES),
        "express_mode_supported": False,
        "capture_duration_s": round(capture_duration_s, 4),
        "stop_reason": stop_reason,
        "capture_exception": capture_exception,
        "cleanup_status": cleanup_status,
        "driver_limitations": list(DRIVER_LIMITATIONS),
        "completeness_criteria": {
            "require_opening_and_closing_sync": True,
            "min_measurements": MIN_COMPLETE_REV_MEASUREMENTS,
            "min_valid_angles": MIN_COMPLETE_REV_VALID_ANGLES,
            "min_positive_returns": MIN_COMPLETE_REV_POSITIVE_COUNT,
            "min_angular_span_deg": MIN_COMPLETE_REV_ANGULAR_SPAN_DEG,
            "max_all_valid_circular_gap_deg": MAX_COMPLETE_REV_CIRCULAR_GAP_DEG,
            "min_duration_s": MIN_COMPLETE_REV_DURATION_S,
            "max_duration_s": MAX_COMPLETE_REV_DURATION_S,
            "startup_revolution_window": STARTUP_REVOLUTION_WINDOW,
            "notes": (
                "Diagnostic completeness filters only; thresholds reject unsynchronized, "
                "truncated, stalled, or trailing fragments without asserting physical RPM "
                "or sensor performance guarantees."
            ),
        },
        "target_complete_revolutions": target_complete_revolutions,
        "pre_sync_discarded_measurements": pre_tot,
        "captured_total_revolutions": len(revolution_summaries),
        "captured_complete_revolutions": len(complete_revs),
        "captured_incomplete_revolutions": len(incomplete_revs),
        "captured_100_complete_revolutions": len(complete_revs) >= 100,
        "target_complete_revolutions_met": len(complete_revs) >= target_complete_revolutions,
        "startup_partial_revolutions": [r["revolution_index"] for r in startup_partials],
        "incomplete_revolution_breakdown": incomplete_breakdown,
        "measurement_populations": {
            "all_observed_measurements": _make_population_counts(
                "all_observed_measurements", all_tot, all_pos, all_zero, all_inv
            ),
            "pre_sync_measurements": _make_population_counts(
                "pre_sync_discarded_before_first_new_scan", pre_tot, pre_pos, pre_zero, pre_inv
            ),
            "complete_revolutions_measurements": _make_population_counts(
                "complete_revolutions_only",
                cmp_tot,
                cmp_pos,
                cmp_zero,
                cmp_inv,
                extra={"revolution_count": len(complete_revs)},
            ),
            "incomplete_revolutions_measurements": _make_population_counts(
                "incomplete_revolutions_only",
                inc_tot,
                inc_pos,
                inc_zero,
                inc_inv,
                extra={
                    "revolution_count": len(incomplete_revs),
                    "breakdown_by_classification": incomplete_breakdown,
                },
            ),
        },
        "scan_frequency_hz": {
            "population": "complete_revolutions_only",
            "mean": round(statistics.mean(freqs), 2) if freqs else None,
            "median": round(statistics.median(freqs), 2) if freqs else None,
            "min": round(min(freqs), 2) if freqs else None,
            "max": round(max(freqs), 2) if freqs else None,
        },
        "complete_revolution_point_variation": {
            "population": "complete_revolutions_only",
            "total_min": min(tot_counts) if tot_counts else None,
            "total_max": max(tot_counts) if tot_counts else None,
            "total_mean": round(statistics.mean(tot_counts), 2) if tot_counts else None,
            "total_stdev": round(statistics.stdev(tot_counts), 2) if len(tot_counts) >= 2 else None,
            "positive_min": min(pos_counts) if pos_counts else None,
            "positive_max": max(pos_counts) if pos_counts else None,
            "positive_mean": round(statistics.mean(pos_counts), 2) if pos_counts else None,
            "positive_stdev": round(statistics.stdev(pos_counts), 2) if len(pos_counts) >= 2 else None,
            "total_duplicate_angles": sum(r["duplicate_angle_count"] for r in complete_revs),
        },
        "angular_gap_summary_deg": {
            "population": "complete_revolutions_only",
            "max": round(sorted_gaps[-1], 3) if sorted_gaps else None,
            "mean": round(sum(sorted_gaps) / len(sorted_gaps), 3) if sorted_gaps else None,
            "median": round(_percentile(sorted_gaps, 50.0) or 0.0, 3) if sorted_gaps else None,
            "p90": round(_percentile(sorted_gaps, 90.0) or 0.0, 3) if sorted_gaps else None,
            "p95": round(_percentile(sorted_gaps, 95.0) or 0.0, 3) if sorted_gaps else None,
        },
        "quality_distribution": quality_dist,
        "angular_histogram_5deg_population": "complete_revolutions_only",
        "angular_histogram_5deg": bins_report,
        "revolutions": list(revolution_summaries),
    }


def format_human_summary(report: Dict[str, Any]) -> str:
    """Formats a concise human-readable diagnostic summary."""
    pops = report["measurement_populations"]
    all_m = pops["all_observed_measurements"]
    cmp_m = pops["complete_revolutions_measurements"]
    inc_m = pops["incomplete_revolutions_measurements"]
    freq = report["scan_frequency_hz"]
    var = report["complete_revolution_point_variation"]
    gaps = report["angular_gap_summary_deg"]
    lines = [
        "=" * 76,
        f"CartMate Raw LiDAR Diagnostic Summary (mode={report['scan_mode']}, port={report['port']})",
        "=" * 76,
        f"Duration                 : {report['capture_duration_s']:.2f} s (stop_reason={report['stop_reason']})",
        f"Pre-sync discarded       : {report['pre_sync_discarded_measurements']} measurements",
        f"Synchronized revolutions : {report['captured_total_revolutions']} "
        f"(complete={report['captured_complete_revolutions']}, "
        f"incomplete={report['captured_incomplete_revolutions']}, "
        f"startup_partial={report['startup_partial_revolutions']})",
        f">=100 complete revs met  : {report['captured_100_complete_revolutions']}",
        f"All observed measurements: {all_m['total_raw_measurements']} "
        f"(pos={all_m['positive_distance_measurements']}, "
        f"zero={all_m['zero_distance_no_return_measurements']}, "
        f"inv={all_m['invalid_measurements']})",
        f"Complete-rev measurements: {cmp_m['total_raw_measurements']} "
        f"(pos={cmp_m['positive_distance_measurements']} [{cmp_m['positive_fraction']*100:.1f}%], "
        f"zero={cmp_m['zero_distance_no_return_measurements']} [{cmp_m['zero_distance_fraction']*100:.1f}%], "
        f"inv={cmp_m['invalid_measurements']})",
        f"Incomplete-rev measures  : {inc_m['total_raw_measurements']} "
        f"(breakdown={report['incomplete_revolution_breakdown']})",
        f"Scan frequency (complete): mean={freq['mean']} Hz, median={freq['median']} Hz, "
        f"min={freq['min']} Hz, max={freq['max']} Hz",
        f"Complete rev total pts   : min={var['total_min']}, max={var['total_max']}, "
        f"mean={var['total_mean']}, stdev={var['total_stdev']}",
        f"Complete rev positive    : min={var['positive_min']}, max={var['positive_max']}, "
        f"mean={var['positive_mean']}, stdev={var['positive_stdev']}, "
        f"dup_angles={var['total_duplicate_angles']}",
        f"Positive gaps (complete) : max={gaps['max']} deg, mean={gaps['mean']} deg, "
        f"median={gaps['median']} deg, p90={gaps['p90']} deg, p95={gaps['p95']} deg",
        f"Quality dist (complete)  : {report['quality_distribution'] or 'Unavailable'}",
    ]
    if report.get("capture_exception"):
        exc = report["capture_exception"]
        lines.append(f"Capture exception        : {exc['type']}: {exc['message']}")
    cleanup = report.get("cleanup_status") or {}
    if cleanup.get("motor_stop_unconfirmed"):
        lines.append(
            "WARNING                  : Motor-stop state is UNCONFIRMED "
            "(both stop_motor() and A1 DTR fallback failed)!"
        )
    if cleanup.get("errors"):
        lines.append(f"Cleanup errors           : {cleanup['errors']}")
    lines.extend([
        "-" * 76,
        f"5-Degree Angular Histogram ({report['angular_histogram_5deg_population']}):",
    ])
    zero_bins = [
        f"[{b['bin_start_deg']:.0f}-{b['bin_end_deg']:.0f} deg: pos=0, zero={b['zero_distance_count']}]"
        for b in report["angular_histogram_5deg"]
        if b["positive_count"] == 0
    ]
    lines.append(f"  Empty positive bins ({len(zero_bins)}/72): " + (", ".join(zero_bins) if zero_bins else "None"))
    lines.append("=" * 76)
    return "\n".join(lines)


def _accumulate_population(
    counts: List[int],
    cat: str,
) -> None:
    """Increments `[total, pos, zero, inv]` in place."""
    counts[0] += 1
    if cat == "POSITIVE":
        counts[1] += 1
    elif cat == "NO_RETURN_ZERO":
        counts[2] += 1
    else:
        counts[3] += 1


def _finalize_revolution(
    *,
    rev_index: int,
    t_start: float,
    t_end: float,
    records: Sequence[Tuple[str, Optional[int], Optional[float], Optional[float]]],
    started_at_sync: bool,
    ended_at_sync: bool,
    interrupted: bool,
    rev_summaries: List[Dict[str, Any]],
    complete_counts: List[int],
    incomplete_counts: List[int],
    complete_hist_pos: List[int],
    complete_hist_zero: List[int],
    complete_positive_gaps: List[float],
    complete_qualities: List[int],
) -> Dict[str, Any]:
    """Finalizes a revolution and updates only its matching population statistics."""
    summary = summarize_revolution(
        rev_index,
        t_start,
        t_end,
        records,
        started_at_sync=started_at_sync,
        ended_at_sync=ended_at_sync,
        interrupted=interrupted,
    )
    rev_summaries.append(summary)

    if summary["is_complete_revolution"]:
        pos_angles: List[float] = []
        for cat, q, a, _ in records:
            _accumulate_population(complete_counts, cat)
            if cat == "POSITIVE":
                if a is not None:
                    pos_angles.append(a)
                    bin_idx = min(HISTOGRAM_BIN_COUNT - 1, int(a // HISTOGRAM_BIN_DEG))
                    complete_hist_pos[bin_idx] += 1
                if q is not None:
                    complete_qualities.append(q)
            elif cat == "NO_RETURN_ZERO":
                if a is not None:
                    bin_idx = min(HISTOGRAM_BIN_COUNT - 1, int(a // HISTOGRAM_BIN_DEG))
                    complete_hist_zero[bin_idx] += 1
        gaps, _, _ = compute_circular_gaps(pos_angles)
        complete_positive_gaps.extend(gaps)
    else:
        for cat, _, _, _ in records:
            _accumulate_population(incomplete_counts, cat)

    return summary


def run_stationary_capture(
    args: argparse.Namespace,
    *,
    lidar_factory: Optional[Callable[..., Any]] = None,
    clock: Callable[[], float] = time.monotonic,
) -> int:
    """
    Executes an explicitly authorized stationary raw LiDAR capture using
    `RPLidar.iter_measures()`. Never touches Arduino, motors, or navigation.

    Only `normal` mode (`0x20`) is supported. Raises `ValueError` for
    unsupported modes before opening any device or file.
    """
    if args.mode not in SUPPORTED_SCAN_MODES:
        raise ValueError(
            f"Unsupported scan mode {args.mode!r}. Only 'normal' (0x20) is supported; "
            "legacy 'express' (0x82) mode is disabled due to unverified rplidar.py compatibility."
        )

    if lidar_factory is None:
        from rplidar import RPLidar  # Deferred import so offline analysis needs no serial driver
        lidar_factory = RPLidar

    os.makedirs(os.path.dirname(os.path.abspath(args.report_json)), exist_ok=True)
    if args.raw_csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.raw_csv)), exist_ok=True)
    if args.rev_csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.rev_csv)), exist_ok=True)

    lidar = None
    raw_csv_file = None
    raw_writer = None

    complete_hist_pos = [0] * HISTOGRAM_BIN_COUNT
    complete_hist_zero = [0] * HISTOGRAM_BIN_COUNT
    complete_pos_gaps: List[float] = []
    complete_qualities: List[int] = []
    rev_summaries: List[Dict[str, Any]] = []

    all_counts = [0, 0, 0, 0]       # [total, pos, zero, inv]
    pre_sync_counts = [0, 0, 0, 0]  # [total, pos, zero, inv]
    complete_counts = [0, 0, 0, 0]  # [total, pos, zero, inv]
    incomplete_counts = [0, 0, 0, 0]

    complete_count = 0
    synced = False
    rev_index = 0
    rev_start_t: Optional[float] = None
    last_sample_t: Optional[float] = None
    current_rev: List[Tuple[str, Optional[int], Optional[float], Optional[float]]] = []

    stop_reason = "stream_ended"
    interrupted = False
    original_exc: Optional[BaseException] = None
    original_tb: Optional[Any] = None
    capture_exception_info: Optional[Dict[str, str]] = None
    cleanup_guard = _SingleUseLidarCleanup()
    cleanup_status: Dict[str, Any] = cleanup_guard.status

    t_capture_start = clock()

    try:
        if args.raw_csv:
            raw_csv_file = open(args.raw_csv, "w", newline="", encoding="utf-8")
            raw_writer = csv.writer(raw_csv_file)
            raw_writer.writerow([
                "phase",
                "revolution_index",
                "timestamp_monotonic",
                "new_scan",
                "quality",
                "angle_deg",
                "distance_mm",
                "category",
            ])

        lidar = lidar_factory(args.port, baudrate=args.baudrate, timeout=1)
        serial_obj = getattr(lidar, "_serial", None)
        if serial_obj is not None and hasattr(serial_obj, "flushInput"):
            serial_obj.flushInput()

        measures = lidar.iter_measures(
            scan_type=args.mode,
            max_buf_meas=args.max_buf_bytes,
        )

        for new_scan, quality, angle, distance in measures:
            now_t = clock()

            # Enforce max_duration_s on EVERY yielded measurement iteration
            # BEFORE accepting the incoming measurement.
            # Note: cannot interrupt a blocked rplidar.py _read_response() call.
            if args.max_duration_s > 0 and (now_t - t_capture_start) >= args.max_duration_s:
                stop_reason = "max_duration_reached"
                break

            is_new_scan = bool(new_scan)

            if not synced:
                if not is_new_scan:
                    cat, q, a, d = classify_raw_measurement(quality, angle, distance)
                    _accumulate_population(all_counts, cat)
                    _accumulate_population(pre_sync_counts, cat)
                    if raw_writer is not None:
                        raw_writer.writerow([
                            "pre_sync",
                            0,
                            f"{now_t:.6f}",
                            0,
                            "" if q is None else q,
                            "" if a is None else f"{a:.4f}",
                            "" if d is None else f"{d:.2f}",
                            cat,
                        ])
                    continue

                # First synchronization boundary observed: start revolution 1 timing here.
                synced = True
                rev_start_t = now_t
                current_rev = []
            elif is_new_scan:
                # Closing synchronization boundary for the active revolution.
                if current_rev and rev_start_t is not None:
                    rev_index += 1
                    summary = _finalize_revolution(
                        rev_index=rev_index,
                        t_start=rev_start_t,
                        t_end=now_t,
                        records=current_rev,
                        started_at_sync=True,
                        ended_at_sync=True,
                        interrupted=False,
                        rev_summaries=rev_summaries,
                        complete_counts=complete_counts,
                        incomplete_counts=incomplete_counts,
                        complete_hist_pos=complete_hist_pos,
                        complete_hist_zero=complete_hist_zero,
                        complete_positive_gaps=complete_pos_gaps,
                        complete_qualities=complete_qualities,
                    )
                    if summary["is_complete_revolution"]:
                        complete_count += 1
                current_rev = []
                rev_start_t = now_t

                if complete_count >= args.target_revolutions:
                    stop_reason = "target_revolutions_reached"
                    break

            cat, q, a, d = classify_raw_measurement(quality, angle, distance)
            _accumulate_population(all_counts, cat)
            current_rev.append((cat, q, a, d))
            last_sample_t = now_t

            if raw_writer is not None:
                raw_writer.writerow([
                    "synced",
                    rev_index + 1,
                    f"{now_t:.6f}",
                    int(is_new_scan),
                    "" if q is None else q,
                    "" if a is None else f"{a:.4f}",
                    "" if d is None else f"{d:.2f}",
                    cat,
                ])

    except KeyboardInterrupt:
        interrupted = True
        stop_reason = "keyboard_interrupt"
        print("\nInterrupted by operator; finalizing captured diagnostic data...")
    except Exception as exc:
        interrupted = True
        stop_reason = "capture_exception"
        original_exc = exc
        original_tb = exc.__traceback__
        capture_exception_info = {
            "type": type(exc).__name__,
            "message": str(exc),
        }
    finally:
        cleanup_status = cleanup_guard.run_once(lidar)
        if raw_csv_file is not None:
            try:
                raw_csv_file.flush()
                raw_csv_file.close()
            except Exception as file_exc:
                cleanup_status["errors"].append({
                    "step": "raw_csv_close",
                    "error_type": type(file_exc).__name__,
                    "message": str(file_exc),
                })

    t_capture_end = clock()

    # Finalize any trailing unsynchronized-close revolution as incomplete so
    # all_observed == pre_sync + complete + incomplete reconciles exactly.
    if synced and current_rev and rev_start_t is not None:
        rev_index += 1
        t_trailing_end = last_sample_t if last_sample_t is not None else t_capture_end
        _finalize_revolution(
            rev_index=rev_index,
            t_start=rev_start_t,
            t_end=t_trailing_end,
            records=current_rev,
            started_at_sync=True,
            ended_at_sync=False,
            interrupted=interrupted,
            rev_summaries=rev_summaries,
            complete_counts=complete_counts,
            incomplete_counts=incomplete_counts,
            complete_hist_pos=complete_hist_pos,
            complete_hist_zero=complete_hist_zero,
            complete_positive_gaps=complete_pos_gaps,
            complete_qualities=complete_qualities,
        )

    capture_duration = max(0.0, t_capture_end - t_capture_start)
    report = build_diagnostic_report(
        mode=args.mode,
        port=args.port,
        target_complete_revolutions=args.target_revolutions,
        revolution_summaries=rev_summaries,
        complete_histogram_positive=complete_hist_pos,
        complete_histogram_zero=complete_hist_zero,
        complete_positive_gaps=complete_pos_gaps,
        complete_qualities=complete_qualities,
        all_observed_counts=(all_counts[0], all_counts[1], all_counts[2], all_counts[3]),
        pre_sync_counts=(pre_sync_counts[0], pre_sync_counts[1], pre_sync_counts[2], pre_sync_counts[3]),
        complete_counts=(complete_counts[0], complete_counts[1], complete_counts[2], complete_counts[3]),
        incomplete_counts=(incomplete_counts[0], incomplete_counts[1], incomplete_counts[2], incomplete_counts[3]),
        capture_duration_s=capture_duration,
        stop_reason=stop_reason,
        capture_exception=capture_exception_info,
        cleanup_status=cleanup_status,
    )

    try:
        with open(args.report_json, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2, sort_keys=True)

        if args.rev_csv and rev_summaries:
            fieldnames = list(rev_summaries[0].keys())
            with open(args.rev_csv, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                writer.writeheader()
                for row in rev_summaries:
                    csv_row = dict(row)
                    csv_row["rejection_reasons"] = ";".join(row["rejection_reasons"])
                    writer.writerow(csv_row)
    except Exception as report_exc:
        if original_exc is not None:
            # Never allow a secondary report-write failure to replace the
            # original capture exception and traceback.
            cleanup_status["errors"].append({
                "step": "report_write",
                "error_type": type(report_exc).__name__,
                "message": str(report_exc),
            })
            raise original_exc.with_traceback(original_tb)
        raise

    print(format_human_summary(report))
    print(f"Structured JSON report written to: {args.report_json}")
    if args.raw_csv:
        print(f"Raw measurements CSV written to  : {args.raw_csv}")
    if args.rev_csv and rev_summaries:
        print(f"Per-revolution CSV written to    : {args.rev_csv}")

    if original_exc is not None:
        raise original_exc.with_traceback(original_tb)

    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "CartMate Phase 2.6.B Stationary Raw LiDAR Diagnostic Utility "
            "(strictly observational; normal mode 0x20 only; requires --confirm-stationary-capture)."
        )
    )
    parser.add_argument(
        "--confirm-stationary-capture",
        action="store_true",
        help="Required explicit opt-in confirming cart is stationary and motor drivers are isolated.",
    )
    parser.add_argument("--port", default="/dev/ttyUSB0", help="RPLiDAR serial device (default: /dev/ttyUSB0).")
    parser.add_argument("--baudrate", type=int, default=115200, help="Serial baudrate (default: 115200).")
    parser.add_argument(
        "--mode",
        default="normal",
        help=(
            "RPLiDAR scan mode. Only 'normal' (0x20) is supported; legacy 'express' (0x82) "
            "is disabled/unsupported due to unverified rplidar.py driver compatibility."
        ),
    )
    parser.add_argument(
        "--target-revolutions",
        type=int,
        default=100,
        help="Target count of complete revolutions to capture (default: 100).",
    )
    parser.add_argument(
        "--max-duration-s",
        type=float,
        default=45.0,
        help=(
            "Maximum capture duration in seconds checked on every yielded measurement "
            "(default: 45.0). Note: cannot interrupt a blocked rplidar.py _read_response() call."
        ),
    )
    parser.add_argument(
        "--max-buf-bytes",
        type=int,
        default=6000,
        help="RPLiDAR serial buffer ceiling passed to iter_measures (default: 6000).",
    )
    parser.add_argument(
        "--report-json",
        default="logs/lidar_diagnostic_report.json",
        help="Output path for structured JSON summary report.",
    )
    parser.add_argument(
        "--raw-csv",
        default="logs/lidar_diagnostic_raw.csv",
        help="Output path for raw per-measurement CSV (empty string disables).",
    )
    parser.add_argument(
        "--rev-csv",
        default="logs/lidar_diagnostic_revolutions.csv",
        help="Output path for per-revolution statistics CSV (empty string disables).",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if not args.confirm_stationary_capture:
        print(
            "REFUSED: --confirm-stationary-capture is required before opening any LiDAR serial port.\n"
            "Verify cart is stationary and BTS7960 motor-driver power isolation switch is OFF."
        )
        return 2
    if args.mode not in SUPPORTED_SCAN_MODES:
        print(
            f"REFUSED: Scan mode {args.mode!r} is disabled/unsupported. "
            "Only 'normal' (0x20) is supported because installed rplidar.py legacy Express mode "
            "ignores the hardware new_scan flag, introduces an angular shift, and is unverified."
        )
        return 2
    if args.target_revolutions < 1:
        print("ERROR: --target-revolutions must be >= 1.")
        return 2
    if not math.isfinite(args.max_duration_s) or args.max_duration_s < 0.0:
        print("ERROR: --max-duration-s must be a finite non-negative number.")
        return 2
    return run_stationary_capture(args)


if __name__ == "__main__":
    raise SystemExit(main())
