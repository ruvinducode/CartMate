"""
Ultrasonic Sensor Communication Health & Front Obstacle Safety Classifier
=========================================================================
Strictly separates TWO independent concepts for CartMate's four front-mounted
HC-SR04 ultrasonic sensors (`F`, `B`, `L`, `R`):

1. Sensor / Communication Health (`sensors_healthy`, `health_status`):
   Determines whether Arduino ultrasonic telemetry is live and valid:
   - Arduino serial connection is active (not disconnected/closed).
   - Valid `TELE` frames are actively arriving and fresh (`is_fresh=True`,
     monotonic age <= `max_age_s`).
   - All four required channels (`F`, `B`, `L`, `R`) are present and contain
     valid finite non-negative numeric values (excluding booleans).
   - No frame parsing fault, channel acquisition fault, or disconnection is active.

   A valid `NO_ECHO` reading (`>= 249.0 cm`, emitted by Arduino firmware as
   `250.0 cm` when `pulseIn(..., 7000)` exceeds its ~120 cm range) is NOT a
   sensor fault when communication and telemetry parsing are healthy.

2. Obstacle Detection (`obstacle_status`, `front_obstacle_detected`, `min_valid_front_cm`):
   All four channels (`F`, `B`, `L`, `R`) are physically front-mounted; channel
   names are firmware keys, not physical positions:
   - Any valid channel reading `<= 20.0 cm`: immediately triggers front obstacle
     stop (`front_obstacle_detected=True`, `obstacle_status="OBSTACLE_DETECTED"`).
   - Any valid channel reading `> 20.0 cm` and `< 249.0 cm`: measured distance,
     does not trigger the 20 cm obstacle stop (`obstacle_status="CLEAR_MEASURED"`).
   - Valid `NO_ECHO` (`>= 249.0 cm`): no obstacle detected within effective
     detection range (`channel_status[ch] = "NO_ECHO"`). NEVER invents a
     measured 250.0 cm distance (`min_valid_front_cm` is `None` when all four
     channels report `NO_ECHO`, `obstacle_status="NONE"`).
   - Missing, stale, disconnected, malformed, or explicitly faulted channels:
     fail closed (`sensors_healthy=False`, `obstacle_status="UNKNOWN"`),
     blocking autonomous movement.
"""

from dataclasses import dataclass
import math
import threading
import time
from typing import Any, Dict, Iterable, List, Optional, Tuple


ULTRASONIC_CHANNELS: Tuple[str, ...] = ("F", "B", "L", "R")
ULTRASONIC_NO_ECHO_THRESHOLD_CM: float = 249.0  # Firmware reports 250.0 cm for SENSOR_NO_ECHO (> ~120 cm)
ULTRASONIC_PROXIMITY_STOP_CM: float = 20.0      # Firmware & Pi front proximity stop threshold (20.0 cm)

# Retained constants for backward import compatibility (no longer gate startup readiness)
DEFAULT_MIN_VERIFICATION_ECHOES: int = 0
DEFAULT_VERIFICATION_TIMEOUT_S: float = 0.0
DEFAULT_STALE_REVOKE_AFTER_S: float = 5.0


def is_valid_ultrasonic_cm(value: Any) -> bool:
    """Returns True only for finite, non-negative, non-boolean numeric distances."""
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
        and value >= 0.0
    )


@dataclass
class ChannelHealthState:
    """Per-channel fault/disconnect state for one front-mounted ultrasonic channel."""

    channel: str
    faulted: bool = False
    disconnected: bool = False
    last_valid_cm: Optional[float] = None
    last_valid_monotonic: Optional[float] = None

    def reset(self, *, disconnected: bool = False, faulted: bool = False) -> None:
        self.faulted = faulted
        self.disconnected = disconnected
        self.last_valid_cm = None
        self.last_valid_monotonic = None


def _build_health_result(
    *,
    is_fresh: bool,
    telemetry_state: str,
    channel_status: Dict[str, str],
    valid_channels: List[str],
    no_echo_channels: List[str],
    fault_channels: List[str],
    disconnected_channels: List[str],
    obstacle_channels: List[str],
    all_channels_valid_echo: bool,
    all_channels_no_echo: bool,
    sensors_healthy: bool,
    health_status: str,
    obstacle_status: str,
    min_valid_front_cm: Optional[float],
    front_obstacle_detected: bool,
    reason: str,
    health_monitor_evaluated: bool,
) -> Dict[str, Any]:
    min_valid_m = (min_valid_front_cm / 100.0) if min_valid_front_cm is not None else None
    return {
        "is_fresh": is_fresh,
        "telemetry_state": telemetry_state,
        "channel_status": channel_status,
        "valid_channels": valid_channels,
        "no_echo_channels": no_echo_channels,
        "fault_channels": fault_channels,
        "disconnected_channels": disconnected_channels,
        "obstacle_channels": obstacle_channels,
        "all_channels_valid_echo": all_channels_valid_echo,
        "all_channels_no_echo": all_channels_no_echo,
        "sensors_healthy": sensors_healthy,
        "health_status": health_status,
        "obstacle_status": obstacle_status,
        "min_valid_front_cm": min_valid_front_cm,
        "min_valid_front_m": min_valid_m,
        "front_obstacle_detected": front_obstacle_detected,
        "reason": reason,
        "health_monitor_evaluated": health_monitor_evaluated,
    }


def _evaluate_fresh_channels(
    us_data: Dict[str, Any],
    *,
    disconnected_set: Iterable[str],
    explicit_fault_set: Iterable[str],
    proximity_stop_cm: float,
    no_echo_threshold_cm: float,
    health_monitor_evaluated: bool,
) -> Dict[str, Any]:
    """
    Separates communication/channel validity from obstacle detection on a fresh
    telemetry frame.

    - Valid numeric distance `0.0 <= d < 249.0 cm` -> channel `"VALID"`.
    - Valid numeric `NO_ECHO` (`>= 249.0 cm`) on a healthy channel -> channel `"NO_ECHO"`
      (NOT a sensor fault; represents no obstacle detected within effective range;
      never fabricates a 250.0 cm measured distance).
    - Missing / non-numeric / bool / NaN / +/-Inf / negative / explicitly faulted
      -> channel `"SENSOR_FAULT"` (blocks movement).
    - Explicitly disconnected channel -> channel `"DISCONNECTED"` (blocks movement).
    - Any `"VALID"` channel `<= proximity_stop_cm` (20.0 cm) -> immediate obstacle stop.
    """
    disconnected_lookup = frozenset(ch for ch in disconnected_set if ch in ULTRASONIC_CHANNELS)
    explicit_fault_lookup = frozenset(ch for ch in explicit_fault_set if ch in ULTRASONIC_CHANNELS)

    channel_status: Dict[str, str] = {}
    valid_channels: List[str] = []
    valid_distances: List[float] = []
    no_echo_channels: List[str] = []
    fault_channels: List[str] = []
    disconnected_channels: List[str] = []
    obstacle_channels: List[str] = []

    for ch in ULTRASONIC_CHANNELS:
        if ch in disconnected_lookup:
            channel_status[ch] = "DISCONNECTED"
            disconnected_channels.append(ch)
            continue

        if ch in explicit_fault_lookup or ch not in us_data:
            channel_status[ch] = "SENSOR_FAULT"
            fault_channels.append(ch)
            continue

        val = us_data[ch]
        if not is_valid_ultrasonic_cm(val):
            channel_status[ch] = "SENSOR_FAULT"
            fault_channels.append(ch)
            continue

        fval = float(val)
        if fval >= no_echo_threshold_cm:
            channel_status[ch] = "NO_ECHO"
            no_echo_channels.append(ch)
        else:
            channel_status[ch] = "VALID"
            valid_channels.append(ch)
            valid_distances.append(fval)
            if fval <= proximity_stop_cm:
                obstacle_channels.append(ch)

    min_valid_cm = min(valid_distances) if valid_distances else None
    front_obstacle = bool(min_valid_cm is not None and min_valid_cm <= proximity_stop_cm)

    all_valid = len(valid_channels) == len(ULTRASONIC_CHANNELS)
    all_no_echo = len(no_echo_channels) == len(ULTRASONIC_CHANNELS)

    # A. Sensor / communication health (independent of whether an obstacle is within range)
    if fault_channels:
        health_status = "SENSOR_FAULT"
        sensors_healthy = False
        reason = f"Ultrasonic channel fault/missing on {fault_channels}."
    elif disconnected_channels:
        health_status = "ARDUINO_DISCONNECTED"
        sensors_healthy = False
        reason = f"Ultrasonic channel(s) disconnected: {disconnected_channels}."
    else:
        health_status = "HEALTHY"
        sensors_healthy = True
        if front_obstacle:
            reason = (
                f"Front ultrasonic obstacle detected on {obstacle_channels} "
                f"(min={min_valid_cm:.1f}cm <= {proximity_stop_cm:.0f}cm)."
            )
        elif min_valid_cm is not None:
            reason = (
                f"Ultrasonic telemetry healthy; measured={valid_channels} "
                f"(min={min_valid_cm:.1f}cm), no_echo={no_echo_channels}."
            )
        else:
            reason = (
                "Ultrasonic telemetry healthy; F/B/L/R report NO_ECHO "
                "(no obstacle detected within effective sensor range)."
            )

    # B. Obstacle detection status (never converts NO_ECHO into a measured distance)
    if front_obstacle:
        obstacle_status = "OBSTACLE_DETECTED"
    elif not sensors_healthy:
        obstacle_status = "UNKNOWN"
    elif min_valid_cm is not None:
        obstacle_status = "CLEAR_MEASURED"
    else:
        obstacle_status = "NONE"

    return _build_health_result(
        is_fresh=True,
        telemetry_state="FRESH",
        channel_status=channel_status,
        valid_channels=valid_channels,
        no_echo_channels=no_echo_channels,
        fault_channels=fault_channels,
        disconnected_channels=disconnected_channels,
        obstacle_channels=obstacle_channels,
        all_channels_valid_echo=all_valid,
        all_channels_no_echo=all_no_echo,
        sensors_healthy=sensors_healthy,
        health_status=health_status,
        obstacle_status=obstacle_status,
        min_valid_front_cm=min_valid_cm,
        front_obstacle_detected=front_obstacle,
        reason=reason,
        health_monitor_evaluated=health_monitor_evaluated,
    )


class UltrasonicHealthMonitor:
    """
    Thread-safe monitor tracking Arduino ultrasonic communication health,
    malformed-frame/channel faults, and disconnections across `F`, `B`, `L`, `R`.

    Does NOT require startup obstacle echoes to treat fresh, valid `NO_ECHO`
    telemetry as healthy clear-of-obstacle readings.
    """

    def __init__(
        self,
        *,
        proximity_stop_cm: float = ULTRASONIC_PROXIMITY_STOP_CM,
        no_echo_threshold_cm: float = ULTRASONIC_NO_ECHO_THRESHOLD_CM,
        # Retained optional parameters for caller backward compatibility
        min_verification_echoes: int = DEFAULT_MIN_VERIFICATION_ECHOES,
        verification_timeout_s: float = DEFAULT_VERIFICATION_TIMEOUT_S,
        stale_revoke_after_s: float = DEFAULT_STALE_REVOKE_AFTER_S,
    ) -> None:
        if not isinstance(proximity_stop_cm, (int, float)) or not math.isfinite(proximity_stop_cm) or proximity_stop_cm < 0.0:
            raise ValueError("proximity_stop_cm must be a finite non-negative float")

        self.proximity_stop_cm: float = float(proximity_stop_cm)
        self.no_echo_threshold_cm: float = float(no_echo_threshold_cm)
        self.min_verification_echoes: int = int(min_verification_echoes)
        self.verification_timeout_s: float = float(verification_timeout_s)
        self.stale_revoke_after_s: float = float(stale_revoke_after_s)

        self._lock = threading.RLock()
        self._channels: Dict[str, ChannelHealthState] = {
            ch: ChannelHealthState(channel=ch) for ch in ULTRASONIC_CHANNELS
        }
        self._serial_disconnected: bool = False
        self._last_observed_frame_seq: Optional[int] = None
        self._frames_observed: int = 0
        self._last_fresh_monotonic: Optional[float] = None
        self._last_fault_reason: str = ""

    def reset_verification(self) -> None:
        """Resets monitor state on fresh serial connection."""
        with self._lock:
            for st in self._channels.values():
                st.reset(disconnected=False, faulted=False)
            self._serial_disconnected = False
            self._last_observed_frame_seq = None
            self._frames_observed = 0
            self._last_fresh_monotonic = None
            self._last_fault_reason = ""

    def mark_disconnected(self, reason: str = "Arduino serial connection lost or closed.") -> None:
        """Marks Arduino ultrasonic link disconnected (fail-closed until fresh valid TELE resumes)."""
        with self._lock:
            for st in self._channels.values():
                st.reset(disconnected=True, faulted=False)
            self._serial_disconnected = True
            self._last_fresh_monotonic = None
            self._last_fault_reason = reason

    def mark_channel_disconnected(self, channel: str, reason: str = "") -> None:
        """Explicitly marks a specific channel disconnected until cleared or reconnected."""
        ch = str(channel).strip().upper()
        if ch not in self._channels:
            raise ValueError(f"Unknown ultrasonic channel: {channel!r}")
        with self._lock:
            self._channels[ch].reset(disconnected=True, faulted=False)
            self._last_fault_reason = reason or f"Ultrasonic channel {ch} marked disconnected."

    def record_frame_fault(
        self,
        channels: Optional[Iterable[str]] = None,
        reason: str = "Malformed ultrasonic telemetry frame.",
    ) -> None:
        """Records a telemetry parse/acquisition fault on affected channel(s)."""
        with self._lock:
            target_channels = (
                [str(c).strip().upper() for c in channels if str(c).strip().upper() in self._channels]
                if channels is not None
                else list(ULTRASONIC_CHANNELS)
            )
            if not target_channels:
                target_channels = list(ULTRASONIC_CHANNELS)
            for ch in target_channels:
                self._channels[ch].reset(disconnected=False, faulted=True)
            self._last_fault_reason = reason

    def _now(self, now_monotonic: Optional[float]) -> float:
        if (
            isinstance(now_monotonic, (int, float))
            and not isinstance(now_monotonic, bool)
            and math.isfinite(now_monotonic)
        ):
            return float(now_monotonic)
        return time.monotonic()

    def _ingest_fresh_values_unlocked(
        self,
        values: Dict[str, Any],
        *,
        now_mono: float,
        frame_seq: Optional[int],
    ) -> None:
        if frame_seq is not None and frame_seq == self._last_observed_frame_seq:
            return

        if frame_seq is not None:
            self._last_observed_frame_seq = frame_seq

        if self._serial_disconnected:
            # Serial stream resumed with valid TELE framing
            self._serial_disconnected = False
            for st in self._channels.values():
                st.disconnected = False

        self._frames_observed += 1
        self._last_fresh_monotonic = now_mono

        for ch in ULTRASONIC_CHANNELS:
            st = self._channels[ch]
            if ch not in values or not is_valid_ultrasonic_cm(values[ch]):
                st.reset(disconnected=False, faulted=True)
                continue

            fval = float(values[ch])
            st.faulted = False
            if fval < self.no_echo_threshold_cm:
                st.disconnected = False
                st.last_valid_cm = fval
                st.last_valid_monotonic = now_mono

    def observe_frame(
        self,
        values: Dict[str, Any],
        *,
        now_monotonic: Optional[float] = None,
        frame_seq: Optional[int] = None,
        arm_timeout: bool = False,
    ) -> None:
        """Ingests one parsed `TELE` frame from `ArduinoBridge`."""
        del arm_timeout
        if not isinstance(values, dict):
            self.record_frame_fault(reason="Non-dict telemetry frame passed to observe_frame().")
            return
        now_mono = self._now(now_monotonic)
        with self._lock:
            self._ingest_fresh_values_unlocked(values, now_mono=now_mono, frame_seq=frame_seq)

    def get_channel_summary(self) -> Dict[str, Dict[str, Any]]:
        """Returns a thread-safe snapshot of per-channel fault/disconnect state."""
        with self._lock:
            return {
                ch: {
                    "last_valid_cm": st.last_valid_cm,
                    "faulted": st.faulted,
                    "disconnected": st.disconnected,
                }
                for ch, st in self._channels.items()
            }

    def evaluate(
        self,
        us_data: Optional[Dict[str, Any]],
        *,
        now_monotonic: Optional[float] = None,
        observe: bool = True,
        arm_timeout: Optional[bool] = None,
        proximity_stop_cm: Optional[float] = None,
    ) -> Dict[str, Any]:
        """
        Evaluates ultrasonic telemetry separating sensor/communication health
        from obstacle detection.
        """
        del arm_timeout
        prox_cm = self.proximity_stop_cm if proximity_stop_cm is None else float(proximity_stop_cm)
        now_mono = self._now(now_monotonic)

        with self._lock:
            if not isinstance(us_data, dict):
                h_status = "ARDUINO_DISCONNECTED" if self._serial_disconnected else "UNMEASURED"
                ch_label = "DISCONNECTED" if self._serial_disconnected else "STALE_OR_UNMEASURED"
                return _build_health_result(
                    is_fresh=False,
                    telemetry_state="DISCONNECTED" if self._serial_disconnected else "MISSING",
                    channel_status={k: ch_label for k in ULTRASONIC_CHANNELS},
                    valid_channels=[],
                    no_echo_channels=[],
                    fault_channels=[] if self._serial_disconnected else list(ULTRASONIC_CHANNELS),
                    disconnected_channels=list(ULTRASONIC_CHANNELS) if self._serial_disconnected else [],
                    obstacle_channels=[],
                    all_channels_valid_echo=False,
                    all_channels_no_echo=False,
                    sensors_healthy=False,
                    health_status=h_status,
                    obstacle_status="UNKNOWN",
                    min_valid_front_cm=None,
                    front_obstacle_detected=False,
                    reason=(
                        self._last_fault_reason
                        if self._serial_disconnected and self._last_fault_reason
                        else "Ultrasonic telemetry missing."
                    ),
                    health_monitor_evaluated=True,
                )

            is_fresh = bool(us_data.get("is_fresh", False))
            if not is_fresh:
                raw_age = us_data.get("age_s", float("inf"))
                age_s = float(raw_age) if (isinstance(raw_age, (int, float)) and not isinstance(raw_age, bool)) else float("inf")
                has_ts = bool(
                    (isinstance(us_data.get("timestamp_monotonic"), (int, float)) and us_data.get("timestamp_monotonic", 0.0) > 0.0)
                    or (isinstance(us_data.get("timestamp"), (int, float)) and us_data.get("timestamp", 0.0) > 0.0)
                    or (math.isfinite(age_s) and age_s > 0.0)
                )
                faulted_chs = [ch for ch, st in self._channels.items() if st.faulted]
                if self._serial_disconnected:
                    t_state = "DISCONNECTED"
                    h_status = "ARDUINO_DISCONNECTED"
                    ch_label = "DISCONNECTED"
                    reason = self._last_fault_reason or "Arduino serial connection disconnected."
                elif faulted_chs:
                    t_state = "FAULT"
                    h_status = "SENSOR_FAULT"
                    ch_label = "SENSOR_FAULT"
                    reason = self._last_fault_reason or f"Malformed ultrasonic telemetry on {faulted_chs}."
                elif has_ts:
                    t_state = "STALE"
                    h_status = "TELEMETRY_STALE"
                    ch_label = "STALE_OR_UNMEASURED"
                    age_str = f" (age={age_s:.2f}s)" if math.isfinite(age_s) else ""
                    reason = f"Ultrasonic telemetry stale{age_str}."
                else:
                    t_state = "UNMEASURED"
                    h_status = "UNMEASURED"
                    ch_label = "STALE_OR_UNMEASURED"
                    reason = "Awaiting initial fresh Arduino TELE frame."

                return _build_health_result(
                    is_fresh=False,
                    telemetry_state=t_state,
                    channel_status={k: ch_label for k in ULTRASONIC_CHANNELS},
                    valid_channels=[],
                    no_echo_channels=[],
                    fault_channels=faulted_chs if h_status == "SENSOR_FAULT" else [],
                    disconnected_channels=list(ULTRASONIC_CHANNELS) if self._serial_disconnected else [ch for ch, st in self._channels.items() if st.disconnected],
                    obstacle_channels=[],
                    all_channels_valid_echo=False,
                    all_channels_no_echo=False,
                    sensors_healthy=False,
                    health_status=h_status,
                    obstacle_status="UNKNOWN",
                    min_valid_front_cm=None,
                    front_obstacle_detected=False,
                    reason=reason,
                    health_monitor_evaluated=True,
                )

            frame_seq = us_data.get("frame_seq")
            if not isinstance(frame_seq, int) or isinstance(frame_seq, bool):
                frame_seq = None

            if observe:
                self._ingest_fresh_values_unlocked(us_data, now_mono=now_mono, frame_seq=frame_seq)
            else:
                for ch in ULTRASONIC_CHANNELS:
                    if ch not in us_data or not is_valid_ultrasonic_cm(us_data[ch]):
                        self._channels[ch].reset(disconnected=False, faulted=True)

            disconnected_set = {ch for ch, st in self._channels.items() if st.disconnected}
            explicit_fault_set = {ch for ch, st in self._channels.items() if st.faulted}
            return _evaluate_fresh_channels(
                us_data,
                disconnected_set=disconnected_set,
                explicit_fault_set=explicit_fault_set,
                proximity_stop_cm=prox_cm,
                no_echo_threshold_cm=self.no_echo_threshold_cm,
                health_monitor_evaluated=True,
            )


def classify_ultrasonic_telemetry(
    us_data: Optional[Dict[str, Any]],
    proximity_stop_cm: float = ULTRASONIC_PROXIMITY_STOP_CM,
    *,
    health_monitor: Optional[UltrasonicHealthMonitor] = None,
    now_monotonic: Optional[float] = None,
    observe: bool = True,
) -> Dict[str, Any]:
    """
    Separates sensor/communication health from obstacle detection.

    - Fresh telemetry with valid numeric F/B/L/R channels is HEALTHY whether
      channels report measured distances (`< 249 cm`) or `NO_ECHO` (`>= 249 cm`).
    - Any valid distance `<= 20.0 cm` immediately sets `front_obstacle_detected=True`.
    - Missing, stale, disconnected, malformed, or explicitly faulted data ALWAYS
      returns `sensors_healthy=False` (fail-closed).
    - Never fabricates a numeric distance for `NO_ECHO` (`min_valid_front_cm=None`
      when all four channels report `NO_ECHO`).
    """
    if health_monitor is not None:
        return health_monitor.evaluate(
            us_data,
            now_monotonic=now_monotonic,
            observe=observe,
            proximity_stop_cm=proximity_stop_cm,
        )

    if not isinstance(us_data, dict):
        return _build_health_result(
            is_fresh=False,
            telemetry_state="MISSING",
            channel_status={k: "STALE_OR_UNMEASURED" for k in ULTRASONIC_CHANNELS},
            valid_channels=[],
            no_echo_channels=[],
            fault_channels=list(ULTRASONIC_CHANNELS),
            disconnected_channels=[],
            obstacle_channels=[],
            all_channels_valid_echo=False,
            all_channels_no_echo=False,
            sensors_healthy=False,
            health_status="UNMEASURED",
            obstacle_status="UNKNOWN",
            min_valid_front_cm=None,
            front_obstacle_detected=False,
            reason="Ultrasonic telemetry missing.",
            health_monitor_evaluated=False,
        )

    is_fresh = bool(us_data.get("is_fresh", False))
    if not is_fresh:
        raw_age = us_data.get("age_s", float("inf"))
        age_s = float(raw_age) if (isinstance(raw_age, (int, float)) and not isinstance(raw_age, bool)) else float("inf")
        has_ts = bool(
            (isinstance(us_data.get("timestamp_monotonic"), (int, float)) and us_data.get("timestamp_monotonic", 0.0) > 0.0)
            or (isinstance(us_data.get("timestamp"), (int, float)) and us_data.get("timestamp", 0.0) > 0.0)
            or (math.isfinite(age_s) and age_s > 0.0)
        )
        prior_status = us_data.get("health_status") if us_data.get("health_monitor_evaluated") is True else None
        if prior_status in ("ARDUINO_DISCONNECTED", "DISCONNECTED"):
            t_state, h_status, ch_label = "DISCONNECTED", "ARDUINO_DISCONNECTED", "DISCONNECTED"
        elif prior_status == "SENSOR_FAULT":
            t_state, h_status, ch_label = "FAULT", "SENSOR_FAULT", "SENSOR_FAULT"
        elif has_ts:
            t_state, h_status, ch_label = "STALE", "TELEMETRY_STALE", "STALE_OR_UNMEASURED"
        else:
            t_state, h_status, ch_label = "UNMEASURED", "UNMEASURED", "STALE_OR_UNMEASURED"

        fault_in = (
            [ch for ch in us_data.get("fault_channels", []) if ch in ULTRASONIC_CHANNELS]
            if us_data.get("health_monitor_evaluated") is True
            else []
        )
        disc_in = (
            [ch for ch in us_data.get("disconnected_channels", []) if ch in ULTRASONIC_CHANNELS]
            if us_data.get("health_monitor_evaluated") is True
            else []
        )
        return _build_health_result(
            is_fresh=False,
            telemetry_state=t_state,
            channel_status={k: ch_label for k in ULTRASONIC_CHANNELS},
            valid_channels=[],
            no_echo_channels=[],
            fault_channels=fault_in,
            disconnected_channels=disc_in,
            obstacle_channels=[],
            all_channels_valid_echo=False,
            all_channels_no_echo=False,
            sensors_healthy=False,
            health_status=h_status,
            obstacle_status="UNKNOWN",
            min_valid_front_cm=None,
            front_obstacle_detected=False,
            reason=us_data.get("health_reason") or f"Ultrasonic telemetry {t_state.lower()}.",
            health_monitor_evaluated=bool(us_data.get("health_monitor_evaluated", False)),
        )

    disc_set = (
        [ch for ch in us_data.get("disconnected_channels", []) if ch in ULTRASONIC_CHANNELS]
        if us_data.get("health_monitor_evaluated") is True
        else []
    )
    fault_set = (
        [ch for ch in us_data.get("fault_channels", []) if ch in ULTRASONIC_CHANNELS]
        if us_data.get("health_monitor_evaluated") is True
        else []
    )
    return _evaluate_fresh_channels(
        us_data,
        disconnected_set=disc_set,
        explicit_fault_set=fault_set,
        proximity_stop_cm=proximity_stop_cm,
        no_echo_threshold_cm=ULTRASONIC_NO_ECHO_THRESHOLD_CM,
        health_monitor_evaluated=bool(us_data.get("health_monitor_evaluated", False)),
    )
