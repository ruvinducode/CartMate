
import errno
import math
import re
import serial
import time
import glob
import os
import sys
import threading

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX fallback
    fcntl = None

try:
    import termios
except ImportError:  # pragma: no cover - non-POSIX fallback
    termios = None


from safety.ultrasonic_health import (
    DEFAULT_MIN_VERIFICATION_ECHOES,
    DEFAULT_STALE_REVOKE_AFTER_S,
    DEFAULT_VERIFICATION_TIMEOUT_S,
    ULTRASONIC_CHANNELS,
    ULTRASONIC_NO_ECHO_THRESHOLD_CM,
    ULTRASONIC_PROXIMITY_STOP_CM,
    UltrasonicHealthMonitor,
    classify_ultrasonic_telemetry,
    is_valid_ultrasonic_cm as _is_valid_ultrasonic_cm,
)

try:
    from config import ULTRASONIC_STOP_DIST_CM as _CONFIG_PROXIMITY_STOP_CM
except Exception:
    _CONFIG_PROXIMITY_STOP_CM = ULTRASONIC_PROXIMITY_STOP_CM


ASYNC_UNSOLICITED_ACKS = frozenset({
    "ACK: LEFT_MOTOR_TEST_COMPLETED",
    "ACK: RIGHT_MOTOR_TEST_COMPLETED",
})

# Default serial read timeout MUST remain strictly shorter than send_command(timeout=0.35)
# so a partial line or dropped newline never stalls the reader past the command deadline.
DEFAULT_SERIAL_READ_TIMEOUT_S = 0.1
DEFAULT_PARTIAL_LINE_FLUSH_S = 0.15
MAX_RX_BUFFER_BYTES = 2048

# Known Arduino protocol message prefixes used to recover frames when a newline is corrupted.
_PROTOCOL_FRAME_SPLIT_RE = re.compile(
    r"(?=TELE,|ACK:|ERROR:|SAFETY:|INFO:|WARN:|ARDUINO_MOTOR_AND_SENSOR_HUB_READY)"
)

# Strict expected ACK payload tokens for commands whose ACKs must never cross-satisfy
# a different pending command (e.g. a delayed MOVE_FORWARD ACK must not satisfy STOP).
_STRICT_COMMAND_ACK_TOKENS = {
    "MOVE_FORWARD": frozenset({"EXECUTING_MOVE_FORWARD", "MOVE_FORWARD"}),
    "MOVE_BACKWARD": frozenset({"EXECUTING_MOVE_BACKWARD", "MOVE_BACKWARD"}),
    "TURN_LEFT": frozenset({"EXECUTING_TURN_LEFT", "TURN_LEFT"}),
    "TURN_RIGHT": frozenset({"EXECUTING_TURN_RIGHT", "TURN_RIGHT"}),
    "STOP": frozenset({"STOP"}),
    "REACHED": frozenset({"STOP", "REACHED"}),
    "EMERGENCY_STOP": frozenset({"EMERGENCY_STOP_ACTIVE"}),
    "RESET_EMERGENCY_STOP": frozenset({"EMERGENCY_STOP_RESET"}),
}
_ALL_KNOWN_STRICT_ACK_TOKENS = frozenset().union(*_STRICT_COMMAND_ACK_TOKENS.values())


def split_arduino_frames(raw_line: str):
    """
    Splits a raw decoded serial line into individual Arduino protocol frames.

    Normal newline-delimited lines return a 1-element list unchanged.
    If a corrupted/dropped newline concatenates two messages (e.g.
    `TELE,...IMU:0ACK: EXECUTING_MOVE_FORWARD` or `junkACK:STOP`), each valid
    protocol frame is separated so intact ACK/ERROR responses are never silently
    discarded while truncated/corrupted TELE prefixes still fail closed.
    """
    if not raw_line:
        return []
    stripped = raw_line.strip()
    if not stripped:
        return []
    parts = [part.strip() for part in _PROTOCOL_FRAME_SPLIT_RE.split(stripped) if part and part.strip()]
    return parts if parts else [stripped]


def is_response_compatible_with_command(expected_command, response_line: str) -> bool:
    """
    Returns True if `response_line` (already confirmed to start with ACK: or ERROR:)
    is a valid response to `expected_command`.

    - Any `ERROR:` always completes the pending command wait (firmware rejection).
    - If `expected_command` is in `_STRICT_COMMAND_ACK_TOKENS` and `response_line` is
      an `ACK:` belonging to a DIFFERENT known strict command (e.g. a late
      `ACK: EXECUTING_MOVE_FORWARD` arriving while awaiting `STOP`), returns False so
      the stale ACK cannot cross-satisfy the wrong command.
    - Non-strict / diagnostic commands accept any non-unsolicited `ACK:` or `ERROR:`.
    """
    if not isinstance(response_line, str):
        return False
    line = response_line.strip()
    if line.startswith("ERROR:"):
        return True
    if not line.startswith("ACK:"):
        return False
    if not expected_command or expected_command not in _STRICT_COMMAND_ACK_TOKENS:
        return True
    token = line[4:].strip()
    allowed = _STRICT_COMMAND_ACK_TOKENS[expected_command]
    if token in allowed:
        return True
    if token in _ALL_KNOWN_STRICT_ACK_TOKENS:
        return False
    return True


def find_arduino_port():
    """Find the Arduino without selecting the LiDAR USB port."""

    # First, search for the Arduino using its USB device name.
    by_id = glob.glob('/dev/serial/by-id/*')

    for p in by_id:
        if "FIREPHX" in p or "Arduino" in p:
            return os.path.realpath(p)

    # Fallback: Arduino normally appears as /dev/ttyACM*
    acm_ports = sorted(glob.glob('/dev/ttyACM*'))

    if acm_ports:
        return acm_ports[0]

    # Do not use /dev/ttyUSB* because that is the LiDAR port.
    return None


class ArduinoBridge:
    """
    Thread-safe communication bridge between Raspberry Pi 5 and Arduino Uno.
    
    Enforces a strict single-reader architecture:
    - Exactly ONE background thread (_serial_reader_loop) reads from serial.
    - Telemetry streaming frames ('TELE,...') are parsed in real time and cached.
    - Command responses ('ACK:...', 'ERROR:...', 'SAFETY:...') are dispatched
      synchronously to waiting send_command() callers via threading.Event.
    - No two threads ever compete for serial.readline().
    """

    def __init__(
        self,
        port=None,
        baudrate=115200,
        *,
        read_timeout_s=DEFAULT_SERIAL_READ_TIMEOUT_S,
        exclusive=True,
        min_verification_echoes=DEFAULT_MIN_VERIFICATION_ECHOES,
        verification_timeout_s=DEFAULT_VERIFICATION_TIMEOUT_S,
        stale_revoke_after_s=DEFAULT_STALE_REVOKE_AFTER_S,
    ):

        self.port = port
        self.baudrate = baudrate
        self.read_timeout_s = float(read_timeout_s)
        self.exclusive = bool(exclusive)
        self.serial_conn = None
        self.serial_lock = threading.RLock()
        self.emergency_stop_latched = False

        # Exclusive port ownership & serial framing diagnostics
        self._exclusive_lock_active = False
        self._rx_buffer = bytearray()
        self._rx_last_byte_mono = 0.0
        self._serial_io_error_count = 0
        self._malformed_frame_count = 0
        self._recovered_embedded_ack_count = 0
        self._ignored_mismatched_ack_count = 0
        self._consecutive_ack_timeouts = 0

        # Single serial reader architecture
        self._is_running = False
        self._reader_thread = None

        # Per-channel ultrasonic health & startup verification monitor
        self.ultrasonic_health = UltrasonicHealthMonitor(
            min_verification_echoes=min_verification_echoes,
            verification_timeout_s=verification_timeout_s,
            proximity_stop_cm=_CONFIG_PROXIMITY_STOP_CM,
            no_echo_threshold_cm=ULTRASONIC_NO_ECHO_THRESHOLD_CM,
            stale_revoke_after_s=stale_revoke_after_s,
        )
        self._telemetry_frame_seq = 0
        self._last_tele_parse_error_log = 0.0
        self._tele_rate_window_start = 0.0
        self._tele_rate_window_frames = 0
        self._measured_tele_hz = 0.0
        self._min_observed_cm = {ch: None for ch in ULTRASONIC_CHANNELS}

        # Thread-safe telemetry cache
        self._telemetry_lock = threading.Lock()
        self._latest_telemetry = {
            "F": 250.0,
            "B": 250.0,
            "L": 250.0,
            "R": 250.0,
            "YAW": 0.0,
            "PITCH": 0.0,
            "ROLL": 0.0,
            "IMU": 0,
            "timestamp": 0.0,
            "timestamp_monotonic": 0.0,
            "frame_seq": 0,
            "valid": False
        }

        # Command response synchronization
        self._response_lock = threading.Lock()
        self._pending_response = None
        self._awaiting_response = False
        self._expected_command = None
        self._response_event = threading.Event()

        if self.port is None or not os.path.exists(self.port):
            self.port = find_arduino_port()

    def _acquire_exclusive_port_lock(self, conn) -> bool:
        """
        Enforces OS-level exclusive ownership of the Arduino serial file descriptor
        via non-blocking POSIX flock(LOCK_EX | LOCK_NB) and TIOCEXCL ioctl (when supported).
        Returns True if exclusive lock is secured or not applicable (mock without integer fd),
        raises OSError/BlockingIOError if another process already holds the port.
        """
        if not self.exclusive or fcntl is None or not hasattr(conn, "fileno"):
            self._exclusive_lock_active = False
            return True

        try:
            fd = conn.fileno()
        except Exception:
            self._exclusive_lock_active = False
            return True

        if not isinstance(fd, int) or fd < 0:
            self._exclusive_lock_active = False
            return True

        # 1. Non-blocking advisory exclusive lock (rejects concurrent processes using flock/pyserial exclusive)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            if exc.errno in (errno.EACCES, errno.EAGAIN, errno.EWOULDBLOCK, errno.EBUSY):
                raise BlockingIOError(
                    f"Serial port {self.port} is already exclusively locked by another process."
                ) from exc
            if exc.errno not in (errno.EBADF, errno.EINVAL, errno.ENOTSUP, errno.EOPNOTSUPP):
                raise

        # 2. Kernel TTY exclusive mode (prevents even non-flock readers from opening /dev/ttyACM*)
        if termios is not None and hasattr(termios, "TIOCEXCL"):
            try:
                fcntl.ioctl(fd, termios.TIOCEXCL)
            except OSError as exc:
                if exc.errno in (errno.EBUSY, errno.EACCES, errno.EAGAIN):
                    raise BlockingIOError(
                        f"Serial port {self.port} rejected TIOCEXCL (busy/in use by another process)."
                    ) from exc
                # Non-TTY file descriptors (e.g. pipes/regular files in offline tests) return ENOTTY/EINVAL
                if exc.errno not in (errno.ENOTTY, errno.EINVAL, errno.ENOTSUP, errno.EOPNOTSUPP):
                    raise

        self._exclusive_lock_active = True
        return True

    def connect(self):

        try:
            # Check that the Arduino is still connected.
            if self.port is None or not os.path.exists(self.port):
                self.port = find_arduino_port()

            if self.port is None:
                print("❌ Arduino not detected!")
                print("Please check the Arduino USB connection.")
                self.ultrasonic_health.mark_disconnected("Arduino serial port not detected.")
                return False

            print(f"🔌 Connecting to Arduino on {self.port}...")

            try:
                conn = serial.Serial(
                    self.port,
                    self.baudrate,
                    timeout=self.read_timeout_s,
                    exclusive=self.exclusive,
                )
            except TypeError:
                # Compatibility fallback for custom serial stubs without `exclusive` kwarg
                conn = serial.Serial(
                    self.port,
                    self.baudrate,
                    timeout=self.read_timeout_s,
                )

            try:
                self._acquire_exclusive_port_lock(conn)
            except Exception:
                try:
                    conn.close()
                except Exception:
                    pass
                raise

            self.serial_conn = conn

            # Allow Arduino time to restart after serial connection.
            time.sleep(2)

            if self.serial_conn.is_open:
                self.serial_conn.reset_input_buffer()
                self._rx_buffer.clear()
                self._rx_last_byte_mono = 0.0
                self._consecutive_ack_timeouts = 0
                with self._telemetry_lock:
                    self._tele_rate_window_start = 0.0
                    self._tele_rate_window_frames = 0
                    self._measured_tele_hz = 0.0
                    self._min_observed_cm = {ch: None for ch in ULTRASONIC_CHANNELS}
                self.invalidate_telemetry(disconnected=False)
                self.ultrasonic_health.reset_verification()

                # Start the dedicated single serial reader thread
                self._is_running = True
                self._reader_thread = threading.Thread(
                    target=self._serial_reader_loop,
                    daemon=True,
                    name="ArduinoSerialReader"
                )
                self._reader_thread.start()

                lock_tag = "Exclusive Lock + Single Reader Active" if self._exclusive_lock_active else "Single Reader Active"
                print(f"✅ Arduino Connected Successfully ({lock_tag})!")
                return True

            return False

        except Exception as e:
            print(f"❌ Arduino Connection Failed: {e}")
            self.serial_conn = None
            self._exclusive_lock_active = False
            self.ultrasonic_health.mark_disconnected(f"Arduino serial connection failed: {e}")
            return False

    @property
    def serial(self):
        return self.serial_conn

    def invalidate_telemetry(self, disconnected=False, reason=None):
        """Thread-safely invalidate cached ultrasonic telemetry immediately."""
        with self._telemetry_lock:
            self._latest_telemetry["valid"] = False
            self._latest_telemetry["timestamp_monotonic"] = 0.0
        if disconnected:
            self.ultrasonic_health.mark_disconnected(
                reason or "Arduino serial link disconnected or closed."
            )

    def _dispatch_frame(self, line: str, *, recovered_from_concat: bool = False):
        """Routes a single framed Arduino message to telemetry or command-response handling."""
        if not line:
            return

        if line.startswith("TELE,"):
            self._parse_telemetry_line(line)
        elif line in ASYNC_UNSOLICITED_ACKS:
            # Asynchronous diagnostic-pulse completions are unsolicited and
            # must never satisfy an unrelated movement send_command() wait.
            print(f"[ArduinoBridge] unsolicited: {line}", file=sys.stderr)
        elif line.startswith("ACK:") or line.startswith("ERROR:"):
            if recovered_from_concat:
                self._recovered_embedded_ack_count += 1
            # Genuine command responses — satisfy waiting send_command() call if compatible.
            with self._response_lock:
                if self._awaiting_response:
                    if is_response_compatible_with_command(self._expected_command, line):
                        self._pending_response = line
                        self._awaiting_response = False
                        self._expected_command = None
                        self._response_event.set()
                    else:
                        self._ignored_mismatched_ack_count += 1
                        print(
                            f"[ArduinoBridge] ignored mismatched/stale response for "
                            f"{self._expected_command}: {line}",
                            file=sys.stderr,
                        )
                else:
                    print(f"[ArduinoBridge] unsolicited late response: {line}", file=sys.stderr)
        else:
            # Unsolicited lines: SAFETY:, INFO:, WARN:, or unknown fragment.
            # These must NOT satisfy a pending command wait; log and discard.
            print(f"[ArduinoBridge] unsolicited: {line}", file=sys.stderr)

    def _process_raw_line(self, raw_line: str):
        """Splits a raw line into protocol frames so concatenated lines never drop valid ACKs."""
        frames = split_arduino_frames(raw_line)
        if not frames:
            return
        recovered = len(frames) > 1
        for frame in frames:
            self._dispatch_frame(frame, recovered_from_concat=recovered)

    def _consume_rx_bytes(self, chunk: bytes, now_mono: float):
        """
        Appends raw serial bytes to the framing buffer, emitting every complete
        CR/LF-delimited line and flushing stalled/oversized partial buffers so
        neither partial reads nor dropped trailing newlines deadlock ACKs.
        """
        if chunk:
            self._rx_buffer.extend(chunk)
            self._rx_last_byte_mono = now_mono

        # Extract all complete \r or \n terminated lines
        while True:
            nl_idx = self._rx_buffer.find(b"\n")
            cr_idx = self._rx_buffer.find(b"\r")
            if nl_idx == -1 and cr_idx == -1:
                break
            if nl_idx == -1:
                cut = cr_idx
            elif cr_idx == -1:
                cut = nl_idx
            else:
                cut = min(nl_idx, cr_idx)

            raw_bytes = bytes(self._rx_buffer[:cut])
            del self._rx_buffer[:cut + 1]
            decoded = raw_bytes.decode("utf-8", errors="ignore").strip()
            if decoded:
                self._process_raw_line(decoded)

        # Guard against missing trailing newline or oversized corrupted stream
        if self._rx_buffer:
            buffer_overflowed = len(self._rx_buffer) >= MAX_RX_BUFFER_BYTES
            buffer_stalled = (
                not chunk
                and self._rx_last_byte_mono > 0.0
                and (now_mono - self._rx_last_byte_mono) >= DEFAULT_PARTIAL_LINE_FLUSH_S
            )
            if buffer_overflowed or buffer_stalled:
                raw_bytes = bytes(self._rx_buffer)
                self._rx_buffer.clear()
                decoded = raw_bytes.decode("utf-8", errors="ignore").strip()
                if decoded:
                    self._process_raw_line(decoded)

    def _serial_reader_loop(self):
        """
        Dedicated single serial reader loop.
        SOLE owner of serial_conn reads across the entire process.
        """
        while self._is_running and self.serial_conn and self.serial_conn.is_open:
            try:
                conn = self.serial_conn
                if hasattr(conn, "read"):
                    waiting = 0
                    try:
                        raw_waiting = getattr(conn, "in_waiting", 0)
                        if isinstance(raw_waiting, int) and raw_waiting > 0:
                            waiting = min(raw_waiting, 512)
                    except Exception:
                        waiting = 0
                    chunk = conn.read(waiting if waiting > 0 else 1)
                    if chunk:
                        # Drain any immediately buffered bytes without waiting for another timeout
                        try:
                            more_waiting = getattr(conn, "in_waiting", 0)
                            if isinstance(more_waiting, int) and more_waiting > 0:
                                extra = conn.read(min(more_waiting, 512))
                                if extra:
                                    chunk = chunk + extra
                        except Exception:
                            pass
                    self._consume_rx_bytes(chunk or b"", time.monotonic())
                else:
                    # Compatibility fallback for mocks exposing only readline()
                    line = conn.readline().decode("utf-8", errors="ignore").strip()
                    if line:
                        self._process_raw_line(line)

            except (serial.SerialException, OSError) as exc:
                # Confirmed serial disconnect or I/O failure: fail closed immediately
                # and revoke per-channel ultrasonic health verification.
                self._serial_io_error_count += 1
                self._rx_buffer.clear()
                self.invalidate_telemetry(disconnected=True, reason=f"Serial I/O error: {exc}")
                if not self._is_running:
                    break
                time.sleep(0.05)
            except Exception:
                # Harmless non-serial error while link remains healthy: do not clear telemetry.
                time.sleep(0.01)

        # If serial link closed or reader stopped, invalidate cached telemetry and revoke verification.
        self.invalidate_telemetry(disconnected=True, reason="Arduino serial reader stopped.")

    def _parse_telemetry_line(self, line):
        """Parse incoming TELE frame: TELE,F:25.4,B:110.0,L:45.2,R:32.1,YAW:12.4,PITCH:1.1,ROLL:0.2,IMU:1"""
        try:
            parts = line.split(",")[1:]
            raw_fields = {}
            for part in parts:
                if ":" not in part:
                    continue
                key, val = part.split(":", 1)
                key = key.strip().upper()
                raw_fields[key] = val.strip()

            # Validate all four required front-mounted ultrasonic channels strictly.
            # Reject missing, non-numeric, NaN, +/-Inf, or negative distances (fail closed).
            us_values = {}
            bad_channels = []
            for key in ULTRASONIC_CHANNELS:
                if key not in raw_fields:
                    bad_channels.append(key)
                    continue
                try:
                    parsed = float(raw_fields[key])
                except (ValueError, TypeError):
                    bad_channels.append(key)
                    continue
                if not _is_valid_ultrasonic_cm(parsed):
                    bad_channels.append(key)
                    continue
                us_values[key] = parsed

            if bad_channels:
                self._malformed_frame_count += 1
                self.ultrasonic_health.record_frame_fault(
                    channels=bad_channels,
                    reason=f"Invalid or missing ultrasonic channel(s) in TELE frame: {bad_channels}.",
                )
                self.invalidate_telemetry(disconnected=False)
                now_err = time.monotonic()
                if now_err - self._last_tele_parse_error_log >= 2.0:
                    self._last_tele_parse_error_log = now_err
                    print(
                        f"[ArduinoBridge] Rejected malformed TELE frame (bad={bad_channels}): {line!r}",
                        file=sys.stderr,
                    )
                return

            # Parse optional IMU fields defensively without rejecting valid ultrasonic frames.
            optional_floats = {}
            for key in ("YAW", "PITCH", "ROLL"):
                if key in raw_fields:
                    try:
                        fval = float(raw_fields[key])
                        if math.isfinite(fval):
                            optional_floats[key] = fval
                    except (ValueError, TypeError):
                        pass

            imu_val = None
            if "IMU" in raw_fields:
                try:
                    ival = float(raw_fields["IMU"])
                    if math.isfinite(ival):
                        imu_val = int(ival)
                except (ValueError, TypeError):
                    pass

            now_mono = time.monotonic()
            now_wall = time.time()
            with self._telemetry_lock:
                self._telemetry_frame_seq += 1
                frame_seq = self._telemetry_frame_seq
                if self._tele_rate_window_start <= 0.0:
                    self._tele_rate_window_start = now_mono
                    self._tele_rate_window_frames = 1
                else:
                    self._tele_rate_window_frames += 1
                    dt_win = now_mono - self._tele_rate_window_start
                    if dt_win >= 1.0:
                        self._measured_tele_hz = round(self._tele_rate_window_frames / dt_win, 1)
                        self._tele_rate_window_start = now_mono
                        self._tele_rate_window_frames = 0

                for ch in ULTRASONIC_CHANNELS:
                    v = us_values[ch]
                    self._latest_telemetry[ch] = v
                    if v < ULTRASONIC_NO_ECHO_THRESHOLD_CM:
                        prev_min = self._min_observed_cm[ch]
                        if prev_min is None or v < prev_min:
                            self._min_observed_cm[ch] = v
                for key, fval in optional_floats.items():
                    self._latest_telemetry[key] = fval
                if imu_val is not None:
                    self._latest_telemetry["IMU"] = imu_val
                self._latest_telemetry["timestamp"] = now_wall
                self._latest_telemetry["timestamp_monotonic"] = now_mono
                self._latest_telemetry["frame_seq"] = frame_seq
                self._latest_telemetry["valid"] = True

            self.ultrasonic_health.observe_frame(
                us_values,
                now_monotonic=now_mono,
                frame_seq=frame_seq,
                arm_timeout=False,
            )
        except Exception as exc:
            now_err = time.monotonic()
            if now_err - self._last_tele_parse_error_log >= 2.0:
                self._last_tele_parse_error_log = now_err
                print(
                    f"[ArduinoBridge] TELE parse error ({exc}) on line: {line!r}",
                    file=sys.stderr,
                )

    def get_ultrasonic_distances(self, max_age_s=1.0, now_monotonic=None):
        """
        Thread-safe retrieval of latest ultrasonic sensor readings using monotonic freshness.

        Physical Sensor Mapping (ALL 4 SENSORS ARE FRONT-MOUNTED):
            F = Left Front
            B = Left Corner (front)
            L = Right Front
            R = Right Corner (front)

        Returns:
            dict: {
                "F": float, "B": float, "L": float, "R": float,
                "left_front": float, "left_corner": float,
                "right_front": float, "right_corner": float,
                "min_front_cm": Optional[float], "min_front_m": Optional[float],
                "YAW": float, "PITCH": float, "ROLL": float, "IMU": int,
                "timestamp": float, "timestamp_monotonic": float,
                "is_fresh": bool, "age_s": float
            }
        """
        with self._telemetry_lock:
            data = dict(self._latest_telemetry)
            data["telemetry_hz"] = self._measured_tele_hz
            data["min_observed_cm_by_channel"] = dict(self._min_observed_cm)

        max_age_valid = (
            isinstance(max_age_s, (int, float))
            and not isinstance(max_age_s, bool)
            and math.isfinite(max_age_s)
            and max_age_s > 0.0
        )

        now_mono = now_monotonic if now_monotonic is not None else time.monotonic()
        now_valid = (
            isinstance(now_mono, (int, float))
            and not isinstance(now_mono, bool)
            and math.isfinite(now_mono)
        )

        ts_mono = data.get("timestamp_monotonic", 0.0)
        ts_valid = (
            isinstance(ts_mono, (int, float))
            and not isinstance(ts_mono, bool)
            and math.isfinite(ts_mono)
            and ts_mono > 0.0
        )

        channels_valid = all(
            _is_valid_ultrasonic_cm(data.get(k))
            for k in ("F", "B", "L", "R")
        )

        if now_valid and ts_valid:
            age = now_mono - ts_mono
        else:
            age = float("inf")

        is_fresh = bool(
            data.get("valid", False)
            and channels_valid
            and max_age_valid
            and now_valid
            and ts_valid
            and (0.0 <= age <= max_age_s)
        )
        data["is_fresh"] = is_fresh
        data["age_s"] = age

        # Physical position aliases (all 4 sensors are physically at the FRONT)
        data["left_front"] = data.get("F")
        data["left_corner"] = data.get("B")
        data["right_front"] = data.get("L")
        data["right_corner"] = data.get("R")

        # Separate communication/channel health from front obstacle detection.
        # Valid fresh NO_ECHO (250.0 cm) means no obstacle within ~120 cm range
        # and is never converted into a fabricated measured distance.
        health = self.ultrasonic_health.evaluate(
            data,
            now_monotonic=now_mono if now_valid else None,
            observe=False,
        )
        data["channel_status"] = health["channel_status"]
        data["valid_channels"] = health["valid_channels"]
        data["no_echo_channels"] = health["no_echo_channels"]
        data["fault_channels"] = health["fault_channels"]
        data["disconnected_channels"] = health["disconnected_channels"]
        data["obstacle_channels"] = health["obstacle_channels"]
        data["all_channels_valid_echo"] = health["all_channels_valid_echo"]
        data["all_channels_no_echo"] = health["all_channels_no_echo"]
        data["sensors_healthy"] = health["sensors_healthy"]
        data["health_status"] = health["health_status"]
        data["obstacle_status"] = health["obstacle_status"]
        data["health_reason"] = health["reason"]
        data["front_obstacle_detected"] = health["front_obstacle_detected"]
        data["min_valid_front_cm"] = health["min_valid_front_cm"]
        data["min_valid_front_m"] = health["min_valid_front_m"]
        data["min_front_cm"] = health["min_valid_front_cm"]
        data["min_front_m"] = health["min_valid_front_m"]
        data["health_monitor_evaluated"] = True

        return data

    def set_emergency_stop_latched(self, latched):
        """Thread-safely update the Pi-side emergency-stop latch under serial_lock."""
        with self.serial_lock:
            self.emergency_stop_latched = bool(latched)

    def is_emergency_stop_latched(self):
        """Thread-safely inspect the Pi-side emergency-stop latch under serial_lock."""
        with self.serial_lock:
            return bool(self.emergency_stop_latched)

    def _send_command_unlocked(self, command, timeout=0.35, auto_unlatch_reset=True):
        """
        Internal command transmission helper; caller MUST hold self.serial_lock.
        """
        movement_commands = {
            "MOVE_FORWARD", "MOVE_BACKWARD",
            "TURN_LEFT", "TURN_RIGHT",
            "w", "s", "a", "d",
            "TEST_LEFT", "TEST_RIGHT",
            "1", "2", "3", "4"
        }

        if command == "EMERGENCY_STOP":
            self.emergency_stop_latched = True

        elif command in movement_commands and self.emergency_stop_latched:
            print("⛔ Movement rejected: emergency stop is active.")
            return "ERROR:EMERGENCY_STOP_LOCKED"

        if self.serial_conn and self.serial_conn.is_open:
            try:
                with self._response_lock:
                    self._pending_response = None
                    self._awaiting_response = True
                    self._expected_command = command
                    self._response_event.clear()

                full_cmd = f"{command}\n"
                self.serial_conn.write(full_cmd.encode("utf-8"))
                self.serial_conn.flush()

                # Wait for single reader thread to capture and dispatch response
                if self._response_event.wait(timeout=timeout):
                    with self._response_lock:
                        response = self._pending_response
                        self._awaiting_response = False
                        self._expected_command = None
                    self._consecutive_ack_timeouts = 0
                else:
                    with self._response_lock:
                        self._awaiting_response = False
                        self._expected_command = None
                    response = None
                    self._consecutive_ack_timeouts += 1

                if (
                    auto_unlatch_reset
                    and command == "RESET_EMERGENCY_STOP"
                    and response == "ACK:EMERGENCY_STOP_RESET"
                ):
                    self.emergency_stop_latched = False

                return response

            except Exception as e:
                with self._response_lock:
                    self._awaiting_response = False
                    self._expected_command = None
                self._consecutive_ack_timeouts += 1
                print(f"❌ Serial Write Error: {e}")

        return None

    def send_command(self, command, timeout=0.35):
        """
        Send a command to Arduino and wait for response without competing for serial reads.
        """
        with self.serial_lock:
            return self._send_command_unlocked(command, timeout=timeout, auto_unlatch_reset=True)

    def reset_emergency_stop(self, confirm_callback, timeout=0.35):
        """
        Atomically transmit RESET_EMERGENCY_STOP and clear the local latch ONLY
        after Arduino replies ACK:EMERGENCY_STOP_RESET AND confirm_callback()
        succeeds while holding serial_lock.

        If reset is rejected, times out, or confirm_callback() returns False
        (indicating a newer emergency stop arrived during reset), the local latch
        remains True (never transiently unlocked) and EMERGENCY_STOP is
        immediately re-sent before releasing serial_lock.

        Returns:
            tuple[Optional[str], bool, Optional[str]]:
                (reset_response, reset_confirmed, relock_response)
        """
        with self.serial_lock:
            response = self._send_command_unlocked(
                "RESET_EMERGENCY_STOP",
                timeout=timeout,
                auto_unlatch_reset=False,
            )
            if response == "ACK:EMERGENCY_STOP_RESET":
                try:
                    confirmed = bool(confirm_callback())
                except Exception:
                    self.emergency_stop_latched = True
                    self._send_command_unlocked("EMERGENCY_STOP", timeout=timeout)
                    raise

                if confirmed:
                    self.emergency_stop_latched = False
                    return response, True, None

            # Reset failed or a newer E-stop arrived during reset: keep latch True
            # and immediately re-lock Arduino before releasing serial_lock.
            self.emergency_stop_latched = True
            relock_response = self._send_command_unlocked("EMERGENCY_STOP", timeout=timeout)
            return response, False, relock_response

    def close(self):
        """Clean shutdown of reader thread and serial connection."""
        self._is_running = False
        self._exclusive_lock_active = False
        self.invalidate_telemetry(disconnected=True, reason="Arduino connection closed.")

        with self.serial_lock:
            self.emergency_stop_latched = True
            if self.serial_conn and self.serial_conn.is_open:
                try:
                    self.serial_conn.write(b"EMERGENCY_STOP\n")
                    self.serial_conn.flush()
                    self.serial_conn.close()
                    print("🔌 Arduino Connection Closed.")
                except Exception as e:
                    print(f"❌ Arduino Close Error: {e}")

        if self._reader_thread and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)
