#!/usr/bin/env python3
import os
import time
import threading
import select
import termios
import tty
import sys
import math
import json
from datetime import datetime
import config
from communication.mqtt_client import CartMateMQTTClient
from navigation.obstacle_detector import ObstacleDetector
from navigation.path_planner import PathPlanner
from navigation.lidar_mapper import LidarMapper
from navigation.odometry import LidarOdometryTracker
from navigation.navigation_controller import (
    MOVEMENT_COMMANDS,
    NavigationController,
    validate_command_ack,
)
from navigation.shelf_verifier import ShelfArrivalVerifier
from navigation.shadow_evaluator import ShadowEvaluationWorker
from monitoring.web_visualizer import (
    WebVisualizer,
    is_navigation_cancelled,
    reset_navigation_cancel,
    request_emergency_stop,
    is_emergency_stop_active,
    get_emergency_stop_generation,
    consume_emergency_stop_reset_request,
    confirm_emergency_stop_reset
)
from hardware.arduino_bridge import ArduinoBridge, classify_ultrasonic_telemetry
from hardware.esp32_arm_bridge import ESP32ArmBridge
from integration.product_detection_service import ProductDetector


def handle_order_and_waypoint_transition(
    *,
    current_order_id,
    last_processed_order,
    current_waypoint_index,
    last_wp_idx,
    waypoints,
    now,
    lidar_tracker,
    shelf_verifier,
    path_planner,
    lidar_mapper,
    nav_controller,
    reset_cancel_fn=reset_navigation_cancel,
):
    """
    Executes order/waypoint reset transitions EXACTLY ONCE per order or waypoint
    change (fixes the duplicate `reset_target()` bug where both new-order and
    next-waypoint branches previously executed on waypoint 0 of every new order).

    Returns:
        tuple: (current_waypoint_index, last_processed_order, last_wp_idx,
                cart_x, cart_y, cart_theta, transition_event)
    """
    pose = lidar_tracker.get_pose()
    cart_x, cart_y, cart_theta = pose["x"], pose["y"], pose["theta"]
    transition_event = None

    if current_order_id != last_processed_order:
        current_waypoint_index = 0
        last_processed_order = current_order_id
        last_wp_idx = 0
        if reset_cancel_fn is not None:
            reset_cancel_fn()
        cart_x = 0.0
        cart_y = 0.0
        cart_theta = 0.0
        lidar_tracker.reset(0.0, 0.0, 0.0)
        shelf_verifier.reset()
        path_planner.update_pose(0.0, 0.0, 0.0)
        if hasattr(lidar_mapper, "history"):
            lidar_mapper.history.clear()
        if hasattr(lidar_mapper, "aligned_shelves"):
            lidar_mapper.aligned_shelves.clear()
        target_wp = waypoints[0]
        try:
            nav_controller.reset_target(target_wp["target_x"], target_wp["target_y"], now=now, waypoint=target_wp)
        except TypeError:
            nav_controller.reset_target(target_wp["target_x"], target_wp["target_y"], now=now)
        transition_event = "NEW_ORDER"
    elif current_waypoint_index != last_wp_idx:
        last_wp_idx = current_waypoint_index
        target_wp = waypoints[current_waypoint_index]
        try:
            nav_controller.reset_target(target_wp["target_x"], target_wp["target_y"], now=now, waypoint=target_wp)
        except TypeError:
            nav_controller.reset_target(target_wp["target_x"], target_wp["target_y"], now=now)
        shelf_verifier.reset()
        transition_event = "NEXT_WAYPOINT"

    return (
        current_waypoint_index,
        last_processed_order,
        last_wp_idx,
        cart_x,
        cart_y,
        cart_theta,
        transition_event,
    )


def format_ultrasonic_status(us_data: dict, us_health: dict) -> str:
    """
    Formats clear operator-facing ultrasonic status separating communication
    health from front obstacle detection across F, B, L, R.
    """
    tele_suffix = ""
    if isinstance(us_data, dict):
        fseq = us_data.get("frame_seq")
        hz = us_data.get("telemetry_hz")
        if isinstance(fseq, int) and fseq > 0:
            hz_s = f", {hz:.1f}Hz" if isinstance(hz, (int, float)) and hz > 0 else ""
            tele_suffix = f" (TELE#{fseq}{hz_s})"

    if not us_health.get("is_fresh") or not us_health.get("sensors_healthy"):
        fault_code = us_health.get("health_status", "SENSOR_FAULT")
        return f"ULTRASONIC FAULT | {fault_code} | ACTION=BLOCK{tele_suffix}"

    if us_health.get("front_obstacle_detected"):
        obs_chs = ",".join(us_health.get("obstacle_channels") or ()) or "?"
        min_cm = us_health.get("min_valid_front_cm")
        dist_s = f"{min_cm:.1f}cm" if min_cm is not None else "?"
        return f"ULTRASONIC OBSTACLE | Channel={obs_chs} | Distance={dist_s} | ACTION=STOP{tele_suffix}"

    if us_health.get("all_channels_no_echo"):
        return f"ULTRASONIC HEALTH=OK | F/B/L/R=NO_ECHO | OBSTACLE=NONE{tele_suffix}"

    parts = []
    for ch in ("F", "B", "L", "R"):
        raw_val = us_data.get(ch) if isinstance(us_data, dict) else None
        if isinstance(raw_val, (int, float)) and not isinstance(raw_val, bool) and math.isfinite(raw_val):
            parts.append(f"{ch}:NO_ECHO" if raw_val >= 249.0 else f"{ch}:{raw_val:.1f}cm")
        else:
            parts.append(f"{ch}:INVALID")
    min_cm = us_health.get("min_valid_front_cm")
    min_s = f" (min={min_cm:.1f}cm)" if min_cm is not None else ""
    return f"ULTRASONIC HEALTH=OK | {' '.join(parts)} | OBSTACLE=NONE{min_s}{tele_suffix}"


class AcceptanceTestRecorder:
    """
    Lightweight, fail-safe JSONL recorder for supervised physical acceptance tests.
    Records initial pose, destination, LiDAR health, ultrasonic channel health,
    selected action, motor command, Arduino ACK (distinct from LiDAR-verified
    physical movement), progress, final pose, and stop reason under
    `logs/acceptance_test_runs/`.
    """

    def __init__(self, log_dir: str = "logs/acceptance_test_runs"):
        self.log_dir = log_dir
        self._file = None
        self._path = None
        self._order_id = None
        self._initial_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
        self._destination = {"x": 0.0, "y": 0.0, "shelf_id": ""}
        self._cumulative_progress_m = 0.0
        self._finalized = False

    @property
    def active_path(self):
        return self._path

    def _write_record(self, payload: dict) -> None:
        if self._file is None:
            return
        try:
            self._file.write(json.dumps(payload, default=str) + "\n")
            self._file.flush()
        except Exception:
            pass

    def start_order(
        self,
        *,
        order_id: str,
        cart_id: str,
        shelf_id: str,
        target_x: float,
        target_y: float,
        initial_pose: dict,
        turn_plan: dict = None,
    ) -> None:
        self.finalize(
            final_state="SUPERSEDED_BY_NEW_ORDER",
            stop_reason=f"Replaced by new order {order_id}",
            final_pose=initial_pose,
        )
        self._order_id = str(order_id)
        self._initial_pose = dict(initial_pose)
        self._destination = {"x": float(target_x), "y": float(target_y), "shelf_id": str(shelf_id)}
        if isinstance(turn_plan, dict):
            self._destination["turn_plan"] = dict(turn_plan)
        self._cumulative_progress_m = 0.0
        self._finalized = False
        safe_id = "".join(c if (c.isalnum() or c in ("-", "_")) else "_" for c in self._order_id)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            self._path = os.path.join(self.log_dir, f"{safe_id}_{ts}.jsonl")
            self._file = open(self._path, "a", encoding="utf-8")
            self._write_record({
                "event": "ORDER_START",
                "timestamp": time.time(),
                "order_id": self._order_id,
                "cart_id": cart_id,
                "initial_pose": self._initial_pose,
                "destination": self._destination,
            })
            print(f"📝 [ACCEPTANCE LOG] Recording order {self._order_id} -> {self._path}")
        except Exception as exc:
            self._file = None
            self._path = None
            print(f"⚠️ [ACCEPTANCE LOG] Unable to open log file: {exc}", file=sys.stderr)

    def record_cycle(
        self,
        *,
        selected_action: str,
        motor_command: str,
        ack,
        ack_valid: bool,
        physical_movement_detected: bool,
        delta_moved_m: float,
        pose: dict,
        dist_to_target_m: float,
        lidar_health: dict,
        ultrasonic_health: dict,
        stop_reason: str = "",
        active_leg_phase: str = None,
    ) -> None:
        if self._file is None or self._finalized:
            return
        self._cumulative_progress_m += max(0.0, float(delta_moved_m))
        rec = {
            "event": "CYCLE",
            "timestamp": time.time(),
            "order_id": self._order_id,
            "destination": self._destination,
            "selected_action": selected_action,
            "motor_command": motor_command,
            "ack": ack,
            "ack_valid": bool(ack_valid),
            "physical_movement_detected": bool(physical_movement_detected),
            "delta_moved_m": round(float(delta_moved_m), 4),
            "cumulative_progress_m": round(self._cumulative_progress_m, 4),
            "pose": dict(pose),
            "dist_to_target_m": round(float(dist_to_target_m), 4),
            "lidar_health": lidar_health,
            "ultrasonic_health": ultrasonic_health,
            "stop_reason": stop_reason,
        }
        if active_leg_phase is not None:
            rec["active_leg_phase"] = active_leg_phase
        self._write_record(rec)

    def finalize(self, *, final_state: str, stop_reason: str, final_pose: dict) -> None:
        if self._file is None:
            return
        if not self._finalized:
            self._finalized = True
            self._write_record({
                "event": "ORDER_END",
                "timestamp": time.time(),
                "order_id": self._order_id,
                "initial_pose": self._initial_pose,
                "destination": self._destination,
                "final_pose": dict(final_pose),
                "total_progress_m": round(self._cumulative_progress_m, 4),
                "final_state": final_state,
                "stop_reason": stop_reason,
            })
        try:
            self._file.close()
        except Exception:
            pass
        self._file = None


def enforce_post_odometry_comm_fault(
    *,
    nav_controller,
    arduino,
    cmd: str,
    current_action: str,
    ack,
    diag: dict,
):
    """
    Fail-closed post-odometry handler for bounded consecutive Arduino ACK timeouts (P0).
    If `update_odometry()` latched `ARDUINO_COMM_FAULT` after repeated unacked movement
    commands, immediately dispatches `STOP` to Arduino so motors do not coast until the
    1.5 s firmware watchdog expires, and updates `cmd`, `current_action`, `ack`, and
    `diag` for the current cycle log and acceptance recorder.
    """
    diag["consecutive_ack_timeouts"] = getattr(nav_controller, "consecutive_ack_timeouts", 0)
    diag["comm_fault_triggered"] = bool(getattr(nav_controller, "comm_fault_triggered", False))
    if (
        getattr(nav_controller, "comm_fault_triggered", False)
        and getattr(nav_controller, "mission_aborted", False)
        and getattr(nav_controller, "mission_abort_action", None) == "ARDUINO_COMM_FAULT"
    ):
        stop_ack = ack
        if cmd in MOVEMENT_COMMANDS:
            stop_ack = arduino.send_command("STOP")
            cmd = "STOP"
            nav_controller.last_cmd_ack = stop_ack
            nav_controller.last_cmd_ack_valid = validate_command_ack("STOP", stop_ack)
        current_action = "ARDUINO_COMM_FAULT"
        diag["cmd"] = cmd
        diag["action"] = current_action
        diag["mission_aborted"] = True
        diag["mission_abort_action"] = "ARDUINO_COMM_FAULT"
        diag["abort_reason"] = nav_controller.abort_reason
        diag["stall_state"] = "COMM_FAULT"
        diag["last_cmd_ack"] = nav_controller.last_cmd_ack
        diag["last_cmd_ack_valid"] = nav_controller.last_cmd_ack_valid
        return cmd, current_action, stop_ack
    return cmd, current_action, ack


def resolve_navigation_target_and_shelf_hint(
    *,
    target_x: float,
    target_y: float,
    shelf_id: str,
    lidar_mapper,
    nav_controller,
):
    """
    Returns `(nav_target_x, nav_target_y, shelf_hint)` while keeping the original
    MQTT destination strictly immutable for active navigation control (P2).

    LiDAR shelf-cluster alignment (`lidar_mapper.align_shelf_target`) is preserved
    strictly as a separate, non-authoritative hint (`authoritative=False`) and is
    NEVER allowed to overwrite the navigation controller's target coordinates.
    """
    immutable_x = float(target_x)
    immutable_y = float(target_y)

    if nav_controller.arrival_reached and nav_controller.frozen_target_x is not None:
        nav_x = float(nav_controller.frozen_target_x)
        nav_y = float(nav_controller.frozen_target_y)
        hint = {
            "shelf_id": shelf_id,
            "x": nav_x,
            "y": nav_y,
            "hint_x": None,
            "hint_y": None,
            "original_x": immutable_x,
            "original_y": immutable_y,
            "confirmed": True,
            "authoritative": False,
            "pts_count": 0,
        }
        return nav_x, nav_y, hint

    if shelf_id and str(shelf_id).startswith("SHELF") and lidar_mapper is not None:
        hint = lidar_mapper.align_shelf_target(immutable_x, immutable_y, shelf_id=shelf_id)
        # Ensure hint is always explicitly marked non-authoritative and never mutates target
        hint = dict(hint)
        hint["authoritative"] = False
        hint["original_x"] = immutable_x
        hint["original_y"] = immutable_y
    else:
        hint = {
            "shelf_id": shelf_id,
            "x": immutable_x,
            "y": immutable_y,
            "hint_x": None,
            "hint_y": None,
            "original_x": immutable_x,
            "original_y": immutable_y,
            "confirmed": False,
            "authoritative": False,
            "pts_count": 0,
        }

    return immutable_x, immutable_y, hint


def format_navigation_diagnostics(
    *,
    wp_index: int,
    total_waypoints: int,
    shelf_id: str,
    confirmed: bool,
    eff_target_x: float,
    eff_target_y: float,
    cmd: str,
    current_action: str,
    ack,
    diag: dict,
    scan_pts: int,
    delta_moved: float = 0.0,
    is_moving: bool = False,
    shelf_hint: dict = None,
) -> str:
    """
    Formats a concise, low-overhead, information-complete cycle diagnostic line
    reporting action/state, issued command, ACK validity (distinct from verified
    physical movement), pose, target distance, LiDAR sequence/age/sync/validity/
    coverage, ultrasonic freshness & per-channel health, last scan match,
    localization uncertainty, obstacle reason, stall watchdog, and abort status.
    """
    confirm_tag = " [LiDAR Confirmed]" if confirmed else ""
    pose = diag.get("cart_pose") or {"x": 0.0, "y": 0.0, "theta": 0.0}
    us_ch = diag.get("ultrasonic_channels") or {}
    ch_str = ",".join(f"{k}:{us_ch.get(k, '?')}" for k in ("F", "B", "L", "R"))
    us_obs_s = diag.get("ultrasonic_obstacle_status", "UNKNOWN")
    seq = diag.get("scan_sequence")
    age_s = diag.get("scan_age_s")
    age_str = f"{age_s:.2f}s" if age_s is not None else "n/a"
    cov_gap = diag.get("coverage_max_gap_deg")
    cov_gap_str = f"{cov_gap:.1f}deg" if cov_gap is not None else "n/a"
    ack_str = ack if ack else "TIMEOUT/NONE"
    ack_ok = diag.get("last_cmd_ack_valid")
    ack_part = f"{ack_str}(ok={ack_ok})" if ack_ok is not None else ack_str
    abort_part = (
        f" | ABORT={diag.get('mission_abort_action')}:{diag.get('abort_reason')}"
        if diag.get("mission_aborted")
        else ""
    )
    loc_part = (
        f"UNCERTAIN(att={diag.get('localization_recovery_attempts', 0)},{diag.get('localization_recovery_reason', '')})"
        if diag.get("has_long_uncertainty")
        else "OK"
    )
    hint_part = ""
    if (
        isinstance(shelf_hint, dict)
        and shelf_hint.get("confirmed")
        and shelf_hint.get("hint_x") is not None
        and shelf_hint.get("hint_y") is not None
    ):
        hint_part = f" [Hint=({shelf_hint['hint_x']:.2f}m,{shelf_hint['hint_y']:.2f}m)]"
    leg_phase = diag.get("active_leg_phase", "SINGLE_LEG")
    leg_tag = f" [{leg_phase}]" if leg_phase and leg_phase != "SINGLE_LEG" else ""
    disp_tx = diag.get("target_x", eff_target_x)
    disp_ty = diag.get("target_y", eff_target_y)
    line1 = (
        f"📍 Goal [{wp_index + 1}/{total_waypoints}] -> {shelf_id}{confirm_tag}{leg_tag} "
        f"| Target=({disp_tx:.2f}m,{disp_ty:.2f}m){hint_part} "
        f"| Pose=({pose['x']:.2f}m,{pose['y']:.2f}m,{pose['theta']:.1f}°) "
        f"| Dist={diag.get('dist_to_target', 0.0):.2f}m Err={diag.get('angle_err_deg', 0.0):.1f}° "
        f"| State={current_action} Cmd={cmd} Ack={ack_part} PhysMoved={bool(is_moving)}(d={delta_moved:.3f}m)"
    )
    line2 = (
        f"   📡 LiDAR[seq={seq},age={age_str},pts={scan_pts},sync={diag.get('lidar_synchronized', True)},valid={diag.get('scan_valid')},"
        f"cov={diag.get('coverage_status')}(gap={cov_gap_str})] "
        f"| 🔊 US[fresh={diag.get('ultrasonic_fresh')},health={diag.get('ultrasonic_health')},obs={us_obs_s},ch=({ch_str})] "
        f"| 🧭 Match[ok={diag.get('last_match_valid')},inliers={diag.get('last_match_inliers')},"
        f"msg={diag.get('last_match_message')}] "
        f"| Loc={loc_part} | Obs={diag.get('obstacle_state')}:{diag.get('obstacle_reason')} "
        f"| Stall={diag.get('stall_state')}(d={diag.get('stall_net_disp_m', 0.0):.3f}m,t={diag.get('stall_elapsed_s', 0.0):.1f}s)"
        f"{abort_part}"
    )
    return f"{line1}\n{line2}"



def terminal_emergency_stop_listener(shutdown_event):
    """Listen for Space in an interactive terminal without blocking navigation."""
    if shutdown_event.is_set():
        return

    try:
        is_interactive = bool(sys.stdin and sys.stdin.isatty())
    except Exception:
        is_interactive = False

    if not is_interactive:
        print("⚠️ Terminal Space-key listener unavailable: stdin is not interactive.")
        return

    try:
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
    except Exception as e:
        print(f"⚠️ Terminal Space-key listener unavailable: {e}")
        return

    if shutdown_event.is_set():
        return

    try:
        tty.setcbreak(fd)
        print("⌨️ Press SPACE in this terminal for EMERGENCY STOP.")

        while not shutdown_event.is_set():
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)

            if ready:
                key = sys.stdin.read(1)
                if not key:
                    # Stdin EOF encountered (e.g. terminal disconnected)
                    break
                if key == " ":
                    request_emergency_stop()
                    print("\n🛑 TERMINAL SPACE: Emergency stop requested.")

    except Exception as e:
        print(f"⚠️ Terminal Space-key listener error: {e}")
    finally:
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        except Exception:
            pass



def emergency_stop_worker(arduino, shutdown_event):
    """Handle emergency stop and explicit reset independently of navigation."""
    stop_acknowledged_generation = None
    last_stop_attempt = 0.0
    error_backoff_s = 0.25

    while not shutdown_event.wait(0.05):
        try:
            if not is_emergency_stop_active():
                stop_acknowledged_generation = None
                last_stop_attempt = 0.0
                continue

            current_gen = get_emergency_stop_generation()

            # Step 1: Ensure the current emergency-stop generation is acknowledged by Arduino.
            # Do not send commands continuously; retry at approximately 500 ms.
            if stop_acknowledged_generation != current_gen:
                now = time.monotonic()
                if now - last_stop_attempt >= 0.5:
                    last_stop_attempt = now
                    response = arduino.send_command("EMERGENCY_STOP")

                    if response == "ACK:EMERGENCY_STOP_ACTIVE":
                        stop_acknowledged_generation = current_gen
                        print(f"🛑 Arduino emergency stop acknowledged (gen {current_gen}).")
                    else:
                        print(f"⚠️ Waiting for Arduino emergency-stop acknowledgement: {response}")
                continue

            # Step 2: Reset only after Arduino has acknowledged the current emergency stop.
            reset_requested, reset_generation = consume_emergency_stop_reset_request()

            if reset_requested:
                relock_gen = [reset_generation]

                def _confirm_reset():
                    if confirm_emergency_stop_reset(reset_generation):
                        return True
                    relock_gen[0] = get_emergency_stop_generation()
                    return False

                # Atomically transmit reset and confirm generation under serial_lock
                # so a newer E-stop during reset can never transiently unlock movement.
                if hasattr(arduino, "reset_emergency_stop"):
                    response, reset_confirmed, stop_response = arduino.reset_emergency_stop(
                        _confirm_reset
                    )
                else:
                    response = arduino.send_command("RESET_EMERGENCY_STOP")
                    if response == "ACK:EMERGENCY_STOP_RESET":
                        reset_confirmed = _confirm_reset()
                    else:
                        reset_confirmed = False
                    if reset_confirmed:
                        if hasattr(arduino, "set_emergency_stop_latched"):
                            arduino.set_emergency_stop_latched(False)
                        stop_response = None
                    else:
                        if hasattr(arduino, "set_emergency_stop_latched"):
                            arduino.set_emergency_stop_latched(True)
                        stop_response = arduino.send_command("EMERGENCY_STOP")

                if response == "ACK:EMERGENCY_STOP_RESET" and reset_confirmed:
                    stop_acknowledged_generation = None
                    last_stop_attempt = 0.0
                    print("✅ Emergency stop reset confirmed by Arduino.")
                else:
                    if response == "ACK:EMERGENCY_STOP_RESET":
                        print("🛑 Newer emergency-stop request arrived during reset; re-locking cart immediately.")
                    else:
                        print(f"❌ Arduino reset not confirmed: {response}")
                    last_stop_attempt = time.monotonic()
                    if stop_response == "ACK:EMERGENCY_STOP_ACTIVE":
                        stop_acknowledged_generation = relock_gen[0]
                    else:
                        stop_acknowledged_generation = None
        except Exception as exc:
            print(f"⚠️ [EmergencyStopWorker] Unexpected error: {exc}", file=sys.stderr)
            stop_acknowledged_generation = None
            last_stop_attempt = time.monotonic()
            # Bounded backoff that stays immediately interruptible by shutdown_event.
            if shutdown_event.wait(error_backoff_s):
                break



def create_and_start_shadow_worker(
    obstacle_detector,
    shutdown_event,
    is_estop_active=is_emergency_stop_active,
    enabled=None,
    log_file_path=None,
    min_interval_s=None,
    worker_factory=ShadowEvaluationWorker,
):
    """
    Opt-in, strictly non-actuating Shadow Evaluation Worker initializer.

    - Disabled by default (`config.SHADOW_MODE_ENABLED == False`): creates no
      worker, allocates no resources, and starts no threads.
    - When enabled, starts a single background `ShadowEvaluationWorker` fed
      exclusively by `obstacle_detector.get_latest_scan_record`.
    - Receives NO reference to `ArduinoBridge`, `NavigationController`,
      `PathPlanner`, or motor-control interfaces.
    - Contains any initialization/startup failure without affecting navigation.
    """
    is_enabled = config.SHADOW_MODE_ENABLED if enabled is None else bool(enabled)
    if not is_enabled:
        return None

    effective_log_path = (
        config.SHADOW_LOG_PATH if log_file_path is None else log_file_path
    )
    effective_interval = (
        config.SHADOW_MIN_INTERVAL_SEC if min_interval_s is None else min_interval_s
    )

    worker = None
    try:
        worker = worker_factory(
            scan_provider=obstacle_detector.get_latest_scan_record,
            is_emergency_stop_active=is_estop_active,
            shutdown_event=shutdown_event,
            min_interval_s=effective_interval,
            log_file_path=effective_log_path,
        )
        if not worker.start():
            print("⚠️ [ShadowMode] Shadow worker did not start; cleaning up resources.")
            try:
                worker.stop(timeout_s=0.5)
            except Exception:
                pass
            return None
        print("👁️ [ShadowMode] Non-actuating Shadow Evaluation Worker started (observational only).")
        return worker
    except Exception as exc:
        print(f"⚠️ [ShadowMode] Shadow worker initialization failed ({exc}); continuing without shadow mode.")
        if worker is not None:
            try:
                worker.stop(timeout_s=0.5)
            except Exception:
                pass
        return None


def shutdown_shadow_worker(shadow_worker, timeout_s=1.0):
    """Safely stops an active Shadow Evaluation Worker without raising into main shutdown."""
    if shadow_worker is None:
        return
    try:
        shadow_worker.stop(timeout_s=timeout_s)
    except Exception as exc:
        print(f"⚠️ [ShadowMode] Error stopping shadow worker: {exc}")


def shutdown_main_resources(
    *,
    emergency_stop_shutdown=None,
    emergency_stop_thread=None,
    terminal_emergency_thread=None,
    arduino=None,
    arduino_connected=True,
    shadow_worker=None,
    obstacle_detector=None,
    mqtt_node=None,
    visualizer=None,
    product_detector=None,
    esp32_arm=None,
    cleanup_done=None,
    estop_join_timeout_s=1.0,
    terminal_join_timeout_s=0.5,
    shadow_stop_timeout_s=1.0,
):
    """
    Idempotent, exception-isolated cleanup for main.py runtime resources.

    Safe across KeyboardInterrupt, SystemExit (e.g. early LiDAR failure), and
    unexpected runtime exceptions. Preserves strict safety ordering:
    1. Signal emergency_stop_shutdown to stop background workers & terminal listener.
    2. Join emergency_stop_thread (bounded) before final Arduino commands/close.
    3. Join terminal_emergency_thread (bounded) so termios settings restore reliably.
    4. Command Arduino EMERGENCY_STOP (when available) and close Arduino safely.
    5. Shut down ShadowEvaluationWorker once without duplicate/unsafe logger close.
    6. Shut down remaining subsystems independently.
    """
    if cleanup_done is not None:
        if cleanup_done.is_set():
            return False
        cleanup_done.set()

    # 1. Signal background E-stop worker and terminal listener to exit
    if emergency_stop_shutdown is not None:
        try:
            emergency_stop_shutdown.set()
        except Exception as exc:
            print(f"⚠️ [Shutdown] Error signaling emergency_stop_shutdown: {exc}", file=sys.stderr)

    # 2. Stop the emergency worker before closing the Arduino connection
    if emergency_stop_thread is not None and emergency_stop_thread.is_alive():
        try:
            emergency_stop_thread.join(timeout=estop_join_timeout_s)
        except Exception as exc:
            print(f"⚠️ [Shutdown] Error joining emergency-stop worker: {exc}", file=sys.stderr)

    # 3. Stop the terminal listener and wait briefly for termios restoration
    if terminal_emergency_thread is not None and terminal_emergency_thread.is_alive():
        try:
            terminal_emergency_thread.join(timeout=terminal_join_timeout_s)
        except Exception as exc:
            print(f"⚠️ [Shutdown] Error joining terminal E-stop listener: {exc}", file=sys.stderr)

    # 4. Request Arduino EMERGENCY_STOP (when available) and close serial safely
    if arduino is not None:
        if arduino_connected:
            try:
                arduino.send_command("EMERGENCY_STOP")
            except Exception as exc:
                print(f"⚠️ [Shutdown] Error sending Arduino EMERGENCY_STOP: {exc}", file=sys.stderr)
        try:
            arduino.close()
        except Exception as exc:
            print(f"⚠️ [Shutdown] Error closing Arduino bridge: {exc}", file=sys.stderr)

    # 5. Shut down Shadow worker once (preserves safe deferred logger closure)
    shutdown_shadow_worker(shadow_worker, timeout_s=shadow_stop_timeout_s)

    # 6. Shut down remaining subsystems independently
    for label, obj, method_name in (
        ("obstacle_detector", obstacle_detector, "stop"),
        ("mqtt_node", mqtt_node, "stop"),
        ("visualizer", visualizer, "stop"),
        ("product_detector", product_detector, "close"),
        ("esp32_arm", esp32_arm, "close"),
    ):
        if obj is not None:
            try:
                getattr(obj, method_name)()
            except Exception as exc:
                print(f"⚠️ [Shutdown] Error stopping {label}: {exc}", file=sys.stderr)

    return True


MAP_RENDER_SAFE_ACTIONS = frozenset({
    "WAITING_FOR_WAYPOINTS",
    "TARGET_REACHED",
    "ALL_GOALS_REACHED",
})
MAP_RENDER_STATIONARY_COMMANDS = frozenset({"IDLE", "STOP", "REACHED"})
MAP_RENDER_MIN_INTERVAL_SEC = 2.0


def should_render_map_image(
    current_action,
    nav_controller,
    is_moving=False,
    estop_active=False,
) -> bool:
    """
    Fail-closed guard determining whether synchronous periodic map PNG
    rendering (`lidar_mapper.save_map_image()`) is safe to run in the main loop.

    Permits rendering ONLY when the cart is confirmed stationary or has arrived:
    - Emergency stop is explicitly inactive (`estop_active is False`).
    - Motion flag is explicitly inactive (`is_moving is False`), and
      `nav_controller.tracker` is present with `tracker.is_moving is False`.
    - `current_action` is in the strict stationary/arrived allowlist
      (`WAITING_FOR_WAYPOINTS`, `TARGET_REACHED`, `ALL_GOALS_REACHED`).
    - `nav_controller` is present with `command_in_progress` in
      (`IDLE`, `STOP`, `REACHED`) and `obstacle_state == "IDLE"`.
    - For arrived states (`TARGET_REACHED`, `ALL_GOALS_REACHED`),
      `nav_controller.arrival_reached is True`.

    Any active movement, obstacle halt/avoidance, sensor wait, emergency stop,
    missing controller/tracker, or unknown/ambiguous state returns False (fail-safe).
    """
    if estop_active is not False:
        return False
    if is_moving is not False:
        return False
    if not isinstance(current_action, str) or current_action not in MAP_RENDER_SAFE_ACTIONS:
        return False
    if nav_controller is None:
        return False

    cmd_in_progress = getattr(nav_controller, "command_in_progress", None)
    if cmd_in_progress not in MAP_RENDER_STATIONARY_COMMANDS:
        return False

    obstacle_state = getattr(nav_controller, "obstacle_state", None)
    if obstacle_state != "IDLE":
        return False

    tracker = getattr(nav_controller, "tracker", None)
    if tracker is None:
        return False
    if getattr(tracker, "is_moving", None) is not False:
        return False

    if current_action in ("TARGET_REACHED", "ALL_GOALS_REACHED"):
        if getattr(nav_controller, "arrival_reached", False) is not True:
            return False

    return True


def maybe_save_map_image(
    lidar_mapper,
    now,
    last_map_render_time,
    cart_pose,
    waypoints,
    active_idx,
    current_action,
    nav_controller,
    is_moving=False,
    estop_active=False,
    file_path="map.png",
    min_interval_s=MAP_RENDER_MIN_INTERVAL_SEC,
):
    """
    Conditionally executes periodic map-image rendering only when the interval
    has elapsed AND `should_render_map_image()` confirms stationary/arrived state.

    Returns the updated `last_map_render_time` (unchanged when rendering is skipped).
    """
    if (now - last_map_render_time) < min_interval_s:
        return last_map_render_time
    if not should_render_map_image(
        current_action=current_action,
        nav_controller=nav_controller,
        is_moving=is_moving,
        estop_active=estop_active,
    ):
        return last_map_render_time

    grid_planner = getattr(nav_controller, "_grid_planner", None) if nav_controller is not None else None
    planned_path = list(grid_planner.active_path) if (grid_planner is not None and grid_planner.active_path) else None
    try:
        lidar_mapper.save_map_image(
            file_path=file_path,
            cart_pose=cart_pose,
            waypoints=waypoints if waypoints else [],
            active_idx=active_idx,
            planned_path=planned_path,
        )
    except TypeError:
        lidar_mapper.save_map_image(
            file_path=file_path,
            cart_pose=cart_pose,
            waypoints=waypoints if waypoints else [],
            active_idx=active_idx,
        )
    return now


def main():
    print("==================================================")
    print("🛒 CartMate Full Autonomous Navigation Engine")
    print("==================================================")

    # Pre-initialize resource handles so finally: safely cleans up every exit path
    emergency_stop_shutdown = threading.Event()
    cleanup_done = threading.Event()
    arduino = None
    arduino_connected = False
    emergency_stop_thread = None
    terminal_emergency_thread = None
    mqtt_node = None
    obstacle_detector = None
    visualizer = None
    product_detector = None
    esp32_arm = None
    shadow_worker = None
    acceptance_recorder = AcceptanceTestRecorder()
    cart_x = 0.0
    cart_y = 0.0
    cart_theta = 0.0

    try:
        # 1. Arduino Motor Controller Bridge
        arduino = ArduinoBridge(port='/dev/ttyACM0', baudrate=115200)
        arduino_connected = bool(arduino.connect())

        if not arduino_connected:
            print("⚠️ Running without Arduino Serial link (Simulation mode).")
        else:
            emergency_stop_thread = threading.Thread(
                target=emergency_stop_worker,
                args=(arduino, emergency_stop_shutdown),
                daemon=True
            )
            emergency_stop_thread.start()
            print("🛡️ Emergency-stop safety worker started.")

        try:
            stdin_is_tty = bool(sys.stdin and sys.stdin.isatty())
        except Exception:
            stdin_is_tty = False

        if stdin_is_tty:
            terminal_emergency_thread = threading.Thread(
                target=terminal_emergency_stop_listener,
                args=(emergency_stop_shutdown,),
                daemon=True
            )
            terminal_emergency_thread.start()
        else:
            print("⚠️ Terminal Space-key listener unavailable: stdin is not interactive.")

        # 2. MQTT Client
        mqtt_node = CartMateMQTTClient()
        mqtt_node.start()

        # 3. RPLiDAR Obstacle Detector (20cm Wall & Obstacle Threshold, Boost 0x84 default)
        obstacle_detector = ObstacleDetector(
            port='/dev/ttyUSB0',
            safe_distance_m=0.20,
            scan_type=config.LIDAR_SCAN_TYPE,
            boost_angle_offset_deg=config.LIDAR_BOOST_ANGLE_OFFSET_DEG,
            clockwise_angles=config.LIDAR_CLOCKWISE_ANGLES,
        )
        if not obstacle_detector.connect():
            print("❌ RPLiDAR connection failed! Exiting...")
            sys.exit(1)

        # 4. 2D LiDAR Real-time Mapper & Shelf Alignment Engine
        lidar_mapper = LidarMapper(map_range_m=6.0)

        # 5. Remote Web Visualizer (Port 8080) for MacBook / Phone
        visualizer = WebVisualizer(host="0.0.0.0", port=8080)
        visualizer.start()

        # 6. Raspberry Pi Camera Product Detection Engine
        product_detector = ProductDetector(output_dir="detections")

        # 7. ESP32 Robotic Arm Controller Bridge (never probe /dev/ttyUSB0 or /dev/ttyACM0)
        esp32_arm = ESP32ArmBridge(port='/dev/ttyUSB1', baudrate=115200, mqtt_client=mqtt_node, exclude_ports=['/dev/ttyUSB0', '/dev/ttyACM0'])
        esp32_arm.connect()

        # 8. Path Planner & Real-Time LiDAR Motion Tracker
        cart_x = 0.0
        cart_y = 0.0
        cart_theta = 0.0
        path_planner = PathPlanner(current_x=cart_x, current_y=cart_y, current_theta=cart_theta)
        lidar_tracker = LidarOdometryTracker(initial_x=cart_x, initial_y=cart_y, initial_theta=cart_theta)
        shelf_verifier = ShelfArrivalVerifier()
        nav_controller = NavigationController(
            path_planner=path_planner,
            obstacle_detector=obstacle_detector,
            odometry_tracker=lidar_tracker,
            reach_tolerance=0.25,
            angle_tolerance=18.0,
            straight_distance_m=config.RUNTIME_STRAIGHT_LOOKAHEAD_M,
            turning_radius_m=config.RUNTIME_TURNING_RADIUS_M,
            turn_arc_length_m=config.RUNTIME_TURN_ARC_LENGTH_M,
            coverage_margin_m=config.RUNTIME_COVERAGE_MARGIN_M,
            ultrasonic_health_monitor=getattr(arduino, "ultrasonic_health", None),
            enable_reverse_navigation=config.ENABLE_REVERSE_NAVIGATION,
            enable_ultrasonic_avoidance=config.ULTRASONIC_AVOIDANCE_ENABLED,
            ultrasonic_stop_dist_cm=config.ULTRASONIC_STOP_DIST_CM,
            ultrasonic_avoid_dist_cm=config.ULTRASONIC_AVOID_DIST_CM,
            ultrasonic_corner_avoid_dist_cm=config.ULTRASONIC_CORNER_AVOID_DIST_CM,
            ultrasonic_virtual_obstacle_ttl_s=config.ULTRASONIC_VIRTUAL_OBSTACLE_TTL_SEC,
            enable_ultrasonic_reverse_escape=config.ULTRASONIC_REVERSE_ESCAPE_ENABLED,
            ultrasonic_reverse_clear_cm=config.ULTRASONIC_REVERSE_CLEAR_CM,
            ultrasonic_max_reverse_m=config.ULTRASONIC_MAX_REVERSE_M,
            normal_reverse_min_m=config.RUNTIME_NORMAL_REVERSE_MIN_M,
            normal_reverse_max_m=config.RUNTIME_NORMAL_REVERSE_MAX_M,
            hard_max_reverse_m=config.RUNTIME_HARD_MAX_REVERSE_M,
            auto_resume_on_total_trap=config.AUTO_RESUME_ON_TOTAL_TRAP,
            gentle_drift_steering=config.GENTLE_DRIFT_STEERING_ENABLED,
            runtime_straight_max_coverage_gap_deg=config.RUNTIME_STRAIGHT_MAX_COVERAGE_GAP_DEG,
            runtime_turn_max_coverage_gap_deg=config.RUNTIME_TURN_MAX_COVERAGE_GAP_DEG,
            filter_self_return_pins=config.FILTER_CHASSIS_SELF_RETURN_PINS,
            enable_corridor_bypass=config.CORRIDOR_BYPASS_ENABLED,
            corridor_lane_offset_m=config.CORRIDOR_LANE_OFFSET_M,
            corridor_max_offset_m=config.CORRIDOR_MAX_OFFSET_M,
            corridor_max_heading_deg=config.CORRIDOR_MAX_HEADING_DEG,
            corridor_avoid_commit_s=config.CORRIDOR_AVOID_COMMIT_SEC,
            enable_global_path_planner=config.GLOBAL_PATH_PLANNER_ENABLED,
            initial_plan_min_scans=config.GLOBAL_INITIAL_PLAN_MIN_SCANS,
            initial_plan_timeout_s=config.GLOBAL_INITIAL_PLAN_TIMEOUT_S,
            global_lookahead_m=config.GLOBAL_PURE_PURSUIT_LOOKAHEAD_M,
            global_replan_interval_s=config.GLOBAL_REPLAN_INTERVAL_S,
            global_off_path_replan_m=config.GLOBAL_OFF_PATH_REPLAN_M,
        )

        print("\n🟢 CartMate System Ready! Waiting for Waypoints...")
        print("🌐 Open http://10.104.67.204:8080 in your Mac browser to view the 2D Live HUD!")
        print("🔊 [ULTRASONIC] Four front-mounted sensors (F, B, L, R): communication health & 20cm obstacle guard active.\n")

        current_waypoint_index = 0
        last_processed_order = None
        last_seen_order_id = None
        us_health_announced = False
        cancel_handled = False
        last_loop_time = time.time()

        last_wp_idx = -1
        last_map_render_time = 0.0
        last_lidar_warn_time = 0.0
        last_us_warn_time = 0.0
        last_readiness_warn_time = 0.0
        cart_id = "CART_01"
        current_order_id = "WAITING_FOR_APP"

        # 9. Opt-In Non-Actuating Shadow Evaluation Worker (disabled by default)
        shadow_worker = create_and_start_shadow_worker(
            obstacle_detector=obstacle_detector,
            shutdown_event=emergency_stop_shutdown,
            is_estop_active=is_emergency_stop_active,
        )

        while True:
            now = time.time()
            dt = max(0.01, min(now - last_loop_time, 0.5))
            last_loop_time = now

            waypoints = mqtt_node.get_waypoints()

            # A genuinely new order clears the previous navigation cancellation.
            if waypoints:
                incoming_payload = mqtt_node.raw_payload
                incoming_order_id = (
                    incoming_payload.get("order_id", "ORD_0001")
                    if incoming_payload else "ORD_0001"
                )
                if incoming_order_id != last_processed_order:
                    reset_navigation_cancel()
                    cancel_handled = False

            # Read immutable 360° RPLiDAR scan record with sequence number & monotonic age
            scan_record = obstacle_detector.get_latest_scan_record()
            if scan_record is not None:
                scan = list(scan_record.raw_points)
                scan_seq = scan_record.sequence_number
                scan_ts_mono = scan_record.timestamp_monotonic
                scan_age_s = max(0.0, time.monotonic() - scan_ts_mono)
            else:
                scan = obstacle_detector.get_latest_scan()
                scan_seq = None
                scan_ts_mono = None
                scan_age_s = None

            cart_pose = {"x": cart_x, "y": cart_y, "theta": cart_theta}

            # Update 2D LiDAR map points
            if scan:
                lidar_mapper.update_scan(scan, cart_pose)
            elif now - last_lidar_warn_time > 3.0:
                print("⚠️ [LiDAR] Waiting for synchronized 360° scan data from RPLiDAR...")
                last_lidar_warn_time = now

            front_obs = obstacle_detector.assess_front_obstacle(scan)
            is_blocked = front_obs["is_blocked"]
            min_dist = front_obs["min_dist_m"] if front_obs["min_dist_m"] is not None else 0.0

            # 🛡️ Dual-Sensor Safety: Ingest ultrasonic sensor telemetry from Arduino
            # All four sensors are physically front-mounted:
            # F = Left Front, B = Left Corner, L = Right Front, R = Right Corner
            us_data = arduino.get_ultrasonic_distances(max_age_s=1.0)
            us_health = classify_ultrasonic_telemetry(us_data)

            if us_health["front_obstacle_detected"] and us_health["min_valid_front_m"] is not None:
                is_blocked = True
                min_dist = (
                    us_health["min_valid_front_m"]
                    if min_dist == 0.0
                    else min(min_dist, us_health["min_valid_front_m"])
                )

            # Clear operator-visible ultrasonic health & obstacle logging (rate-limited)
            if us_health["is_fresh"] and us_health["sensors_healthy"]:
                if not us_health_announced:
                    us_health_announced = True
                    print(f"✅ [ULTRASONIC] {format_ultrasonic_status(us_data, us_health)}")
                elif us_health["front_obstacle_detected"] and (now - last_us_warn_time > 2.0):
                    last_us_warn_time = now
                    print(f"🛑 [ULTRASONIC] {format_ultrasonic_status(us_data, us_health)}")
            else:
                if us_health_announced:
                    us_health_announced = False
                if now - last_us_warn_time > 5.0:
                    last_us_warn_time = now
                    print(
                        f"⚠️ [ULTRASONIC] {format_ultrasonic_status(us_data, us_health)} "
                        f"({us_health['reason']})"
                    )

            current_action = "IDLE"
            dist_to_target = 0.0
            angle_err = 0.0
            is_moving = False

            if is_emergency_stop_active():
                acceptance_recorder.finalize(
                    final_state="EMERGENCY_STOP",
                    stop_reason="Emergency stop activated",
                    final_pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
                )
                mqtt_node.clear_waypoints()
                waypoints = []
                current_waypoint_index = 0
                last_seen_order_id = None
                current_action = "EMERGENCY_STOP"
                current_order_id = "EMERGENCY_STOP"
                cart_id = "CART_01"
                dist_to_target = 0.0
                angle_err = 0.0

            elif is_navigation_cancelled():
                if not cancel_handled:
                    print("⛔ [Cancel] Navigation cancelled by user! Clearing all waypoints & stopping Cart.")
                    acceptance_recorder.finalize(
                        final_state="CANCELLED",
                        stop_reason="Navigation cancelled by user",
                        final_pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
                    )
                    arduino.send_command("REACHED")
                    mqtt_node.clear_waypoints()
                    waypoints = []
                    current_waypoint_index = 0
                    last_seen_order_id = None
                    cancel_handled = True
                current_action = "CANCELLED"
                current_order_id = "CANCELLED"
                cart_id = "CART_01"
                dist_to_target = 0.0
                angle_err = 0.0
            elif waypoints:
                raw_payload = mqtt_node.raw_payload
                current_order_id = raw_payload.get("order_id", "ORD_0001") if raw_payload else "ORD_0001"
                cart_id = raw_payload.get("cart_id", "CART_01") if raw_payload else "CART_01"

                # Start acceptance log ONCE when a new order arrives
                if current_order_id != last_seen_order_id:
                    last_seen_order_id = current_order_id
                    first_wp = waypoints[0]
                    acceptance_recorder.start_order(
                        order_id=current_order_id,
                        cart_id=cart_id,
                        shelf_id=first_wp.get("shelf_id", "TARGET"),
                        target_x=first_wp["target_x"],
                        target_y=first_wp["target_y"],
                        initial_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
                        turn_plan={
                            "turn_direction": first_wp.get("turn_direction"),
                            "turn_angle": first_wp.get("turn_angle"),
                            "turn_sequence_position": first_wp.get("turn_sequence_position"),
                            "forward_distance_m": first_wp.get("forward_distance_m"),
                            "lateral_distance_m": first_wp.get("lateral_distance_m"),
                        },
                    )
                    print(f"🔊 [ORDER {current_order_id}] {format_ultrasonic_status(us_data, us_health)}")

                # 🛡️ Navigation Startup Readiness Barrier:
                # Require fresh, synchronized LiDAR scan with either full 360° completeness
                # OR valid forward-sector readiness (so side metal support bars and rear
                # Raspberry Pi blind spots do not block straight-forward evaluation; strict
                # 10.0° forward coverage and full swept-path turning coverage are enforced
                # inside NavigationController) AND fresh, healthy ultrasonic communication.
                # Valid fresh NO_ECHO (250cm) is healthy (no obstacle within range) and does NOT block startup.
                scan_comp = obstacle_detector.assess_scan_completeness(scan)
                fwd_half_ang = getattr(
                    nav_controller, "straight_forward_coverage_half_angle_deg", 60.0
                )
                fwd_ready = (
                    obstacle_detector.assess_forward_scan_readiness(
                        scan,
                        forward_half_angle_deg=fwd_half_ang,
                        require_front_sector=True,
                    )
                    if fwd_half_ang is not None
                    else {"is_ready": False, "forward_point_count": 0, "forward_span_deg": 0.0, "max_forward_gap_deg": 360.0, "reasons": ["disabled"]}
                )
                lidar_active = bool(obstacle_detector.is_scanning_active(max_stale_sec=1.5))
                lidar_sync = bool(getattr(obstacle_detector, "is_synchronized", True))
                lidar_ready = bool((scan_comp["is_complete"] or fwd_ready["is_ready"]) and lidar_active and lidar_sync)
                us_ready = bool(us_health["is_fresh"] and us_health["sensors_healthy"])

                if not (lidar_ready and us_ready):
                    if us_health["front_obstacle_detected"]:
                        current_action = "OBSTACLE_BLOCKED"
                    elif us_health.get("health_status") == "ARDUINO_DISCONNECTED":
                        current_action = "ULTRASONIC_DISCONNECTED"
                    elif us_health.get("health_status") == "SENSOR_FAULT":
                        current_action = "ULTRASONIC_SENSOR_FAULT"
                    else:
                        current_action = "WAITING_FOR_SENSORS"
                    if nav_controller.command_in_progress not in ("IDLE", "STOP", "REACHED"):
                        arduino.send_command("STOP")
                        nav_controller.command_in_progress = "STOP"

                    reasons = []
                    if not lidar_ready:
                        reasons.append(
                            f"RPLiDAR not ready (active={lidar_active}, sync={lidar_sync}, "
                            f"pts={scan_comp['valid_point_count']}, span={scan_comp['angular_span_deg']}deg, "
                            f"gap={scan_comp['max_circular_gap_deg']}deg, reasons={scan_comp['reasons']}, "
                            f"fwd_ready={fwd_ready['is_ready']}, fwd_pts={fwd_ready['forward_point_count']}, "
                            f"fwd_span={fwd_ready['forward_span_deg']}deg, fwd_gap={fwd_ready['max_forward_gap_deg']}deg, "
                            f"fwd_reasons={fwd_ready['reasons']}, "
                            f"last_err={getattr(obstacle_detector, 'last_stream_error', None)})"
                        )
                    if not us_ready:
                        reasons.append(
                            f"{format_ultrasonic_status(us_data, us_health)} ({us_health['reason']})"
                        )
                    block_reason = "; ".join(reasons)

                    if now - last_readiness_warn_time > 1.5:
                        last_readiness_warn_time = now
                        print(f"⚠️ [STARTUP READINESS] State={current_action} | Movement blocked: {block_reason}. Cart held stationary.")

                    if current_waypoint_index < len(waypoints):
                        target_wp = waypoints[current_waypoint_index]
                        dist_to_target = math.hypot(target_wp['target_x'] - cart_x, target_wp['target_y'] - cart_y)

                    acceptance_recorder.record_cycle(
                        selected_action=current_action,
                        motor_command="STOP",
                        ack=None,
                        ack_valid=False,
                        physical_movement_detected=False,
                        delta_moved_m=0.0,
                        pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
                        dist_to_target_m=dist_to_target,
                        lidar_health={
                            "is_fresh": lidar_active,
                            "is_synchronized": lidar_sync,
                            "is_complete": scan_comp["is_complete"],
                            "scan_seq": scan_seq,
                            "scan_age_s": scan_age_s,
                            "valid_points": scan_comp["valid_point_count"],
                            "angular_span_deg": scan_comp["angular_span_deg"],
                            "max_gap_deg": scan_comp["max_circular_gap_deg"],
                            "last_stream_error": getattr(obstacle_detector, "last_stream_error", None),
                        },
                        ultrasonic_health={
                            "is_fresh": us_health["is_fresh"],
                            "health_status": us_health["health_status"],
                            "obstacle_status": us_health["obstacle_status"],
                            "channel_status": us_health["channel_status"],
                            "raw_cm": {k: us_data.get(k) for k in ("F", "B", "L", "R")},
                            "fault_channels": us_health["fault_channels"],
                            "disconnected_channels": us_health["disconnected_channels"],
                            "min_valid_front_cm": us_health["min_valid_front_cm"],
                            "front_obstacle_detected": us_health["front_obstacle_detected"],
                        },
                        stop_reason=block_reason,
                    )

                elif current_waypoint_index < len(waypoints):
                    (
                        current_waypoint_index,
                        last_processed_order,
                        last_wp_idx,
                        cart_x,
                        cart_y,
                        cart_theta,
                        transition_event,
                    ) = handle_order_and_waypoint_transition(
                        current_order_id=current_order_id,
                        last_processed_order=last_processed_order,
                        current_waypoint_index=current_waypoint_index,
                        last_wp_idx=last_wp_idx,
                        waypoints=waypoints,
                        now=now,
                        lidar_tracker=lidar_tracker,
                        shelf_verifier=shelf_verifier,
                        path_planner=path_planner,
                        lidar_mapper=lidar_mapper,
                        nav_controller=nav_controller,
                    )
                    if transition_event == "NEW_ORDER":
                        print(f"🚀 [NEW ORDER] Pose reset to (0.0m, 0.0m, 0.0°) for {current_order_id}. Entering heading-aligned navigation...")
                    elif transition_event == "NEXT_WAYPOINT":
                        print(f"🚀 [NEXT WAYPOINT] Reset target state for waypoint {current_waypoint_index + 1}...")

                    target_wp = waypoints[current_waypoint_index]
                    target_x = target_wp['target_x']
                    target_y = target_wp['target_y']
                    shelf_id = target_wp.get('shelf_id', 'TARGET')

                    # 🎯 Immutable MQTT Navigation Target + Separate Non-Authoritative LiDAR Shelf Hint (P2)
                    # Active navigation ALWAYS targets the original MQTT destination; LiDAR cluster
                    # centroids are kept strictly as a separate non-authoritative hint.
                    eff_target_x, eff_target_y, shelf_hint = resolve_navigation_target_and_shelf_hint(
                        target_x=target_x,
                        target_y=target_y,
                        shelf_id=shelf_id,
                        lidar_mapper=lidar_mapper,
                        nav_controller=nav_controller,
                    )

                    # =========================================================
                    # 🎯 Real-Time Closed-Loop Navigation Decision & Steering
                    # =========================================================
                    cmd, current_action, diag = nav_controller.compute_step(
                        scan=scan,
                        us_data=us_data,
                        target_x=eff_target_x,
                        target_y=eff_target_y,
                        is_emergency_stop=is_emergency_stop_active(),
                        is_cancelled=is_navigation_cancelled(),
                        now=now,
                        scan_sequence=scan_seq,
                        scan_age_s=scan_age_s,
                        scan_timestamp_monotonic=scan_ts_mono,
                    )
                    dist_to_target = diag["dist_to_target"]
                    angle_err = diag["angle_err_deg"]
                    is_blocked = diag["is_blocked"]
                    min_dist = diag["min_dist_m"]
                    has_long_uncertainty = diag["has_long_uncertainty"]

                    # Final safety check immediately before sending a command.
                    if is_emergency_stop_active():
                        cmd = "EMERGENCY_STOP"
                        current_action = "EMERGENCY_STOP"

                    # Send command to Arduino
                    ack = arduino.send_command(cmd)

                    # 🛡️ Closed-Loop Exact Command ACK & Deduplicated Odometry Update
                    delta_moved, is_moving, pose = nav_controller.update_odometry(
                        scan=scan, cmd=cmd, ack=ack, dt=dt, scan_sequence=scan_seq
                    )
                    cart_x = pose["x"]
                    cart_y = pose["y"]
                    cart_theta = pose["theta"]
                    nav_controller.refresh_post_odometry_diagnostics(diag)
                    dist_to_target = diag["dist_to_target"]
                    angle_err = diag["angle_err_deg"]
                    has_long_uncertainty = diag["has_long_uncertainty"]

                    # Fail-closed immediate STOP dispatch if consecutive ACK timeouts latched ARDUINO_COMM_FAULT
                    cmd, current_action, ack = enforce_post_odometry_comm_fault(
                        nav_controller=nav_controller,
                        arduino=arduino,
                        cmd=cmd,
                        current_action=current_action,
                        ack=ack,
                        diag=diag,
                    )

                    # Zero-lag arrival stop: if this moving step just crossed into `reach_tolerance`
                    # on the FINAL leg (never prematurely during LEG_X or CORNER_TURN!) under reliable
                    # localization, send `REACHED` on this exact cycle instead of coasting an extra
                    # loop tick past the target distance!
                    on_final_leg = bool(
                        not hasattr(nav_controller, "is_on_final_leg")
                        or nav_controller.is_on_final_leg()
                    )
                    if (
                        cmd in ("MOVE_FORWARD", "TURN_LEFT", "TURN_RIGHT", "MOVE_BACKWARD")
                        and on_final_leg
                        and not diag.get("mission_aborted")
                        and not diag.get("comm_fault_triggered")
                        and not has_long_uncertainty
                        and not is_emergency_stop_active()
                        and dist_to_target <= nav_controller.reach_tolerance
                    ):
                        nav_controller.arrival_reached = True
                        nav_controller.command_in_progress = "REACHED"
                        nav_controller.obstacle_state = "IDLE"
                        nav_controller.active_bypass_lane_offset_m = None
                        nav_controller.temporary_bypass_waypoint = None
                        nav_controller.frozen_target_x = float(diag.get("target_x", eff_target_x))
                        nav_controller.frozen_target_y = float(diag.get("target_y", eff_target_y))
                        ack = arduino.send_command("REACHED")
                        cmd = "REACHED"
                        current_action = "TARGET_REACHED"
                        diag["cmd"] = "REACHED"
                        diag["action"] = "TARGET_REACHED"

                    # Rich, low-overhead per-cycle diagnostics (distinguishes ACK vs physical movement)
                    print(
                        format_navigation_diagnostics(
                            wp_index=current_waypoint_index,
                            total_waypoints=len(waypoints),
                            shelf_id=shelf_id,
                            confirmed=bool(shelf_hint.get("confirmed")),
                            eff_target_x=eff_target_x,
                            eff_target_y=eff_target_y,
                            cmd=cmd,
                            current_action=current_action,
                            ack=ack,
                            diag=diag,
                            scan_pts=len(scan) if scan else 0,
                            delta_moved=delta_moved,
                            is_moving=bool(is_moving),
                            shelf_hint=shelf_hint,
                        )
                    )

                    acceptance_recorder.record_cycle(
                        selected_action=current_action,
                        motor_command=cmd,
                        ack=ack,
                        ack_valid=bool(nav_controller.last_cmd_ack_valid),
                        physical_movement_detected=bool(is_moving),
                        delta_moved_m=float(delta_moved),
                        pose=pose,
                        dist_to_target_m=dist_to_target,
                        lidar_health={
                            "is_fresh": lidar_active,
                            "is_synchronized": diag.get("lidar_synchronized", lidar_sync),
                            "is_complete": diag.get("scan_valid"),
                            "scan_seq": scan_seq,
                            "scan_age_s": scan_age_s,
                            "points": len(scan) if scan else 0,
                            "coverage_status": diag.get("coverage_status"),
                            "coverage_max_gap_deg": diag.get("coverage_max_gap_deg"),
                            "last_match_valid": diag.get("last_match_valid"),
                            "last_match_inliers": diag.get("last_match_inliers"),
                        },
                        ultrasonic_health={
                            "is_fresh": diag.get("ultrasonic_fresh"),
                            "health_status": diag.get("ultrasonic_health"),
                            "obstacle_status": diag.get("ultrasonic_obstacle_status"),
                            "channel_status": diag.get("ultrasonic_channels"),
                            "raw_cm": {k: us_data.get(k) for k in ("F", "B", "L", "R")},
                            "fault_channels": diag.get("ultrasonic_fault_channels"),
                            "disconnected_channels": diag.get("ultrasonic_disconnected_channels"),
                            "min_valid_front_cm": diag.get("ultrasonic_min_valid_cm"),
                            "front_obstacle_detected": diag.get("ultrasonic_blocked"),
                        },
                        stop_reason=(
                            diag.get("abort_reason")
                            if diag.get("mission_aborted")
                            else (diag.get("obstacle_reason") if cmd in ("STOP", "EMERGENCY_STOP") else "")
                        ),
                        active_leg_phase=diag.get("active_leg_phase"),
                    )
                    if diag.get("mission_aborted"):
                        acceptance_recorder.finalize(
                            final_state=str(diag.get("mission_abort_action") or "MISSION_ABORTED"),
                            stop_reason=str(diag.get("abort_reason") or ""),
                            final_pose=pose,
                        )
                    elif cmd == "REACHED":
                        acceptance_recorder.finalize(
                            final_state="TARGET_REACHED",
                            stop_reason="Within target reach tolerance",
                            final_pose=pose,
                        )

                    if cmd == "REACHED":
                        section_num = target_wp.get('section', 1)
                        target_items = target_wp.get('items', [])
                        print(f"✅ [REACHED GOAL] Arrived at target: ({eff_target_x:.2f}m, {eff_target_y:.2f}m) / Shelf: {shelf_id}!")

                        if target_items:
                            # 📸 1. Update Live Web HUD status to Product Inspection
                            visualizer.update_telemetry(
                                order_id=current_order_id,
                                cart_id=cart_id,
                                cart_pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
                                lidar_points=snapshot["world_points"] if 'snapshot' in locals() and snapshot else [],
                                waypoints=waypoints if waypoints else [],
                                active_waypoint_index=current_waypoint_index,
                                current_action=f"CAMERA_DETECTING_PRODUCT ({shelf_id} - Sec {section_num})",
                                distance_to_target=0.0,
                                angle_error=0.0,
                                is_blocked=False,
                                min_obstacle_dist=min_dist
                            )

                            # 📸 2. Trigger Raspberry Pi Camera Product & QR Detection
                            det_summary = product_detector.inspect_shelf_and_section(
                                shelf_id=shelf_id,
                                section=section_num,
                                target_items=target_items,
                                duration_sec=2.5
                            )

                            # 🦾 3. When OpenCV / Camera verifies product, signal ESP32 to PICK!
                            arm_picked = False
                            if det_summary["target_matched"] or det_summary["detected_products"]:
                                # Determine matched product name
                                target_product = target_items[0] if target_items else "product"
                                if det_summary["detected_products"]:
                                    target_product = det_summary["detected_products"][0]["class"]

                                # Update HUD visualizer display for active pick action
                                visualizer.update_telemetry(
                                    order_id=current_order_id,
                                    cart_id=cart_id,
                                    cart_pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
                                    lidar_points=snapshot["world_points"] if 'snapshot' in locals() and snapshot else [],
                                    waypoints=waypoints if waypoints else [],
                                    active_waypoint_index=current_waypoint_index,
                                    current_action=f"ROBOTIC_ARM_PICKING ({target_product})",
                                    distance_to_target=0.0,
                                    angle_error=0.0,
                                    is_blocked=False,
                                    min_obstacle_dist=min_dist
                                )

                                # Send PICK signal to ESP32 Robotic Arm Controller
                                arm_res = esp32_arm.send_pick_command(
                                    product_name=target_product,
                                    shelf_id=shelf_id,
                                    section=section_num
                                )
                                arm_picked = arm_res.get("success", False)
                            else:
                                print(f"⚠️ [Product Verification] Target product not confirmed on {shelf_id}. Skipping Arm Pick.")

                            # 📡 4. Publish Verification Status to Mobile App via MQTT
                            if mqtt_node and hasattr(mqtt_node, "client") and mqtt_node.client:
                                try:
                                    status_topic = f"cartmate/cart/{cart_id}/status"
                                    status_payload = json.dumps({
                                        "order_id": current_order_id,
                                        "cart_id": cart_id,
                                        "state": "picked" if (det_summary["target_matched"] or arm_picked) else "picking",
                                        "shelf_id": shelf_id,
                                        "section": section_num,
                                        "items": target_items,
                                        "arm_status": "picked" if arm_picked else "skipped",
                                        "detected": det_summary["detected_products"],
                                        "qr_verified": det_summary["verified_qr_codes"],
                                        "timestamp": time.time()
                                    })
                                    mqtt_node.client.publish(status_topic, status_payload)
                                    print(f"📡 [MQTT Status Published] -> {status_topic} (State: {'picked' if arm_picked else 'picking'})")
                                except Exception as e:
                                    print(f"⚠️ Error publishing MQTT status: {e}")
                        else:
                            # Basic autonomous navigation mode (no camera, YOLO, QR, or arm)
                            print(f"🏁 [BASIC NAVIGATION COMPLETE] Target reached at ({eff_target_x:.2f}m, {eff_target_y:.2f}m). Motors halted.")
                            if mqtt_node and hasattr(mqtt_node, "client") and mqtt_node.client:
                                try:
                                    status_topic = f"cartmate/cart/{cart_id}/status"
                                    status_payload = json.dumps({
                                        "order_id": current_order_id,
                                        "cart_id": cart_id,
                                        "state": "reached",
                                        "target_x": eff_target_x,
                                        "target_y": eff_target_y,
                                        "shelf_id": shelf_id,
                                        "timestamp": time.time()
                                    })
                                    mqtt_node.client.publish(status_topic, status_payload)
                                    print(f"📡 [MQTT Status Published] -> {status_topic} (State: reached)")
                                except Exception as e:
                                    print(f"⚠️ Error publishing MQTT status: {e}")

                        current_waypoint_index += 1
                else:
                    current_action = "ALL_GOALS_REACHED"
            else:
                last_seen_order_id = None
                current_order_id = "WAITING_FOR_APP"
                cart_id = "CART_01"
                current_action = "WAITING_FOR_WAYPOINTS"

            # Update Web Visualizer Telemetry continuously
            snapshot = lidar_mapper.get_snapshot()
            visualizer.update_telemetry(
                order_id=current_order_id,
                cart_id=cart_id,
                cart_pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
                lidar_points=snapshot["world_points"],
                waypoints=waypoints if waypoints else [],
                active_waypoint_index=current_waypoint_index,
                current_action=current_action,
                distance_to_target=dist_to_target,
                angle_error=angle_err,
                is_blocked=is_blocked,
                min_obstacle_dist=min_dist
            )

            # Save Hi-Res Map Image only while stationary/arrived (rate-limited to every 2 seconds)
            last_map_render_time = maybe_save_map_image(
                lidar_mapper=lidar_mapper,
                now=now,
                last_map_render_time=last_map_render_time,
                cart_pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
                waypoints=waypoints,
                active_idx=current_waypoint_index,
                current_action=current_action,
                nav_controller=nav_controller,
                is_moving=bool(is_moving),
                estop_active=bool(is_emergency_stop_active()),
                file_path="map.png",
            )

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\n🛑 Shutting down Engine...")
    finally:
        acceptance_recorder.finalize(
            final_state="SHUTDOWN",
            stop_reason="Engine shutdown",
            final_pose={"x": cart_x, "y": cart_y, "theta": cart_theta},
        )
        shutdown_main_resources(
            emergency_stop_shutdown=emergency_stop_shutdown,
            emergency_stop_thread=emergency_stop_thread,
            terminal_emergency_thread=terminal_emergency_thread,
            arduino=arduino,
            arduino_connected=arduino_connected,
            shadow_worker=shadow_worker,
            obstacle_detector=obstacle_detector,
            mqtt_node=mqtt_node,
            visualizer=visualizer,
            product_detector=product_detector,
            esp32_arm=esp32_arm,
            cleanup_done=cleanup_done,
        )
        shadow_worker = None

if __name__ == "__main__":
    main()