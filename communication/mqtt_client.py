from collections import OrderedDict
import json
import math
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import paho.mqtt.client as mqtt
from config import MQTT_BROKER_HOST, MQTT_BROKER_PORT, TOPIC_NAVIGATION_TARGET

DEFAULT_EXPECTED_CART_ID = "CART_01"
DEFAULT_MAX_COORDINATE_M = 50.0
MAX_SEEN_ORDER_HISTORY = 256


def _is_finite_number(value: Any) -> bool:
    """Returns True only for finite int/float values (explicitly excluding bool)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    return math.isfinite(float(value))


class CartMateMQTTClient:
    """
    Thread-safe, validated MQTT destination subscriber for CartMate Navigation & Control.

    Safety & Reliability Guarantees:
    1. Thread-safe state access via `self._lock` (`RLock`) across Paho network
       callbacks and the main navigation loop.
    2. Strict JSON payload, `order_id`, `cart_id`, and finite numeric `(x, y)`
       coordinate validation (never defaults missing/corrupt coordinates to 0.0).
    3. Retained-message rejection (`msg.retain == True`) so stale broker state
       cannot trigger unexpected motion on startup or reconnect.
    4. Duplicate `order_id` rejection so QoS redeliveries or repeated app clicks
       do not reset cart pose or duplicate navigation jobs.
    5. Active-job protection: refuses to overwrite an in-progress mission unless
       explicitly cleared/completed or `allow_preempt_active_order=True`.
    6. Optional `is_localization_ready` gate so destinations are rejected when
       required localization/position data is unavailable.
    7. Automatic reconnect backoff (`reconnect_delay_set`) and disconnect tracking.
    """

    def __init__(
        self,
        broker_ip: Optional[str] = None,
        port: Optional[int] = None,
        topic: Optional[str] = None,
        *,
        expected_cart_id: Optional[str] = DEFAULT_EXPECTED_CART_ID,
        reject_retained: bool = True,
        allow_preempt_active_order: bool = False,
        max_coordinate_m: float = DEFAULT_MAX_COORDINATE_M,
        is_localization_ready: Optional[Callable[[], bool]] = None,
        mqtt_client: Optional[ Any] = None,
    ):
        self.broker_ip = broker_ip if broker_ip is not None else MQTT_BROKER_HOST
        self.port = int(port if port is not None else MQTT_BROKER_PORT)
        self.topic = topic if topic is not None else TOPIC_NAVIGATION_TARGET
        self.expected_cart_id = expected_cart_id
        self.reject_retained = bool(reject_retained)
        self.allow_preempt_active_order = bool(allow_preempt_active_order)
        self.max_coordinate_m = float(max_coordinate_m)
        self.is_localization_ready = is_localization_ready

        self._lock = threading.RLock()
        self._raw_payload: Optional[Dict[str, Any]] = None
        self._navigation_waypoints: List[Dict[str, Any]] = []
        self._active_order_id: Optional[str] = None
        self._seen_order_ids: "OrderedDict[str, float]" = OrderedDict()
        self._last_rejection: Optional[Dict[str, Any]] = None
        self._accepted_count: int = 0
        self._rejected_count: int = 0
        self.is_connected: bool = False

        if mqtt_client is not None:
            self.client = mqtt_client
        elif hasattr(mqtt, "CallbackAPIVersion"):
            self.client = mqtt.Client(
                mqtt.CallbackAPIVersion.VERSION1,
                client_id="RaspberryPi5_CartMate",
            )
        else:
            self.client = mqtt.Client(client_id="RaspberryPi5_CartMate")

        if hasattr(self.client, "reconnect_delay_set"):
            try:
                self.client.reconnect_delay_set(min_delay=1, max_delay=30)
            except Exception:
                pass

        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message

    @property
    def raw_payload(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._raw_payload) if self._raw_payload is not None else None

    @raw_payload.setter
    def raw_payload(self, value: Optional[Dict[str, Any]]) -> None:
        with self._lock:
            self._raw_payload = dict(value) if isinstance(value, dict) else value

    @property
    def navigation_waypoints(self) -> List[Dict[str, Any]]:
        with self._lock:
            return [dict(wp) for wp in self._navigation_waypoints]

    @navigation_waypoints.setter
    def navigation_waypoints(self, value: List[Dict[str, Any]]) -> None:
        with self._lock:
            self._navigation_waypoints = [dict(wp) for wp in (value or [])]
            if not self._navigation_waypoints:
                self._active_order_id = None

    @property
    def active_order_id(self) -> Optional[str]:
        with self._lock:
            return self._active_order_id

    @property
    def last_rejection(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._last_rejection) if self._last_rejection is not None else None

    @property
    def stats(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "accepted_count": self._accepted_count,
                "rejected_count": self._rejected_count,
                "active_order_id": self._active_order_id,
                "seen_order_count": len(self._seen_order_ids),
                "is_connected": self.is_connected,
                "last_rejection": dict(self._last_rejection) if self._last_rejection else None,
            }

    def _record_rejection(self, reason: str, detail: str, order_id: Optional[str] = None) -> None:
        with self._lock:
            self._rejected_count += 1
            self._last_rejection = {
                "reason": reason,
                "detail": detail,
                "order_id": order_id,
                "timestamp_monotonic": time.monotonic(),
            }
        print(f"⚠️ [MQTT Rejected] ({reason}): {detail}")

    def _remember_order_id(self, order_id: str) -> None:
        self._seen_order_ids[order_id] = time.monotonic()
        while len(self._seen_order_ids) > MAX_SEEN_ORDER_HISTORY:
            self._seen_order_ids.popitem(last=False)

    def _validate_and_parse_waypoint(
        self,
        wp: Any,
        idx: int,
        root_payload: Optional[Dict[str, Any]] = None,
    ) -> Tuple[Optional[Dict[str, Any]], Optional[Tuple[str, str]]]:
        if not isinstance(wp, dict):
            return None, ("invalid_waypoint_type", f"Waypoint {idx} must be a JSON object/dict.")

        # Require explicit finite numeric x and y (or target_x and target_y).
        raw_x = wp["x"] if "x" in wp else wp.get("target_x")
        raw_y = wp["y"] if "y" in wp else wp.get("target_y")
        if raw_x is None or raw_y is None:
            return None, (
                "missing_coordinates",
                f"Waypoint {idx} is missing explicit numeric 'x'/'y' coordinates.",
            )
        if not (_is_finite_number(raw_x) and _is_finite_number(raw_y)):
            return None, (
                "invalid_coordinates",
                f"Waypoint {idx} has non-numeric or non-finite coordinates: x={raw_x!r}, y={raw_y!r}.",
            )

        target_x = float(raw_x)
        target_y = float(raw_y)
        if abs(target_x) > self.max_coordinate_m or abs(target_y) > self.max_coordinate_m:
            return None, (
                "coordinates_out_of_bounds",
                f"Waypoint {idx} coordinates ({target_x}, {target_y}) exceed +/-{self.max_coordinate_m}m bound.",
            )

        raw_theta = wp.get("orientation_theta", 0.0)
        if raw_theta is None:
            raw_theta = 0.0
        if not _is_finite_number(raw_theta):
            return None, (
                "invalid_orientation",
                f"Waypoint {idx} has invalid orientation_theta={raw_theta!r}.",
            )
        target_theta = float(raw_theta)

        raw_shelf = wp.get("shelf_id", "UNKNOWN")
        if not isinstance(raw_shelf, str) or not raw_shelf.strip():
            return None, ("invalid_shelf_id", f"Waypoint {idx} has invalid shelf_id={raw_shelf!r}.")
        shelf_id = raw_shelf.strip()

        raw_section = wp.get("section", 1)
        if isinstance(raw_section, bool) or not isinstance(raw_section, int) or raw_section < 1:
            return None, ("invalid_section", f"Waypoint {idx} has invalid section={raw_section!r}.")

        raw_items = wp.get("items", [])
        if raw_items is None:
            raw_items = []
        if not isinstance(raw_items, list) or any(not isinstance(it, str) for it in raw_items):
            return None, ("invalid_items", f"Waypoint {idx} 'items' must be a list of strings.")

        shelf_coords = wp.get("shelf_coords", {})
        if not isinstance(shelf_coords, dict):
            shelf_coords = {}
        section_coords = wp.get("section_coords", {})
        if not isinstance(section_coords, dict):
            section_coords = {}

        # Optional L-shaped / Manhattan turn & leg-distance metadata
        # Supports snake_case and camelCase across waypoint, section_coords, shelf_coords, and root payload.
        def _lookup_opt(*keys: str) -> Any:
            for src in (wp, section_coords, shelf_coords, root_payload if isinstance(root_payload, dict) else None):
                if isinstance(src, dict):
                    for k in keys:
                        if k in src and src[k] is not None:
                            return src[k]
            return None

        raw_turn_dir = _lookup_opt("turn_direction", "turnDirection")
        turn_direction: Optional[str] = None
        if raw_turn_dir is not None:
            if not isinstance(raw_turn_dir, str):
                return None, ("invalid_turn_direction", f"Waypoint {idx} has invalid turn_direction={raw_turn_dir!r}.")
            td_norm = raw_turn_dir.strip().upper()
            if td_norm in ("", "NONE", "STRAIGHT"):
                turn_direction = None
            elif td_norm in ("LEFT", "L", "TURN_LEFT", "LEFT_SIDE"):
                turn_direction = "LEFT"
            elif td_norm in ("RIGHT", "R", "TURN_RIGHT", "RIGHT_SIDE"):
                turn_direction = "RIGHT"
            else:
                return None, ("invalid_turn_direction", f"Waypoint {idx} turn_direction must be LEFT/RIGHT/NONE, got {raw_turn_dir!r}.")

        raw_turn_angle = _lookup_opt("turn_angle", "turnAngle")
        if raw_turn_angle is None:
            if turn_direction in ("LEFT", "RIGHT"):
                # Default turn angle when backend sends turn_angle=null (e.g. ORD_0230):
                # use orientation_theta if valid (15..180 deg), else 90.0 deg.
                turn_angle = abs(target_theta) if (15.0 <= abs(target_theta) <= 180.0) else 90.0
            else:
                turn_angle = 0.0
        else:
            if not _is_finite_number(raw_turn_angle):
                return None, ("invalid_turn_angle", f"Waypoint {idx} has invalid turn_angle={raw_turn_angle!r}.")
            turn_angle = float(raw_turn_angle)
            if turn_angle < 0.0 or turn_angle > 180.0:
                return None, ("invalid_turn_angle", f"Waypoint {idx} turn_angle={turn_angle} must be within [0, 180].")
            if turn_direction in ("LEFT", "RIGHT") and turn_angle <= 1.0:
                turn_angle = abs(target_theta) if (15.0 <= abs(target_theta) <= 180.0) else 90.0

        raw_turn_seq = _lookup_opt("turn_sequence_position", "turnSequencePosition")
        turn_sequence_position: Optional[str] = None
        if raw_turn_seq is not None:
            if not isinstance(raw_turn_seq, str):
                return None, ("invalid_turn_sequence", f"Waypoint {idx} has invalid turn_sequence_position={raw_turn_seq!r}.")
            ts_norm = raw_turn_seq.strip().upper()
            turn_sequence_position = ts_norm if ts_norm else None

        forward_distance_m: Optional[float] = None
        raw_fwd = _lookup_opt("forward_distance_m", "forwardDistanceM")
        if raw_fwd is not None:
            if not _is_finite_number(raw_fwd) or float(raw_fwd) < 0.0 or float(raw_fwd) > self.max_coordinate_m:
                return None, ("invalid_forward_distance", f"Waypoint {idx} has invalid forward_distance_m={raw_fwd!r}.")
            forward_distance_m = float(raw_fwd)

        lateral_distance_m: Optional[float] = None
        raw_lat = _lookup_opt("lateral_distance_m", "lateralDistanceM")
        if raw_lat is not None:
            if not _is_finite_number(raw_lat) or float(raw_lat) < 0.0 or float(raw_lat) > self.max_coordinate_m:
                return None, ("invalid_lateral_distance", f"Waypoint {idx} has invalid lateral_distance_m={raw_lat!r}.")
            lateral_distance_m = float(raw_lat)

        waypoint_data: Dict[str, Any] = {
            "step": idx,
            "shelf_id": shelf_id,
            "shelf_coords": dict(shelf_coords),
            "section": raw_section,
            "section_coords": dict(section_coords),
            "target_x": target_x,
            "target_y": target_y,
            "target_theta": target_theta,
            "turn_direction": turn_direction,
            "turn_angle": turn_angle,
            "turn_sequence_position": turn_sequence_position,
            "forward_distance_m": forward_distance_m,
            "lateral_distance_m": lateral_distance_m,
            "items": list(raw_items),
            "product_id": wp.get("product_id"),
            "item_details": wp.get("item_details"),
            "coordinate_frame": wp.get("coordinate_frame", "store_map_m"),
            "units": "meters",
        }
        return waypoint_data, None

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            with self._lock:
                self.is_connected = True
            print("\n==================================================")
            print("✅ [Raspberry Pi 5] Connected to MQTT Broker!")
            print(f"📡 Listening on topic: '{self.topic}'")
            print("==================================================\n")
            client.subscribe(self.topic, qos=1)
        else:
            with self._lock:
                self.is_connected = False
            print(f"❌ MQTT Connection failed with code {rc}")

    def _on_disconnect(self, client, userdata, rc):
        with self._lock:
            self.is_connected = False
        if rc != 0:
            print(f"⚠️ [MQTT] Unexpected broker disconnection (rc={rc}). Automatic reconnect active.")

    def _on_message(self, client, userdata, msg):
        if self.reject_retained and bool(getattr(msg, "retain", False)):
            self._record_rejection(
                "retained_message_rejected",
                "Ignoring retained MQTT message to prevent stale startup motion.",
            )
            return

        try:
            raw_bytes = msg.payload if isinstance(msg.payload, (bytes, bytearray)) else bytes(msg.payload)
            payload_str = raw_bytes.decode("utf-8")
            parsed = json.loads(payload_str)
        except Exception as exc:
            self._record_rejection("invalid_json", f"Error parsing MQTT payload: {exc}")
            return

        if not isinstance(parsed, dict):
            self._record_rejection("invalid_payload_type", "MQTT payload root must be a JSON object.")
            return

        raw_order_id = parsed.get("order_id", "ORD_0001")
        if not isinstance(raw_order_id, str) or not raw_order_id.strip():
            self._record_rejection("invalid_order_id", f"Invalid order_id: {raw_order_id!r}")
            return
        order_id = raw_order_id.strip()

        raw_cart_id = parsed.get("cart_id", self.expected_cart_id or DEFAULT_EXPECTED_CART_ID)
        if not isinstance(raw_cart_id, str) or not raw_cart_id.strip():
            self._record_rejection("invalid_cart_id", f"Invalid cart_id: {raw_cart_id!r}", order_id=order_id)
            return
        cart_id = raw_cart_id.strip()

        if self.expected_cart_id and cart_id != self.expected_cart_id:
            self._record_rejection(
                "cart_id_mismatch",
                f"Order {order_id} targets cart_id={cart_id!r}, expected {self.expected_cart_id!r}.",
                order_id=order_id,
            )
            return

        if self.is_localization_ready is not None:
            try:
                loc_ok = bool(self.is_localization_ready())
            except Exception:
                loc_ok = False
            if not loc_ok:
                self._record_rejection(
                    "localization_unavailable",
                    f"Order {order_id} rejected because required localization data is unavailable.",
                    order_id=order_id,
                )
                return

        waypoints_raw = parsed.get("waypoints")
        if not isinstance(waypoints_raw, list) or len(waypoints_raw) == 0:
            self._record_rejection(
                "empty_or_invalid_waypoints",
                f"Order {order_id} must contain a non-empty 'waypoints' list.",
                order_id=order_id,
            )
            return

        validated_waypoints: List[Dict[str, Any]] = []
        for idx, wp in enumerate(waypoints_raw, start=1):
            wp_data, err = self._validate_and_parse_waypoint(wp, idx, root_payload=parsed)
            if err is not None:
                self._record_rejection(err[0], err[1], order_id=order_id)
                return
            validated_waypoints.append(wp_data)

        with self._lock:
            if order_id == self._active_order_id or order_id in self._seen_order_ids:
                self._record_rejection(
                    "duplicate_order_id",
                    f"Duplicate order_id={order_id!r} ignored.",
                    order_id=order_id,
                )
                return

            if (
                self._navigation_waypoints
                and self._active_order_id is not None
                and not self.allow_preempt_active_order
            ):
                self._record_rejection(
                    "active_job_in_progress",
                    f"Cannot overwrite active order {self._active_order_id!r} with {order_id!r} mid-mission.",
                    order_id=order_id,
                )
                return

            sanitized_payload = dict(parsed)
            sanitized_payload["order_id"] = order_id
            sanitized_payload["cart_id"] = cart_id
            self._raw_payload = sanitized_payload
            self._navigation_waypoints = validated_waypoints
            self._active_order_id = order_id
            self._remember_order_id(order_id)
            self._accepted_count += 1

        print("\n==================================================")
        print(f"📦 NEW ORDER RECEIVED: {order_id} ({cart_id})")
        print("==================================================")
        for wp_data in validated_waypoints:
            items_str = ", ".join(wp_data["items"]) if wp_data["items"] else "None"
            print(f"📍 Goal {wp_data['step']}: Shelf {wp_data['shelf_id']} (Section {wp_data['section']})")
            print(
                f"   Coords -> X: {wp_data['target_x']}m | "
                f"Y: {wp_data['target_y']}m | Theta: {wp_data['target_theta']}°"
            )
            if wp_data.get("turn_direction"):
                print(
                    f"   Turn   -> {wp_data['turn_direction']} {wp_data.get('turn_angle', 90.0):.1f}° "
                    f"({wp_data.get('turn_sequence_position') or 'AFTER_X_BEFORE_Y'}) | "
                    f"Fwd={wp_data.get('forward_distance_m')}m Lat={wp_data.get('lateral_distance_m')}m"
                )
            print(f"   Items  -> [{items_str}]")
            print("--------------------------------------------------")
        print(f"🚀 Total Waypoints Processed: {len(validated_waypoints)}")
        print("Ready for RPLiDAR Navigation Dispatch!\n")

    def get_waypoints(self) -> List[Dict[str, Any]]:
        """Returns a thread-safe copy of the active validated waypoints list."""
        with self._lock:
            return [dict(wp) for wp in self._navigation_waypoints]

    def get_order_snapshot(self) -> Tuple[List[Dict[str, Any]], Optional[Dict[str, Any]]]:
        """Atomically returns `(waypoints_copy, raw_payload_copy)` under lock."""
        with self._lock:
            wps = [dict(wp) for wp in self._navigation_waypoints]
            payload = dict(self._raw_payload) if self._raw_payload is not None else None
            return wps, payload

    def mark_order_completed(self, order_id: Optional[str] = None) -> None:
        """Marks the current order completed and releases the active-job lock."""
        with self._lock:
            done_id = order_id or self._active_order_id
            if done_id:
                self._remember_order_id(done_id)
            self._navigation_waypoints = []
            self._raw_payload = None
            self._active_order_id = None

    def clear_waypoints(self) -> None:
        """Clears all loaded waypoints and active order (e.g. on E-stop or user cancel)."""
        with self._lock:
            self._navigation_waypoints = []
            self._raw_payload = None
            self._active_order_id = None

    def start(self) -> bool:
        print(f"🔄 Connecting to MQTT Broker at {self.broker_ip}:{self.port}...")
        try:
            self.client.connect(self.broker_ip, self.port, 60)
            self.client.loop_start()
            return True
        except Exception as e:
            print(f"❌ Connection Error: {e}")
            # Start background loop with connect_async if available so automatic reconnect works
            if hasattr(self.client, "connect_async"):
                try:
                    self.client.connect_async(self.broker_ip, self.port, 60)
                    self.client.loop_start()
                except Exception:
                    pass
            return False

    def stop(self) -> None:
        try:
            self.client.loop_stop()
        except Exception:
            pass
        try:
            self.client.disconnect()
        except Exception:
            pass
        with self._lock:
            self.is_connected = False
