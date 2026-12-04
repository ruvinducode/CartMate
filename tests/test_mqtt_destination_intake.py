"""
Offline Unit Tests for CartMate Stage C MQTT Destination Intake & Hardening.
============================================================================
Strictly offline: uses an in-memory mock MQTT client and synthetic message objects.
Never connects to a network broker, opens serial ports, or triggers motor movement.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import threading
import unittest
from typing import Any, Optional

from communication.mqtt_client import CartMateMQTTClient


@dataclass
class FakeMQTTMessage:
    payload: bytes
    topic: str = "cartmate/navigation/target"
    retain: bool = False
    qos: int = 1


class FakePahoClient:
    def __init__(self, *, fail_connect: bool = False) -> None:
        self.on_connect = None
        self.on_disconnect = None
        self.on_message = None
        self.fail_connect = fail_connect
        self.subscribed = []
        self.loop_started = False
        self.loop_stopped = False
        self.disconnected = False
        self.async_connected = False
        self.reconnect_delays = None

    def reconnect_delay_set(self, min_delay: int = 1, max_delay: int = 30) -> None:
        self.reconnect_delays = (min_delay, max_delay)

    def connect(self, host: str, port: int, keepalive: int = 60) -> int:
        if self.fail_connect:
            raise OSError("Simulated broker unreachable")
        return 0

    def connect_async(self, host: str, port: int, keepalive: int = 60) -> None:
        self.async_connected = True

    def loop_start(self) -> None:
        self.loop_started = True

    def loop_stop(self) -> None:
        self.loop_stopped = True

    def disconnect(self) -> None:
        self.disconnected = True

    def subscribe(self, topic: str, qos: int = 0) -> None:
        self.subscribed.append((topic, qos))


def _make_valid_payload(
    *,
    order_id: str = "ORD_1001",
    cart_id: str = "CART_01",
    shelf_id: str = "SHELF_A",
    x: Any = 2.0,
    y: Any = 0.0,
    section: Any = 1,
    items: Optional[list] = None,
    product_id: str = "PROD_01",
) -> bytes:
    data = {
        "order_id": order_id,
        "cart_id": cart_id,
        "waypoints": [
            {
                "shelf_id": shelf_id,
                "product_id": product_id,
                "section": section,
                "x": x,
                "y": y,
                "orientation_theta": 0.0,
                "items": ["Cube"] if items is None else items,
            }
        ],
    }
    return json.dumps(data).encode("utf-8")


class TestMQTTDestinationIntake(unittest.TestCase):
    def setUp(self) -> None:
        self.fake_paho = FakePahoClient()
        self.client = CartMateMQTTClient(
            broker_ip="127.0.0.1",
            port=1883,
            mqtt_client=self.fake_paho,
        )

    def test_valid_order_parsed_and_preserves_product_and_shelf_metadata(self) -> None:
        msg = FakeMQTTMessage(payload=_make_valid_payload(order_id="ORD_A1", shelf_id="SHELF_A", x=2.0, y=0.0))
        self.client._on_message(self.fake_paho, None, msg)

        wps, raw = self.client.get_order_snapshot()
        self.assertEqual(len(wps), 1)
        self.assertIsNotNone(raw)
        self.assertEqual(raw["order_id"], "ORD_A1")
        self.assertEqual(raw["cart_id"], "CART_01")
        wp = wps[0]
        self.assertEqual(wp["shelf_id"], "SHELF_A")
        self.assertEqual(wp["product_id"], "PROD_01")
        self.assertEqual(wp["section"], 1)
        self.assertEqual(wp["items"], ["Cube"])
        self.assertAlmostEqual(wp["target_x"], 2.0)
        self.assertAlmostEqual(wp["target_y"], 0.0)
        self.assertEqual(wp["units"], "meters")
        self.assertEqual(wp["coordinate_frame"], "store_map_m")

    def test_retained_message_rejected_safely(self) -> None:
        msg = FakeMQTTMessage(payload=_make_valid_payload(order_id="ORD_RET"), retain=True)
        self.client._on_message(self.fake_paho, None, msg)

        self.assertEqual(self.client.get_waypoints(), [])
        self.assertIsNone(self.client.raw_payload)
        self.assertEqual(self.client.last_rejection["reason"], "retained_message_rejected")

    def test_duplicate_order_id_rejected_even_after_completion(self) -> None:
        msg = FakeMQTTMessage(payload=_make_valid_payload(order_id="ORD_DUP"))
        self.client._on_message(self.fake_paho, None, msg)
        self.assertEqual(len(self.client.get_waypoints()), 1)

        # Duplicate while active -> rejected
        self.client._on_message(self.fake_paho, None, msg)
        self.assertEqual(self.client.last_rejection["reason"], "duplicate_order_id")
        self.assertEqual(self.client.stats["accepted_count"], 1)

        # Complete order and re-send same order_id -> still rejected as duplicate
        self.client.mark_order_completed("ORD_DUP")
        self.assertEqual(self.client.get_waypoints(), [])
        self.client._on_message(self.fake_paho, None, msg)
        self.assertEqual(self.client.get_waypoints(), [])
        self.assertEqual(self.client.last_rejection["reason"], "duplicate_order_id")

    def test_active_job_not_overwritten_by_new_order_mid_mission(self) -> None:
        msg1 = FakeMQTTMessage(payload=_make_valid_payload(order_id="ORD_1", x=2.0, y=0.0))
        msg2 = FakeMQTTMessage(payload=_make_valid_payload(order_id="ORD_2", x=4.0, y=1.0))

        self.client._on_message(self.fake_paho, None, msg1)
        self.client._on_message(self.fake_paho, None, msg2)

        self.assertEqual(self.client.last_rejection["reason"], "active_job_in_progress")
        self.assertEqual(self.client.active_order_id, "ORD_1")
        self.assertAlmostEqual(self.client.get_waypoints()[0]["target_x"], 2.0)

        # Once ORD_1 completes, ORD_2 is accepted cleanly
        self.client.mark_order_completed("ORD_1")
        self.client._on_message(self.fake_paho, None, msg2)
        self.assertEqual(self.client.active_order_id, "ORD_2")
        self.assertAlmostEqual(self.client.get_waypoints()[0]["target_x"], 4.0)

    def test_cart_id_mismatch_rejected(self) -> None:
        msg = FakeMQTTMessage(payload=_make_valid_payload(order_id="ORD_OTHER", cart_id="CART_99"))
        self.client._on_message(self.fake_paho, None, msg)

        self.assertEqual(self.client.get_waypoints(), [])
        self.assertEqual(self.client.last_rejection["reason"], "cart_id_mismatch")

    def test_invalid_or_missing_coordinates_and_malformed_payloads_rejected(self) -> None:
        bad_payloads = [
            (b"not-json", "invalid_json"),
            (b"[1, 2, 3]", "invalid_payload_type"),
            (json.dumps({"order_id": "", "waypoints": [{"x": 1.0, "y": 0.0}]}).encode(), "invalid_order_id"),
            (json.dumps({"order_id": "O1", "waypoints": []}).encode(), "empty_or_invalid_waypoints"),
            (json.dumps({"order_id": "O2", "waypoints": [{"shelf_id": "A"}]}).encode(), "missing_coordinates"),
            (json.dumps({"order_id": "O3", "waypoints": [{"shelf_id": "A", "x": "2.0", "y": 0.0}]}).encode(), "invalid_coordinates"),
            (json.dumps({"order_id": "O4", "waypoints": [{"shelf_id": "A", "x": True, "y": 0.0}]}).encode(), "invalid_coordinates"),
            (json.dumps({"order_id": "O5", "waypoints": [{"shelf_id": "A", "x": float("nan"), "y": 0.0}]}).encode(), "invalid_coordinates"),
            (json.dumps({"order_id": "O6", "waypoints": [{"shelf_id": "A", "x": float("inf"), "y": 0.0}]}).encode(), "invalid_coordinates"),
            (json.dumps({"order_id": "O7", "waypoints": [{"shelf_id": "A", "x": 999.0, "y": 0.0}]}).encode(), "coordinates_out_of_bounds"),
        ]
        for raw_bytes, expected_reason in bad_payloads:
            self.client._on_message(self.fake_paho, None, FakeMQTTMessage(payload=raw_bytes))
            self.assertEqual(self.client.get_waypoints(), [])
            self.assertEqual(
                self.client.last_rejection["reason"],
                expected_reason,
                f"Failed for payload {raw_bytes!r}",
            )

    def test_destination_rejected_when_localization_unavailable(self) -> None:
        loc_ready = False
        gated_client = CartMateMQTTClient(
            mqtt_client=self.fake_paho,
            is_localization_ready=lambda: loc_ready,
        )
        msg = FakeMQTTMessage(payload=_make_valid_payload(order_id="ORD_LOC"))
        gated_client._on_message(self.fake_paho, None, msg)
        self.assertEqual(gated_client.get_waypoints(), [])
        self.assertEqual(gated_client.last_rejection["reason"], "localization_unavailable")

        loc_ready = True
        gated_client._on_message(self.fake_paho, None, msg)
        self.assertEqual(len(gated_client.get_waypoints()), 1)

    def test_connect_disconnect_and_async_reconnect_fallback(self) -> None:
        self.assertTrue(self.client.start())
        self.client._on_connect(self.fake_paho, None, None, 0)
        self.assertTrue(self.client.is_connected)
        self.assertEqual(self.fake_paho.subscribed, [("cartmate/navigation/target", 1)])

        self.client._on_disconnect(self.fake_paho, None, 1)
        self.assertFalse(self.client.is_connected)
        self.client.stop()
        self.assertTrue(self.fake_paho.loop_stopped)
        self.assertTrue(self.fake_paho.disconnected)

        # Unreachable broker at startup falls back to connect_async + loop_start
        failing_paho = FakePahoClient(fail_connect=True)
        c2 = CartMateMQTTClient(mqtt_client=failing_paho)
        self.assertFalse(c2.start())
        self.assertTrue(failing_paho.async_connected)
        self.assertTrue(failing_paho.loop_started)

    def test_thread_safety_under_concurrent_reads_and_writes(self) -> None:
        errors = []

        def writer():
            for i in range(40):
                self.client.clear_waypoints()
                msg = FakeMQTTMessage(payload=_make_valid_payload(order_id=f"ORD_T{i}", x=1.5 + i * 0.01))
                self.client._on_message(self.fake_paho, None, msg)

        def reader():
            for _ in range(80):
                try:
                    wps, raw = self.client.get_order_snapshot()
                    if wps:
                        _ = wps[0]["target_x"]
                    if raw:
                        _ = raw["order_id"]
                except Exception as exc:
                    errors.append(exc)

        t1 = threading.Thread(target=writer)
        t2 = threading.Thread(target=reader)
        t1.start()
        t2.start()
        t1.join()
        t2.join()
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
