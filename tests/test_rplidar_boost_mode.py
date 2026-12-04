#!/usr/bin/env python3
"""
CartMate — Focused Offline Unit & Replay Tests for RPLiDAR A1M8-R6 Boost Mode (0x84)
=====================================================================================
Covers all 14 required Boost mode verification scenarios strictly offline (zero
serial port access, zero motor actuation):

 1. Correct Boost descriptor (0x84, 132 B) and command configuration (a58205020000000020).
 2. Valid 132-byte ultra-capsule packet decoding across all VBS scale levels.
 3. Invalid checksum, sync nibble, length, and out-of-range start-angle rejection.
 4. Intra-packet 360->0 deg angle rollover.
 5. Inter-packet 360->0 deg angle rollover (prevents 092905 rev 12/17 merge bug).
 6. First-packet hardware sync_flag=1 behavior (subsequent packets sync_flag=0).
 7. Clean single-revolution segmentation through RPLidar -> ObstacleDetector.
 8. Prevention of merged or duplicated revolutions and large packet-drop jumps.
 9. Correct Boost provisional angle-offset handling (-6.5 deg applied ONCE, never twice).
10. Stale or corrupted scan rejection (fail-closed).
11. Bounded startup timeout and safe A1 DTR cleanup (zero A2 SET_PWM commands).
12. Forward-only coverage integration using Boost-format scans + 092905 CSV replay.
13. Full swept-path coverage remaining mandatory for turning maneuvers.
14. Backward-compatible Standard mode (0x81) operation.
"""

from __future__ import annotations

import csv
import math
import os
import struct
import sys
import time
import unittest
from collections import defaultdict
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import rplidar
from rplidar import (
    BOOST_PROVISIONAL_ANGLE_OFFSET_DEG,
    BOOST_SCAN_WORKING_MODE,
    EXPRESS_NOMINAL_QUALITY,
    RPLidar,
    RPLidarException,
    ULTRA_CAPSULE_PACKET_LEN,
    ULTRA_CAPSULE_RESPONSE_TYPE,
    UltraCapsulePacket,
    _SCAN_TYPE,
    _decode_ultra_capsule_pair,
    _varbitscale_decode,
)
from navigation.active_path_planner import ActiveShadowPathPlanner
from navigation.candidate_path_generator import (
    CandidatePathType,
    CandidateSafetyEvaluation,
    CandidateTrajectoryGenerator,
)
from navigation.coverage_validator import (
    CandidateCoverageValidator,
    DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
    DEFAULT_FREE_SPACE_EPSILON_M,
    DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG,
)
from navigation.geometry import Pose2D
from navigation.lidar_scan_snapshot import LidarScanSnapshot
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner

DIAG_BOOST_CSV = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "logs",
        "lidar_mode_diagnostic_20261125_092905",
        "mode_2_boost_raw.csv",
    )
)


def _varbitscale_encode(dist_mm: int) -> int:
    """Inverse of Slamtec _varbitscale_decode for constructing deterministic test capsules."""
    if dist_mm <= 0:
        return 0
    if dist_mm < 512:
        return dist_mm
    if dist_mm < 2048:
        return 512 + ((dist_mm - 512) >> 1)
    if dist_mm < 4096:
        return 1280 + ((dist_mm - 2048) >> 2)
    if dist_mm < 16384:
        return 1792 + ((dist_mm - 4096) >> 3)
    return min(4095, 3328 + ((dist_mm - 16384) >> 4))


def _encode_ultra_capsule(
    start_angle_deg: float,
    cabins: Optional[Sequence[Tuple[int, int, int]]] = None,
    *,
    sync_flag: bool = False,
    default_dist_mm: int = 3000,
) -> bytes:
    """
    Encodes a protocol-valid 132-byte Slamtec 0x84 Ultra-Capsuled packet.

    Each cabin tuple is `(dist_major_scaled_12bit, predict1_signed_10bit, predict2_signed_10bit)`.
    When `cabins` is None, fills all 32 cabins with constant `default_dist_mm`.
    """
    start_angle_q6 = int(round((start_angle_deg % 360.0) * 64.0)) % (360 * 64)
    start_sync_q6 = start_angle_q6 | (0x8000 if sync_flag else 0)

    if cabins is None:
        scaled = _varbitscale_encode(default_dist_mm)
        cabin_words = [scaled & 0xFFF] * 32
    else:
        assert len(cabins) == 32
        cabin_words = []
        for major, p1, p2 in cabins:
            w = (major & 0xFFF) | ((p1 & 0x3FF) << 12) | ((p2 & 0x3FF) << 22)
            cabin_words.append(w)

    body = struct.pack("<H", start_sync_q6) + struct.pack("<32I", *cabin_words)
    csum = 0
    for b in body:
        csum ^= b
    b0 = 0xA0 | (csum & 0x0F)
    b1 = 0x50 | ((csum >> 4) & 0x0F)
    return bytes([b0, b1]) + body


def _encode_normal_packet(new_scan: bool, quality: int, angle_deg: float, distance_mm: float) -> bytes:
    s_bit = 1 if new_scan else 0
    inv_s_bit = 0 if new_scan else 1
    b0 = ((quality & 0x3F) << 2) | (inv_s_bit << 1) | s_bit
    angle_q6 = int(round((angle_deg % 360.0) * 64.0)) & 0x7FFF
    b1 = ((angle_q6 & 0x7F) << 1) | 0x01
    b2 = (angle_q6 >> 7) & 0xFF
    dist_q2 = int(round(distance_mm * 4.0)) & 0xFFFF
    b3 = dist_q2 & 0xFF
    b4 = (dist_q2 >> 8) & 0xFF
    return bytes([b0, b1, b2, b3, b4])


class _FakeSerialPort:
    """In-memory serial double capturing all writes, DTR transitions, and queued RX responses."""

    def __init__(self, rx_bytes: bytes = b"") -> None:
        self._rx = bytearray(rx_bytes)
        self.writes: List[bytes] = []
        self.dtr_history: List[bool] = []
        self.is_open: bool = True
        self.closed: bool = False
        self.flush_input_calls: int = 0

    def feed(self, data: bytes) -> None:
        self._rx.extend(data)

    def write(self, data: bytes) -> int:
        self.writes.append(bytes(data))
        return len(data)

    def flush(self) -> None:
        pass

    def flushInput(self) -> None:
        self.flush_input_calls += 1
        self._rx.clear()

    def inWaiting(self) -> int:
        return len(self._rx)

    def read(self, size: int = 1) -> bytes:
        if not self._rx:
            return b""
        n = min(size, len(self._rx))
        chunk = bytes(self._rx[:n])
        del self._rx[:n]
        return chunk

    def setDTR(self, value: bool) -> None:
        self.dtr_history.append(bool(value))

    def close(self) -> None:
        self.is_open = False
        self.closed = True


class _ScriptedFakeSerial(_FakeSerialPort):
    """Responds to GET_HEALTH (a552) and SCAN/EXPRESS_SCAN automatically while preserving write log."""

    def __init__(
        self,
        *,
        scan_descriptor: bytes,
        stream_payload: bytes,
        health_status: int = 0,
    ) -> None:
        super().__init__()
        self._scan_descriptor = scan_descriptor
        self._stream_payload = stream_payload
        self._health_status = health_status

    def write(self, data: bytes) -> int:
        n = super().write(data)
        if data == b"\xA5\x52":  # GET_HEALTH
            # Descriptor (7B: len=3, single, dtype=6) + 3B Good health
            self.feed(b"\xA5\x5A\x03\x00\x00\x00\x06" + bytes([self._health_status, 0, 0]))
        elif data.startswith(b"\xA5\x82") or data == b"\xA5\x20":  # EXPRESS_SCAN / SCAN
            self.feed(self._scan_descriptor + self._stream_payload)
        return n


def _make_mock_lidar(
    fake_serial: _FakeSerialPort,
    *,
    boost_angle_offset_deg: float = BOOST_PROVISIONAL_ANGLE_OFFSET_DEG,
    first_measure_timeout: float = 2.0,
    timeout: float = 0.2,
) -> RPLidar:
    """Instantiates RPLidar attached to an in-memory serial double without touching OS serial ports."""
    lidar = RPLidar.__new__(RPLidar)
    lidar._serial = fake_serial
    lidar.port = "/dev/null"
    lidar.baudrate = 115200
    lidar.timeout = timeout
    lidar.use_pwm = False
    lidar.first_measure_timeout = float(first_measure_timeout)
    lidar.boost_angle_offset_deg = float(boost_angle_offset_deg)
    lidar._motor_speed = rplidar.DEFAULT_MOTOR_PWM
    lidar.scanning = [False, 0, "normal"]
    lidar.motor_running = False
    lidar.stream_reset_count = 0
    lidar.valid_packet_count = 0
    lidar.checksum_error_count = 0
    lidar._awaiting_first_measure = False
    lidar.logger = rplidar.logging.getLogger("rplidar.test")
    lidar._reset_capsule_state()
    return lidar


def _fresh_us(dist_cm: float = 250.0) -> Dict[str, object]:
    return {
        "F": dist_cm,
        "B": dist_cm,
        "L": dist_cm,
        "R": dist_cm,
        "is_fresh": True,
        "age_s": 0.05,
        "arduino_connected": True,
    }


def _make_nav_controller(**kwargs) -> NavigationController:
    planner = PathPlanner(current_x=0.0, current_y=0.0, current_theta=0.0)
    detector = ObstacleDetector(port=None, safe_distance_m=0.20, motor_settle_delay_s=0.0)
    tracker = LidarOdometryTracker(initial_x=0.0, initial_y=0.0, initial_theta=0.0)
    return NavigationController(
        path_planner=planner,
        obstacle_detector=detector,
        odometry_tracker=tracker,
        **kwargs,
    )


class TestRPLidarBoostMode(unittest.TestCase):
    """Comprehensive offline verification of RPLiDAR A1M8-R6 Boost Mode (0x84)."""

    # ------------------------------------------------------------------ #
    # 1. Boost descriptor & command configuration                        #
    # ------------------------------------------------------------------ #
    def test_01_boost_descriptor_and_command_configuration(self) -> None:
        cfg = _SCAN_TYPE["boost"]
        self.assertEqual(cfg["byte"], b"\x82")
        self.assertEqual(cfg["payload"], bytes([BOOST_SCAN_WORKING_MODE, 0, 0, 0, 0]))
        self.assertEqual(cfg["size"], ULTRA_CAPSULE_PACKET_LEN)
        self.assertEqual(cfg["size"], 132)
        self.assertEqual(cfg["response"], ULTRA_CAPSULE_RESPONSE_TYPE)
        self.assertEqual(cfg["response"], 0x84)

        # Valid Boost descriptor: a5 5a 84 00 00 40 84
        boost_desc = bytes.fromhex("a55a8400004084")
        ser = _ScriptedFakeSerial(scan_descriptor=boost_desc, stream_payload=b"")
        lidar = _make_mock_lidar(ser)
        lidar.start_motor()
        lidar.start("boost")

        # Exact verified Boost wire command: a58205020000000020
        self.assertIn(bytes.fromhex("a58205020000000020"), ser.writes)
        # Never send A2-only SET_PWM (0xF0) on A1
        self.assertFalse(any(w.startswith(b"\xA5\xF0") for w in ser.writes))
        self.assertEqual(ser.dtr_history, [False])
        self.assertEqual(lidar.scanning, [True, 132, "boost"])

        # Wrong descriptor type (e.g., 0x82 instead of 0x84) MUST fail closed
        bad_desc = bytes.fromhex("a55a8400004082")
        ser_bad = _ScriptedFakeSerial(scan_descriptor=bad_desc, stream_payload=b"")
        lidar_bad = _make_mock_lidar(ser_bad)
        with self.assertRaises(RPLidarException):
            lidar_bad.start("boost")

        # Wrong descriptor size (e.g., 84 instead of 132) MUST fail closed
        bad_len_desc = bytes.fromhex("a55a5400004084")
        ser_bad2 = _ScriptedFakeSerial(scan_descriptor=bad_len_desc, stream_payload=b"")
        lidar_bad2 = _make_mock_lidar(ser_bad2)
        with self.assertRaises(RPLidarException):
            lidar_bad2.start("boost")

    # ------------------------------------------------------------------ #
    # 2. Valid ultra-capsule packet decoding (VBS + predictions)         #
    # ------------------------------------------------------------------ #
    def test_02_valid_ultra_capsule_packet_decoding(self) -> None:
        # Verify all 5 VBS scale regions decode cleanly
        for target_mm in (0, 250, 512, 1100, 2500, 5000, 12000):
            scaled = _varbitscale_encode(target_mm)
            decoded, lvl = _varbitscale_decode(scaled)
            if target_mm == 0:
                self.assertEqual(decoded, 0)
            else:
                self.assertAlmostEqual(decoded, target_mm, delta=(1 << lvl))

        # Build custom cabin sequence testing:
        # - cabin 0: major=1000mm (lvl 1), predict1=+10 (+20mm -> 1020), predict2=-5 (-10mm from next)
        # - cabin 1: major=0 (no return), major2=2000mm (lvl 1 -> eff_base1=2000), predict1=+3 -> 2006, predict2=-512 (invalid -> 0)
        # - cabin 2: major=2000mm, predict1=+511 (invalid -> 0), predict2=0 -> 3000 (from cabin 3)
        # - cabins 3..31: constant 3000mm
        m1000 = _varbitscale_encode(1000)
        m2000 = _varbitscale_encode(2000)
        m3000 = _varbitscale_encode(3000)
        d1000, l1000 = _varbitscale_decode(m1000)
        d2000, l2000 = _varbitscale_decode(m2000)
        d3000, l3000 = _varbitscale_decode(m3000)

        cabins = [
            (m1000, 10, -5),
            (0, 3, -512),
            (m2000, 511, 0),
        ] + [(m3000, 0, 0)] * 29

        raw1 = _encode_ultra_capsule(10.0, cabins=cabins, sync_flag=True)
        raw2 = _encode_ultra_capsule(40.0, default_dist_mm=3000, sync_flag=False)
        p1 = UltraCapsulePacket.from_bytes(raw1)
        p2 = UltraCapsulePacket.from_bytes(raw2)

        self.assertTrue(p1.sync_flag)
        self.assertFalse(p2.sync_flag)
        self.assertAlmostEqual(p1.start_angle_deg, 10.0, places=4)
        self.assertAlmostEqual(p2.start_angle_deg, 40.0, places=4)

        samples, pending = _decode_ultra_capsule_pair(
            p1, p2, pending_sync=False, is_first_pair=True, angle_offset_deg=0.0
        )
        self.assertEqual(len(samples), 96)
        self.assertFalse(pending)

        # Cabin 0: (dist_0=d1000, dist_1=d1000 + (10<<l1000), dist_2=0 since cabin1 major=0 -> (-5<<0)+0 < 0 -> 0)
        self.assertTrue(samples[0][0])  # First-packet sync_flag=True
        self.assertEqual(samples[0][1], EXPRESS_NOMINAL_QUALITY)
        self.assertAlmostEqual(samples[0][2], 10.0, places=4)
        self.assertEqual(samples[0][3], float(d1000))

        self.assertEqual(samples[1][3], float(d1000 + (10 << l1000)))
        self.assertEqual(samples[2][3], 0.0)
        self.assertEqual(samples[2][1], 0)  # Zero distance -> quality 0

        # Cabin 1: major=0, major2=m2000 -> dist_0=0, dist_1=d2000 + (3<<l2000), dist_2=0 (-512 sentinel)
        self.assertEqual(samples[3][3], 0.0)
        self.assertEqual(samples[4][3], float(d2000 + (3 << l2000)))
        self.assertEqual(samples[5][3], 0.0)

        # Cabin 2: major=m2000, predict1=+511 sentinel -> 0, predict2=0 -> d3000
        self.assertEqual(samples[6][3], float(d2000))
        self.assertEqual(samples[7][3], 0.0)
        self.assertEqual(samples[8][3], float(d3000))

    # ------------------------------------------------------------------ #
    # 3. Invalid checksum / sync / length / angle rejection              #
    # ------------------------------------------------------------------ #
    def test_03_invalid_checksum_and_malformed_capsule_rejected(self) -> None:
        valid_raw = _encode_ultra_capsule(45.0, default_dist_mm=2500)

        # 3a. Corrupted payload byte (checksum mismatch)
        bad_csum = bytearray(valid_raw)
        bad_csum[20] ^= 0x01
        with self.assertRaises(RPLidarException):
            UltraCapsulePacket.from_bytes(bytes(bad_csum))

        # 3b. Corrupted checksum nibble in header
        bad_hdr_csum = bytearray(valid_raw)
        bad_hdr_csum[0] ^= 0x01
        with self.assertRaises(RPLidarException):
            UltraCapsulePacket.from_bytes(bytes(bad_hdr_csum))

        # 3c. Bad sync nibble (sync1 != 0xA or sync2 != 0x5)
        bad_sync = bytearray(valid_raw)
        bad_sync[0] = (0xB << 4) | (bad_sync[0] & 0x0F)
        with self.assertRaises(RPLidarException):
            UltraCapsulePacket.from_bytes(bytes(bad_sync))

        # 3d. Truncated packet length
        with self.assertRaises(RPLidarException):
            UltraCapsulePacket.from_bytes(valid_raw[:-1])

        # 3e. Out-of-range start_angle_q6 (>= 360*64) with recomputed valid checksum
        bad_ang_body = struct.pack("<H", 360 * 64 + 10) + valid_raw[4:]
        cs = 0
        for b in bad_ang_body:
            cs ^= b
        bad_ang_pkt = bytes([0xA0 | (cs & 0x0F), 0x50 | ((cs >> 4) & 0x0F)]) + bad_ang_body
        with self.assertRaises(RPLidarException):
            UltraCapsulePacket.from_bytes(bad_ang_pkt)

        # 3f. Verify RPLidar increments checksum_error_count on bad packet in stream
        boost_desc = bytes.fromhex("a55a8400004084")
        ser = _ScriptedFakeSerial(scan_descriptor=boost_desc, stream_payload=bytes(bad_csum))
        lidar = _make_mock_lidar(ser)
        with self.assertRaises(RPLidarException):
            next(lidar.iter_measures(scan_type="boost"))
        self.assertEqual(lidar.checksum_error_count, 1)
        self.assertEqual(lidar.valid_packet_count, 0)

    # ------------------------------------------------------------------ #
    # 4. Intra-packet angle rollover                                     #
    # ------------------------------------------------------------------ #
    def test_04_intra_packet_angle_rollover(self) -> None:
        p1 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(345.0, sync_flag=False))
        p2 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(15.0, sync_flag=False))
        samples, next_pending = _decode_ultra_capsule_pair(
            p1, p2, pending_sync=False, is_first_pair=False, angle_offset_deg=0.0
        )
        sync_indices = [i for i, s in enumerate(samples) if s[0]]
        self.assertEqual(sync_indices, [48])
        self.assertAlmostEqual(samples[47][2], 359.6875, places=4)
        self.assertAlmostEqual(samples[48][2], 0.0, places=4)
        self.assertFalse(next_pending)

    # ------------------------------------------------------------------ #
    # 5. Inter-packet angle rollover (prevents 092905 rev 12/17 merge!)  #
    # ------------------------------------------------------------------ #
    def test_05_inter_packet_angle_rollover(self) -> None:
        # Exact boundary where k=95 ends at ~359.69 deg < 360.0 and cur_pkt starts at 0.015625 deg
        p1 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(329.109375, sync_flag=False))
        p2 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(0.015625, sync_flag=False))
        p3 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(30.9375, sync_flag=False))

        s1, pending1 = _decode_ultra_capsule_pair(
            p1, p2, pending_sync=False, is_first_pair=False, angle_offset_deg=0.0
        )
        self.assertEqual([i for i, s in enumerate(s1) if s[0]], [])
        self.assertLess(s1[-1][2], 360.0)
        self.assertGreater(s1[-1][2], 359.5)
        self.assertTrue(pending1)

        s2, pending2 = _decode_ultra_capsule_pair(
            p2, p3, pending_sync=pending1, is_first_pair=False, angle_offset_deg=0.0
        )
        self.assertEqual([i for i, s in enumerate(s2) if s[0]], [0])
        self.assertAlmostEqual(s2[0][2], 0.015625, places=4)
        self.assertFalse(pending2)

        # Also test exact 0.0 deg landing on cur_pkt
        q1 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(330.0, sync_flag=False))
        q2 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(0.0, sync_flag=False))
        q3 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(30.0, sync_flag=False))
        sq1, pend_q = _decode_ultra_capsule_pair(q1, q2, pending_sync=False, angle_offset_deg=0.0)
        self.assertTrue(pend_q)
        self.assertEqual([i for i, s in enumerate(sq1) if s[0]], [])
        sq2, pend_q2 = _decode_ultra_capsule_pair(q2, q3, pending_sync=pend_q, angle_offset_deg=0.0)
        self.assertEqual([i for i, s in enumerate(sq2) if s[0]], [0])
        self.assertFalse(pend_q2)

    # ------------------------------------------------------------------ #
    # 6 & 7. First-packet sync + clean single-revolution segmentation    #
    # ------------------------------------------------------------------ #
    def test_06_07_first_packet_sync_and_clean_single_revolution_segmentation(self) -> None:
        # Build 4 revolutions where hardware sync_flag=True ONLY on packet #0 (matching A1M8 fw 1.29),
        # starting mid-circle at 180 deg, and intentionally hitting BOTH intra-packet AND inter-packet
        # 360->0 rollovers across consecutive revolutions!
        angles = [
            180.0, 210.0, 240.0, 270.0, 300.0, 330.0,   # partial pre-rev -> inter-packet wrap to 0.0
            0.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0, 210.0, 240.0, 270.0, 300.0, 330.0,  # Rev 1 (inter-pkt wrap)
            0.015625, 31.0, 62.0, 93.0, 124.0, 155.0, 186.0, 217.0, 248.0, 279.0, 310.0, 341.0,  # Rev 2 (intra-pkt wrap to 12.0)
            12.0, 43.0, 74.0, 105.0, 136.0, 167.0, 198.0, 229.0, 260.0, 291.0, 322.0, 353.0,  # Rev 3 (intra-pkt wrap to 24.0)
            24.0, 55.0,
        ]
        stream = b"".join(
            _encode_ultra_capsule(a, default_dist_mm=3000, sync_flag=(idx == 0))
            for idx, a in enumerate(angles)
        )
        boost_desc = bytes.fromhex("a55a8400004084")
        ser = _ScriptedFakeSerial(scan_descriptor=boost_desc, stream_payload=stream)
        lidar = _make_mock_lidar(ser, boost_angle_offset_deg=BOOST_PROVISIONAL_ANGLE_OFFSET_DEG)

        det = ObstacleDetector(port=None, safe_distance_m=0.20, scan_type="boost", motor_settle_delay_s=0.0)
        det.lidar = lidar
        det.is_running = True

        revs = []
        try:
            for rev in det._iter_synchronized_scans():
                revs.append(rev)
        except RPLidarException:
            # Expected end-of-fake-serial timeout after exhausting scripted stream
            pass

        # Partial initial half-rev [180..360] MUST be rejected; 3 full clean single revs MUST be yielded!
        self.assertEqual(len(revs), 3)
        self.assertEqual(det.incomplete_revolutions_rejected, 1)
        self.assertEqual(det.merged_revolutions_rejected, 0)
        self.assertTrue(det.is_synchronized)
        for rev in revs:
            # Each clean Boost revolution at ~30 deg/pkt has ~1100-1160 samples (never ~2300 merged!)
            self.assertGreaterEqual(len(rev), 1000)
            self.assertLessEqual(len(rev), 1250)

    # ------------------------------------------------------------------ #
    # 8. Prevent merged, duplicated, or multi-packet-drop revolutions    #
    # ------------------------------------------------------------------ #
    def test_08_prevents_merged_duplicated_and_dropped_packet_revolutions(self) -> None:
        # 8a. Duplicated identical packet (diff_q6 == 0) must NOT emit a false new_scan
        p_a = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(120.0, sync_flag=False))
        p_dup = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(120.0, sync_flag=False))
        s_dup, pend_dup = _decode_ultra_capsule_pair(p_a, p_dup, pending_sync=False, angle_offset_deg=0.0)
        self.assertFalse(pend_dup)
        self.assertEqual([i for i, s in enumerate(s_dup) if s[0]], [])

        # 8b. Large multi-packet angular jump (> 90 deg) MUST fail closed with RPLidarException
        p_jump = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(240.0, sync_flag=False))
        with self.assertRaises(RPLidarException):
            _decode_ultra_capsule_pair(p_a, p_jump, pending_sync=False, angle_offset_deg=0.0)

        # 8c. ObstacleDetector rejects any merged 2-revolution frame (cumulative sweep > 390 deg)
        merged_2rev = [(i == 0, 15, float((i * 5) % 360), 2500.0) for i in range(144)]  # 720 deg!
        clean_1rev = [(i == 0, 15, float(i * 5), 2500.0) for i in range(72)]
        closing = [(True, 15, 0.0, 2500.0)]

        class _MergedStreamLidar:
            def iter_measures(self, scan_type="boost", max_buf_meas=6000):
                for m in merged_2rev + clean_1rev + closing:
                    yield m

        det = ObstacleDetector(port=None, safe_distance_m=0.20, scan_type="boost", motor_settle_delay_s=0.0)
        det.lidar = _MergedStreamLidar()
        det.is_running = True
        yielded = list(det._iter_synchronized_scans())
        self.assertEqual(det.merged_revolutions_rejected, 1)
        self.assertEqual(len(yielded), 1)
        self.assertEqual(len(yielded[0]), 72)

    # ------------------------------------------------------------------ #
    # 9. Correct Boost angle-offset handling (applied ONCE, never twice) #
    # ------------------------------------------------------------------ #
    def test_09_boost_angle_offset_applied_once_never_twice(self) -> None:
        # Place a single close 150 mm obstacle at raw Boost angle +6.5 deg.
        # Under provisional Boost->Standard alignment (-6.5 deg), this maps to 0.0 deg (dead ahead!).
        m_obs = _varbitscale_encode(150)
        m_far = _varbitscale_encode(3000)
        # Packet covers [6.5 deg .. 36.5 deg) -> cabin 0 sample 0 sits at raw 6.5 deg
        cabins_obs = [(m_obs, 0, 0)] + [(m_far, 0, 0)] * 31
        p1 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(6.5, cabins=cabins_obs, sync_flag=True))
        p2 = UltraCapsulePacket.from_bytes(_encode_ultra_capsule(36.5, default_dist_mm=3000, sync_flag=False))

        samples_aligned, _ = _decode_ultra_capsule_pair(
            p1, p2, is_first_pair=True, angle_offset_deg=BOOST_PROVISIONAL_ANGLE_OFFSET_DEG
        )
        # Raw 6.5 deg + (-6.5 deg) == 0.0 deg (applied ONCE!)
        self.assertAlmostEqual(samples_aligned[0][2], 0.0, places=3)

        # Pass Boost-aligned scan through ObstacleDetector(lidar_angle_offset=0.0):
        # ObstacleDetector must NOT re-apply -6.5 deg!
        det = ObstacleDetector(
            port=None,
            safe_distance_m=0.20,
            lidar_angle_offset=0.0,
            scan_type="boost",
            boost_angle_offset_deg=BOOST_PROVISIONAL_ANGLE_OFFSET_DEG,
        )
        raw_scan = [(q, a, d) for _, q, a, d in samples_aligned if d > 0]
        fo = det.assess_front_obstacle(raw_scan)
        self.assertTrue(fo["is_blocked"])
        self.assertEqual(fo["status"], "OBSTACLE_BLOCKED")
        self.assertAlmostEqual(fo["min_dist_m"], 0.15, delta=0.01)

        # LidarScanSnapshot MUST stay provisional (software offset != physical boresight calibration)
        snap = LidarScanSnapshot.from_raw_scan(raw_scan, sequence_number=1, timestamp_monotonic=100.0)
        self.assertTrue(snap.is_provisional)

        # Non-zero physical mounting offset (e.g., +10 deg) composes cleanly once on top of Boost alignment:
        # Place a gap at raw Boost [186.5..216.5 deg] -> Boost-aligned [180..210 deg] (REAR).
        # With lidar_angle_offset=0.0 -> rear gap (PASS straight); with lidar_angle_offset=180.0 -> FRONT gap (FAIL)!
        aligned_pts = [
            (15, (float(a) + BOOST_PROVISIONAL_ANGLE_OFFSET_DEG) % 360.0, 3000.0)
            for a in range(0, 360, 2)
            if not (186.5 <= a <= 216.5)
        ]
        nav0 = NavigationController(
            path_planner=PathPlanner(0.0, 0.0, 0.0),
            obstacle_detector=ObstacleDetector(port=None, lidar_angle_offset=0.0, scan_type="boost"),
            odometry_tracker=LidarOdometryTracker(0.0, 0.0, 0.0),
        )
        cov0 = nav0._evaluate_candidate_coverage("MOVE_FORWARD", aligned_pts, scan_sequence=1, now_monotonic=100.0)
        self.assertTrue(cov0["is_covered"])

        nav180 = NavigationController(
            path_planner=PathPlanner(0.0, 0.0, 0.0),
            obstacle_detector=ObstacleDetector(port=None, lidar_angle_offset=180.0, scan_type="boost"),
            odometry_tracker=LidarOdometryTracker(0.0, 0.0, 0.0),
        )
        cov180 = nav180._evaluate_candidate_coverage("MOVE_FORWARD", aligned_pts, scan_sequence=1, now_monotonic=100.0)
        self.assertFalse(cov180["is_covered"])

    # ------------------------------------------------------------------ #
    # 10. Stale or corrupted scan rejection                              #
    # ------------------------------------------------------------------ #
    def test_10_stale_or_corrupted_boost_scan_rejected(self) -> None:
        nav = _make_nav_controller()
        nav.detector.is_running = True
        nav.detector.is_synchronized = True
        nav.detector.scan_count = 3
        nav.detector.last_scan_monotonic = time.monotonic() - 3.0  # > 1.5 s stale
        nav.reset_target(1.8, 0.0, now=10.0)

        dense_boost = [(15, float(a) * 0.5, 3000.0) for a in range(720)]
        cmd, act, _ = nav.compute_step(
            scan=dense_boost, us_data=_fresh_us(), target_x=1.8, target_y=0.0, now=10.1, scan_sequence=3
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(act, "WAITING_FOR_SENSORS")

        # Corrupted scan payload with NaN / non-scalar cannot be published
        det = ObstacleDetector(port=None, scan_type="boost")
        self.assertFalse(det._publish_completed_scan([(None, 10.0, 2000.0)] * 20))
        self.assertIsNone(det.get_latest_scan_record())

    # ------------------------------------------------------------------ #
    # 11. Bounded startup timeout & safe A1 DTR cleanup                  #
    # ------------------------------------------------------------------ #
    def test_11_startup_timeout_and_safe_a1_cleanup(self) -> None:
        # Empty stream after valid descriptor -> must timeout within bounded first_measure_timeout
        boost_desc = bytes.fromhex("a55a8400004084")
        ser = _ScriptedFakeSerial(scan_descriptor=boost_desc, stream_payload=b"")
        lidar = _make_mock_lidar(ser, first_measure_timeout=0.15, timeout=0.05)

        t0 = time.monotonic()
        with self.assertRaises(RPLidarException):
            next(lidar.iter_measures(scan_type="boost"))
        elapsed = time.monotonic() - t0
        self.assertLess(elapsed, 1.5)

        # Safe cleanup stops scan, drives DTR=True (A1 motor OFF), NEVER sends SET_PWM (0xF0), and disconnects
        det = ObstacleDetector(port=None, scan_type="boost", motor_settle_delay_s=0.0)
        det.lidar = lidar
        status = det.stop()
        self.assertTrue(status["scan_stop_ok"])
        self.assertTrue(status["motor_stop_ok"])
        self.assertTrue(status["disconnect_ok"])
        self.assertFalse(status["motor_stop_unconfirmed"])
        self.assertEqual(ser.dtr_history[-1], True)
        self.assertTrue(ser.closed)
        self.assertFalse(any(w.startswith(b"\xA5\xF0") for w in ser.writes))

    # ------------------------------------------------------------------ #
    # 12 & 13. Boost forward-only integration, turning full swept-path,  #
    #          and 092905 mode_2_boost_raw.csv replay                    #
    # ------------------------------------------------------------------ #
    def test_12_13_boost_forward_only_and_turning_coverage_plus_092905_replay(self) -> None:
        # 12a. End-to-end synthetic Boost capsules with side metal-bar + rear Pi blind zones
        # Construct 12 capsules covering 360 deg where cabins falling in metal-bar / rear-Pi
        # sectors emit distance=0 (exact physical A1M8 self-occlusion behavior) and forward
        # [-60, +60] deg emits 3000 mm!
        m_far = _varbitscale_encode(3000)
        start_angles = [float(i * 30) for i in range(12)] + [0.0]
        raw_stream = bytearray()
        for pkt_idx, sa in enumerate(start_angles):
            cabins = []
            for c in range(32):
                # Approximate bearing of cabin center after -6.5 deg Boost alignment
                approx_deg = (sa + (30.0 * (c * 3) / 96.0) + BOOST_PROVISIONAL_ANGLE_OFFSET_DEG) % 360.0
                signed = ((approx_deg + 180.0) % 360.0) - 180.0
                # Blind side metal bars & rear Raspberry Pi
                if (-80.0 <= signed <= -62.0) or (62.0 <= signed <= 85.0) or (abs(signed) >= 150.0):
                    cabins.append((0, -512, -512))
                else:
                    cabins.append((m_far, 0, 0))
            raw_stream.extend(
                _encode_ultra_capsule(sa, cabins=cabins, sync_flag=(pkt_idx == 0))
            )

        boost_desc = bytes.fromhex("a55a8400004084")
        ser = _ScriptedFakeSerial(scan_descriptor=boost_desc, stream_payload=bytes(raw_stream))
        lidar = _make_mock_lidar(ser, boost_angle_offset_deg=BOOST_PROVISIONAL_ANGLE_OFFSET_DEG)
        det = ObstacleDetector(port=None, safe_distance_m=0.20, scan_type="boost", motor_settle_delay_s=0.0)
        det.lidar = lidar
        det.is_running = True

        # Add closing packet so rev 1 closes cleanly
        ser._stream_payload = bytes(raw_stream) + _encode_ultra_capsule(30.0, default_dist_mm=3000, sync_flag=False)
        revs = []
        try:
            for rev in det._iter_synchronized_scans():
                revs.append(rev)
        except RPLidarException:
            pass
        self.assertGreaterEqual(len(revs), 1)
        boost_rev = revs[0]

        # Straight-forward PASSES on Boost scan despite side metal bars & rear Pi
        nav = NavigationController(
            path_planner=PathPlanner(0.0, 0.0, 0.0),
            obstacle_detector=ObstacleDetector(port=None, safe_distance_m=0.20, scan_type="boost"),
            odometry_tracker=LidarOdometryTracker(0.0, 0.0, 0.0),
        )
        nav.reset_target(1.8, 0.0, now=10.0)
        cmd_s, act_s, diag_s = nav.compute_step(
            scan=boost_rev,
            us_data=_fresh_us(250.0),
            target_x=1.8,
            target_y=0.0,
            now=10.1,
            scan_sequence=1,
            scan_timestamp_monotonic=100.0,
        )
        self.assertEqual(cmd_s, "MOVE_FORWARD")
        self.assertEqual(act_s, "DRIVING_FORWARD")
        self.assertEqual(diag_s["coverage_mode"], "FORWARD_ONLY_60DEG")
        self.assertTrue(diag_s["coverage_is_covered"])
        self.assertLessEqual(diag_s["coverage_max_gap_deg"], DEFAULT_MAX_COVERAGE_ANGULAR_GAP_DEG)

        # 13. Same Boost scan for TURN_LEFT / TURN_RIGHT remains BLOCKED (full swept-path mandatory!)
        for init_theta in (-60.0, 60.0):
            nav_t = NavigationController(
                path_planner=PathPlanner(0.0, 0.0, 0.0),
                obstacle_detector=ObstacleDetector(port=None, safe_distance_m=0.20, scan_type="boost"),
                odometry_tracker=LidarOdometryTracker(0.0, 0.0, 0.0),
            )
            nav_t.reset_target(1.8, 0.0, now=10.0)
            nav_t.tracker.theta = init_theta
            cmd_t, act_t, diag_t = nav_t.compute_step(
                scan=boost_rev,
                us_data=_fresh_us(250.0),
                target_x=1.8,
                target_y=0.0,
                now=10.1,
                scan_sequence=1,
                scan_timestamp_monotonic=100.0,
            )
            self.assertEqual(cmd_t, "STOP")
            self.assertEqual(act_t, "UNKNOWN_SPACE_COVERAGE")
            self.assertEqual(diag_t["coverage_mode"], "FULL_SWEPT_PATH")
            self.assertFalse(diag_t["coverage_is_covered"])

        # 12b. Replay preserved 092905 mode_2_boost_raw.csv (20/20 forward PASS, turns still blocked)
        self.assertTrue(os.path.exists(DIAG_BOOST_CSV), f"Missing diagnostic baseline: {DIAG_BOOST_CSV}")
        csv_revs: Dict[int, List[Tuple[int, float, float]]] = defaultdict(list)
        with open(DIAG_BOOST_CSV, "r", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                ri = int(row["revolution_index"])
                if ri < 1:
                    continue
                d = float(row["distance_mm"])
                if d > 0.0:
                    aligned_ang = (float(row["angle_deg"]) + BOOST_PROVISIONAL_ANGLE_OFFSET_DEG) % 360.0
                    csv_revs[ri].append((EXPRESS_NOMINAL_QUALITY, aligned_ang, d))

        self.assertEqual(len(csv_revs), 20)
        cov = CandidateCoverageValidator()
        self.assertEqual(cov.max_angular_gap_deg, 10.0)
        self.assertEqual(cov.free_space_epsilon_m, 0.05)
        gen = CandidateTrajectoryGenerator(
            coverage_validator=cov,
            default_margin=0.05,
            straight_forward_sector_deg=DEFAULT_FORWARD_COVERAGE_HALF_ANGLE_DEG,
        )
        traj_s = gen.generate_straight_candidate(Pose2D(0.0, 0.0, 0.0), distance_m=0.60)
        traj_l = gen.generate_curving_candidate(Pose2D(0.0, 0.0, 0.0), direction="left", turning_radius_m=0.65, arc_length_m=0.60)

        fwd_pass = 0
        turn_pass = 0
        max_gaps = []
        for ri, pts in sorted(csv_revs.items()):
            snap = LidarScanSnapshot.from_raw_scan(pts, sequence_number=ri, timestamp_monotonic=100.0)
            ev_s = gen.evaluate_candidate(CandidatePathType.STRAIGHT_FORWARD, traj_s, snap, margin=0.05, now_monotonic=100.1)
            ev_l = gen.evaluate_candidate(CandidatePathType.CURVING_LEFT, traj_l, snap, margin=0.05, now_monotonic=100.1)
            if ev_s.evaluation == CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS:
                fwd_pass += 1
            if ev_l.evaluation == CandidateSafetyEvaluation.GEOMETRICALLY_CLEAR_OF_SUPPLIED_POINTS:
                turn_pass += 1
            max_gaps.append(ev_s.coverage_result.max_encountered_gap_deg)

        self.assertEqual(fwd_pass, 20)
        self.assertLessEqual(max(max_gaps), 10.0)
        self.assertLess(turn_pass, 5)  # Turns never bypass full swept-path / self-occlusion safety

    # ------------------------------------------------------------------ #
    # 14. Standard mode (0x81) backward compatibility                    #
    # ------------------------------------------------------------------ #
    def test_14_standard_mode_backward_compatibility(self) -> None:
        # Standard descriptor: a5 5a 05 00 00 40 81
        std_desc = bytes.fromhex("a55a0500004081")
        stream = b"".join(
            _encode_normal_packet(i == 0, 15, float(i * 5), 2500.0) for i in range(72)
        ) + _encode_normal_packet(True, 15, 0.0, 2500.0)

        ser = _ScriptedFakeSerial(scan_descriptor=std_desc, stream_payload=stream)
        lidar = _make_mock_lidar(ser, boost_angle_offset_deg=-6.5)

        det = ObstacleDetector(port=None, safe_distance_m=0.20, scan_type="normal", motor_settle_delay_s=0.0)
        det.lidar = lidar
        det.is_running = True

        revs = []
        try:
            for rev in det._iter_synchronized_scans():
                revs.append(rev)
        except RPLidarException:
            pass

        # Exact Standard command a520 sent, zero Boost offset applied to Standard mode!
        self.assertIn(b"\xA5\x20", ser.writes)
        self.assertEqual(len(revs), 1)
        self.assertEqual(len(revs[0]), 72)
        self.assertAlmostEqual(revs[0][0][1], 0.0, places=4)


if __name__ == "__main__":
    unittest.main()
