'''Simple and lightweight module for working with RPLidar rangefinder scanners.

Usage example:

>>> from rplidar import RPLidar
>>> lidar = RPLidar('/dev/ttyUSB0')
>>>
>>> info = lidar.get_info()
>>> print(info)
>>>
>>> health = lidar.get_health()
>>> print(health)
>>>
>>> for i, scan in enumerate(lidar.iter_scans()):
...  print('%d: Got %d measures' % (i, len(scan)))
...  if i > 10:
...   break
...
>>> lidar.stop()
>>> lidar.stop_motor()
>>> lidar.disconnect()

For additional information please refer to the RPLidar class documentation.
'''
import logging
import math
import sys
import time
import codecs
import serial
import struct

from collections import namedtuple

SYNC_BYTE = b'\xA5'
SYNC_BYTE2 = b'\x5A'

GET_INFO_BYTE = b'\x50'
GET_HEALTH_BYTE = b'\x52'

STOP_BYTE = b'\x25'
RESET_BYTE = b'\x40'

# RPLiDAR A1M8-R6 Boost Mode (Mode 2, Ultra-Capsuled Descriptor 0x84) constants
BOOST_SCAN_WORKING_MODE = 2
ULTRA_CAPSULE_PACKET_LEN = 132
ULTRA_CAPSULE_RESPONSE_TYPE = 0x84  # 132
ULTRA_CAPSULE_CABIN_COUNT = 32
ULTRA_CAPSULE_SAMPLES_PER_PACKET = 96
EXPRESS_NOMINAL_QUALITY = 15  # Slamtec SDK nominal quality for positive 0x82/0x84 returns (0 when dist==0)
MAX_ULTRA_CAPSULE_ANGLE_DIFF_DEG = 90.0  # Reject corrupted/dropped multi-packet jumps

# Provisional Boost (0x84) -> Standard (0x81) bearing alignment offset (degrees) measured
# on RPLiDAR A1M8-R6 fw 1.29 (logs/lidar_mode_diagnostic_20261125_092905: 3.75 mm median
# wall error across 334 overlapping 0.5-deg bins at -6.5 deg; ~7 deg mode shift).
# PROVISIONAL ONLY: aligns Boost mode to Standard mode; does NOT replace physical
# boresight calibration (CAL-01 through CAL-05).
BOOST_PROVISIONAL_ANGLE_OFFSET_DEG = -6.5

# Official Slamtec RPLiDAR SDK variable-bit-scale (VBS) decode tables for 0x84 ultra-capsules
_VBS_SCALED_BASE = (3328, 1792, 1280, 512, 0)
_VBS_SCALED_LVL = (4, 3, 2, 1, 0)
_VBS_TARGET_BASE = (1 << 14, 1 << 12, 1 << 11, 1 << 9, 0)

_SCAN_TYPE = {
    'normal': {'byte': b'\x20', 'response': 129, 'size': 5},
    'force': {'byte': b'\x21', 'response': 129, 'size': 5},
    'express': {
        'byte': b'\x82',
        'response': 130,
        'size': 84,
        'payload': b'\x00\x00\x00\x00\x00',
    },
    'boost': {
        'byte': b'\x82',
        'response': ULTRA_CAPSULE_RESPONSE_TYPE,
        'size': ULTRA_CAPSULE_PACKET_LEN,
        'payload': bytes([BOOST_SCAN_WORKING_MODE, 0, 0, 0, 0]),
    },
}

DESCRIPTOR_LEN = 7
INFO_LEN = 20
HEALTH_LEN = 3

INFO_TYPE = 4
HEALTH_TYPE = 6

# Constants & Command to start A2 motor
MAX_MOTOR_PWM = 1023
DEFAULT_MOTOR_PWM = 660
SET_PWM_BYTE = b'\xF0'

_HEALTH_STATUSES = {
    0: 'Good',
    1: 'Warning',
    2: 'Error',
}


class RPLidarException(Exception):
    '''Basic exception class for RPLidar'''


def _b2i(byte):
    '''Converts byte to integer (for Python 2 compatability)'''
    return byte if int(sys.version[0]) == 3 else ord(byte)


def _showhex(signal):
    '''Converts string bytes to hex representation (useful for debugging)'''
    return [format(_b2i(b), '#02x') for b in signal]


def _process_scan(raw):
    '''Processes input raw data and returns measurement data'''
    new_scan = bool(_b2i(raw[0]) & 0b1)
    inversed_new_scan = bool((_b2i(raw[0]) >> 1) & 0b1)
    quality = _b2i(raw[0]) >> 2
    if new_scan == inversed_new_scan:
        raise RPLidarException('New scan flags mismatch')
    check_bit = _b2i(raw[1]) & 0b1
    if check_bit != 1:
        raise RPLidarException('Check bit not equal to 1')
    angle = ((_b2i(raw[1]) >> 1) + (_b2i(raw[2]) << 7)) / 64.
    distance = (_b2i(raw[3]) + (_b2i(raw[4]) << 8)) / 4.
    return new_scan, quality, angle, distance


def _process_express_scan(data, new_angle, trame):
    new_scan = (new_angle < data.start_angle) & (trame == 1)
    angle = (data.start_angle + (
            (new_angle - data.start_angle) % 360
            )/32*trame - data.angle[trame-1]) % 360
    distance = data.distance[trame-1]
    quality = EXPRESS_NOMINAL_QUALITY if distance > 0 else 0
    return new_scan, quality, angle, distance


def _varbitscale_decode(scaled):
    '''Official Slamtec SDK variable-bit-scale decode -> (decoded_mm, scale_level).'''
    for base, lvl, target in zip(_VBS_SCALED_BASE, _VBS_SCALED_LVL, _VBS_TARGET_BASE):
        remain = scaled - base
        if remain >= 0:
            return target + (remain << lvl), lvl
    return 0, 0


def _sign_extend_10bit(val):
    '''Sign-extends an unsigned 10-bit integer into signed [-512, +511].'''
    val &= 0x3FF
    return val - 1024 if (val & 0x200) else val


def _decode_ultra_capsule_pair(
    prev_pkt,
    cur_pkt,
    *,
    pending_sync=False,
    is_first_pair=False,
    angle_offset_deg=0.0,
):
    '''Decodes 96 measurements from two consecutive 132-byte 0x84 ultra-capsule packets.

    Handles BOTH intra-packet and inter-packet 360->0 deg angle rollover without
    relying on hardware `sync_flag` after packet #0 (on A1M8-R6 fw 1.29, `sync_flag=1`
    fires only on the very first capsule packet of a stream).

    Returns
    -------
    samples : list of (new_scan: bool, quality: int, angle_deg: float, distance_mm: float)
    next_pending_sync : bool
        True iff `cur_pkt.start_angle_q6 < prev_pkt.start_angle_q6` and the 360->0 deg
        rollover occurred strictly between sample 95 of `prev_pkt` and sample 0 of
        `cur_pkt`, so the caller must emit `new_scan=True` on sample 0 of the next pair.
    '''
    prev_q6 = prev_pkt.start_angle_q6
    cur_q6 = cur_pkt.start_angle_q6
    crossed_360 = cur_q6 < prev_q6
    diff_q6 = (cur_q6 - prev_q6) + (360 * 64 if crossed_360 else 0)
    diff_deg = diff_q6 / 64.0

    if diff_deg > MAX_ULTRA_CAPSULE_ANGLE_DIFF_DEG:
        raise RPLidarException(
            'Ultra-capsule angular jump too large (%.2f deg > %.1f deg); packet loss or corruption'
            % (diff_deg, MAX_ULTRA_CAPSULE_ANGLE_DIFF_DEG)
        )

    prev_deg = prev_q6 / 64.0
    offset = float(angle_offset_deg)
    cabins = prev_pkt.ultra_cabins
    next_first_cabin = cur_pkt.ultra_cabins[0]

    samples = []
    wrapped_intra = False
    sample_idx = 0

    for pos in range(ULTRA_CAPSULE_CABIN_COUNT):
        combined_x3 = cabins[pos]
        dist_major = combined_x3 & 0xFFF
        dist_predict1 = _sign_extend_10bit((combined_x3 >> 12) & 0x3FF)
        dist_predict2 = _sign_extend_10bit((combined_x3 >> 22) & 0x3FF)

        dist_major2 = (
            (next_first_cabin & 0xFFF)
            if pos == (ULTRA_CAPSULE_CABIN_COUNT - 1)
            else (cabins[pos + 1] & 0xFFF)
        )

        dist_base1, scalelvl1 = _varbitscale_decode(dist_major)
        dist_base2, scalelvl2 = _varbitscale_decode(dist_major2)

        dist_0 = dist_base1

        if (dist_major == 0) and (dist_major2 != 0):
            eff_base1 = dist_base2
            eff_lvl1 = scalelvl2
        else:
            eff_base1 = dist_base1
            eff_lvl1 = scalelvl1

        if dist_predict1 == -512 or dist_predict1 == 511:
            dist_1 = 0
        else:
            d1 = (dist_predict1 << eff_lvl1) + eff_base1
            dist_1 = d1 if d1 > 0 else 0

        if dist_predict2 == -512 or dist_predict2 == 511:
            dist_2 = 0
        else:
            d2 = (dist_predict2 << scalelvl2) + dist_base2
            dist_2 = d2 if d2 > 0 else 0

        for d_mm in (dist_0, dist_1, dist_2):
            unwrapped_deg = prev_deg + (diff_deg * sample_idx) / float(ULTRA_CAPSULE_SAMPLES_PER_PACKET)
            is_sync = False
            if sample_idx == 0 and (pending_sync or (is_first_pair and prev_pkt.sync_flag)):
                is_sync = True
            if not wrapped_intra and unwrapped_deg >= 360.0:
                wrapped_intra = True
                is_sync = True
            emitted_angle_deg = ((unwrapped_deg % 360.0) + offset) % 360.0
            quality = EXPRESS_NOMINAL_QUALITY if d_mm > 0 else 0
            samples.append((is_sync, quality, emitted_angle_deg, float(d_mm)))
            sample_idx += 1

    # If cur_q6 wrapped below prev_q6 without any sample k in [0..95] crossing 360.0 deg,
    # the 360->0 boundary sits between sample 95 of prev_pkt and sample 0 of cur_pkt.
    next_pending_sync = bool(crossed_360 and not wrapped_intra)
    return samples, next_pending_sync


class RPLidar(object):
    '''Class for communicating with RPLidar rangefinder scanners'''

    def __init__(
        self,
        port,
        baudrate=115200,
        timeout=1,
        logger=None,
        use_pwm=False,
        first_measure_timeout=10.0,
        boost_angle_offset_deg=BOOST_PROVISIONAL_ANGLE_OFFSET_DEG,
    ):
        '''Initilize RPLidar object for communicating with the sensor.

        Parameters
        ----------
        port : str
            Serial port name to which sensor is connected
        baudrate : int, optional
            Baudrate for serial connection (the default is 115200)
        timeout : float, optional
            Serial port connection timeout in seconds (the default is 1)
        logger : logging.Logger instance, optional
            Logger instance, if none is provided new instance is created
        use_pwm : bool, optional
            Enable A2/A3 SET_PWM (0xF0) motor commands. Defaults to False for
            RPLiDAR A1M8 which controls its motor purely via CP2102 DTR.
        first_measure_timeout : float, optional
            Bounded wait (seconds) for the first measurement packet after
            SCAN start while the A1 turret locks RPM (measured ~6.3-6.6s in Phase 2.7).
        boost_angle_offset_deg : float, optional
            Provisional bearing alignment offset (degrees) applied ONCE when decoding
            Boost (0x84) ultra-capsule packets to align with Standard (0x81) mode.
            Defaults to -6.5 deg (measured on A1M8-R6 fw 1.29). Does NOT replace
            physical boresight calibration (CAL-01 through CAL-05).
        '''
        if (
            not isinstance(boost_angle_offset_deg, (int, float))
            or isinstance(boost_angle_offset_deg, bool)
            or not math.isfinite(boost_angle_offset_deg)
        ):
            raise ValueError('boost_angle_offset_deg must be a finite number')
        self._serial = None
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.use_pwm = bool(use_pwm)
        self.first_measure_timeout = max(2.0, float(first_measure_timeout))
        self.boost_angle_offset_deg = float(boost_angle_offset_deg)
        self._motor_speed = DEFAULT_MOTOR_PWM
        self.scanning = [False, 0, 'normal']
        self.express_trame = 32
        self.express_data = False
        self._ultra_prev_pkt = None
        self._ultra_pending_sync = False
        self._ultra_first_pair = True
        self._ultra_queue = []
        self._ultra_queue_idx = 0
        self.valid_packet_count = 0
        self.checksum_error_count = 0
        self.motor_running = None
        self.stream_reset_count = 0
        self._awaiting_first_measure = False
        if logger is None:
            logger = logging.getLogger('rplidar')
        self.logger = logger
        self.connect()

    def _reset_capsule_state(self):
        '''Clears buffered capsule / ultra-capsule state cleanly on start/stop/resync.'''
        self.express_trame = 32
        self.express_data = False
        self._ultra_prev_pkt = None
        self._ultra_pending_sync = False
        self._ultra_first_pair = True
        self._ultra_queue = []
        self._ultra_queue_idx = 0

    def connect(self):
        '''Connects to the serial port with the name `self.port`. If it was
        connected to another serial port disconnects from it first.'''
        if self._serial is not None:
            self.disconnect()
        try:
            self._serial = serial.Serial(
                self.port, self.baudrate,
                parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout)
            self.scanning = [False, 0, 'normal']
            self.motor_running = False
            self._awaiting_first_measure = False
            self._reset_capsule_state()
        except serial.SerialException as err:
            raise RPLidarException('Failed to connect to the sensor '
                                   'due to: %s' % err)

    def disconnect(self):
        '''Disconnects from the serial port'''
        self.scanning = [False, 0, 'normal']
        self.motor_running = False
        self._awaiting_first_measure = False
        self._reset_capsule_state()
        if self._serial is None:
            return
        self._serial.close()

    def _set_pwm(self, pwm):
        payload = struct.pack("<H", pwm)
        self._send_payload_cmd(SET_PWM_BYTE, payload)

    @property
    def motor_speed(self):
        return self._motor_speed

    @motor_speed.setter
    def motor_speed(self, pwm):
        assert(0 <= pwm <= MAX_MOTOR_PWM)
        self._motor_speed = pwm
        if self.motor_running and self.use_pwm:
            self._set_pwm(self._motor_speed)

    def start_motor(self):
        '''Starts sensor motor (A1 via DTR=False; A2 PWM only when use_pwm=True).'''
        self.logger.info('Starting motor')
        # For A1 (CP2102 DTR=False energizes turret motor)
        self._serial.setDTR(False)

        # For A2/A3 only — skipped on RPLiDAR A1M8 which does not use SET_PWM (0xF0)
        if self.use_pwm:
            self._set_pwm(self._motor_speed)
        self.motor_running = True

    def stop_motor(self):
        '''Stops sensor motor (A1 via DTR=True; A2 PWM only when use_pwm=True).'''
        self.logger.info('Stoping motor')
        # For A2 (guarded so A1 DTR motor stop always runs even if PWM write fails)
        if self.use_pwm:
            try:
                self._set_pwm(0)
            except Exception:
                pass
            time.sleep(.001)
        # For A1
        self._serial.setDTR(True)
        self.motor_running = False

    def _send_payload_cmd(self, cmd, payload):
        '''Sends `cmd` command with `payload` to the sensor'''
        size = struct.pack('B', len(payload))
        req = SYNC_BYTE + cmd + size + payload
        checksum = 0
        for v in struct.unpack('B'*len(req), req):
            checksum ^= v
        req += struct.pack('B', checksum)
        self._serial.write(req)
        self._serial.flush()
        self.logger.debug('Command sent: %s' % _showhex(req))

    def _send_cmd(self, cmd):
        '''Sends `cmd` command to the sensor'''
        req = SYNC_BYTE + cmd
        self._serial.write(req)
        self._serial.flush()
        self.logger.debug('Command sent: %s' % _showhex(req))

    def _drain_input(self, quiet_s=0.04, max_wait_s=0.25):
        '''Drains residual USB-UART input bytes until quiet so stale scan packets
        cannot corrupt a subsequent GET_HEALTH or SCAN descriptor read.'''
        if self._serial is None:
            return
        deadline = time.monotonic() + max_wait_s
        quiet_since = None
        while time.monotonic() < deadline:
            waiting = self._serial.inWaiting()
            if waiting > 0:
                self._serial.flushInput()
                quiet_since = None
                time.sleep(0.005)
            else:
                if quiet_since is None:
                    quiet_since = time.monotonic()
                elif (time.monotonic() - quiet_since) >= quiet_s:
                    return
                time.sleep(0.005)
        self._serial.flushInput()

    def _read_descriptor(self):
        '''Reads 7-byte descriptor packet with bounded timeout accumulation and
        bounded pre-sync garbage discard (never fabricates a descriptor).'''
        timeout_s = max(2.0, float(self.timeout or 1.0))
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        max_prefix_discard = 64
        discarded = 0

        while time.monotonic() < deadline:
            if self._serial is None or not getattr(self._serial, 'is_open', True):
                raise RPLidarException('Serial port closed while reading descriptor')
            if len(buf) < DESCRIPTOR_LEN:
                chunk = self._serial.read(DESCRIPTOR_LEN - len(buf))
                if chunk:
                    buf.extend(chunk)
                else:
                    continue

            if len(buf) < 2:
                continue

            sync_idx = buf.find(SYNC_BYTE + SYNC_BYTE2)
            if sync_idx == 0:
                if len(buf) >= DESCRIPTOR_LEN:
                    descriptor = bytes(buf[:DESCRIPTOR_LEN])
                    self.logger.debug('Received descriptor: %s', _showhex(descriptor))
                    raw_len_mode = struct.unpack('<I', descriptor[2:6])[0]
                    dsize = raw_len_mode & 0x3FFFFFFF
                    send_mode = (raw_len_mode >> 30) & 0x03
                    is_single = (send_mode == 0)
                    return dsize, is_single, _b2i(descriptor[-1])
            elif sync_idx > 0:
                if discarded + sync_idx > max_prefix_discard:
                    raise RPLidarException('Incorrect descriptor starting bytes')
                discarded += sync_idx
                del buf[:sync_idx]
            else:
                # Keep trailing 0xA5 in case 0x5A is the next incoming byte
                drop = len(buf) - 1 if buf[-1:] == SYNC_BYTE else len(buf)
                if discarded + drop > max_prefix_discard:
                    raise RPLidarException('Incorrect descriptor starting bytes')
                discarded += drop
                del buf[:drop]

        self.logger.debug('Timed out reading descriptor; partial=%s', _showhex(buf))
        raise RPLidarException('Descriptor length mismatch')

    def _read_response(self, dsize, timeout_s=None):
        '''Reads response packet with length of `dsize` bytes under a hard timeout.'''
        self.logger.debug('Trying to read response: %d bytes', dsize)
        eff_timeout = float(timeout_s) if timeout_s is not None else max(2.0, float(self.timeout or 1.0))
        deadline = time.monotonic() + eff_timeout
        buf = bytearray()
        while len(buf) < dsize:
            if self._serial is None or not getattr(self._serial, 'is_open', True):
                raise RPLidarException('Serial port closed while reading response')
            if time.monotonic() >= deadline:
                raise RPLidarException(
                    'Response read timeout (%d/%d bytes after %.1fs)' % (len(buf), dsize, eff_timeout)
                )
            waiting = self._serial.inWaiting()
            to_read = min(dsize - len(buf), waiting) if waiting > 0 else (dsize - len(buf))
            chunk = self._serial.read(to_read)
            if chunk:
                buf.extend(chunk)
            else:
                time.sleep(0.001)
        data = bytes(buf)
        self.logger.debug('Received data: %s', _showhex(data))
        return data

    def get_info(self):
        '''Get device information

        Returns
        -------
        dict
            Dictionary with the sensor information
        '''
        if self._serial.inWaiting() > 0:
            return ('Data in buffer, you can\'t have info ! '
                    'Run clean_input() to emptied the buffer.')
        self._send_cmd(GET_INFO_BYTE)
        dsize, is_single, dtype = self._read_descriptor()
        if dsize != INFO_LEN:
            raise RPLidarException('Wrong get_info reply length')
        if not is_single:
            raise RPLidarException('Not a single response mode')
        if dtype != INFO_TYPE:
            raise RPLidarException('Wrong response data type')
        raw = self._read_response(dsize)
        serialnumber = codecs.encode(raw[4:], 'hex').upper()
        serialnumber = codecs.decode(serialnumber, 'ascii')
        data = {
            'model': _b2i(raw[0]),
            'firmware': (_b2i(raw[2]), _b2i(raw[1])),
            'hardware': _b2i(raw[3]),
            'serialnumber': serialnumber,
        }
        return data

    def get_health(self):
        '''Get device health state. When the core system detects some
        potential risk that may cause hardware failure in the future,
        the returned status value will be 'Warning'. But sensor can still work
        as normal. When sensor is in the Protection Stop state, the returned
        status value will be 'Error'. In case of warning or error statuses
        non-zero error code will be returned.

        Returns
        -------
        status : str
            'Good', 'Warning' or 'Error' statuses
        error_code : int
            The related error code that caused a warning/error.
        '''
        if self._serial.inWaiting() > 0:
            self.clean_input()
        self.logger.info('Asking for health')
        self._send_cmd(GET_HEALTH_BYTE)
        dsize, is_single, dtype = self._read_descriptor()
        if dsize != HEALTH_LEN:
            raise RPLidarException('Wrong get_info reply length')
        if not is_single:
            raise RPLidarException('Not a single response mode')
        if dtype != HEALTH_TYPE:
            raise RPLidarException('Wrong response data type')
        raw = self._read_response(dsize)
        status = _HEALTH_STATUSES[_b2i(raw[0])]
        error_code = (_b2i(raw[1]) << 8) + _b2i(raw[2])
        return status, error_code

    def clean_input(self):
        '''Clean input buffer by reading all available data'''
        if self.scanning[0]:
            return 'Cleanning not allowed during scanning process active !'
        self._serial.flushInput()
        self._reset_capsule_state()

    def stop(self):
        '''Stops scanning process, disables laser diode and the measurement
        system, moves sensor to the idle state.'''
        self.logger.info('Stopping scanning')
        self._send_cmd(STOP_BYTE)
        time.sleep(.05)
        self.scanning[0] = False
        self._awaiting_first_measure = False
        self._reset_capsule_state()
        self._drain_input()
        self.clean_input()

    def start(self, scan_type='normal'):
        '''Start the scanning process

        Parameters
        ----------
        scan_type : str
            'normal', 'force', 'express', or 'boost' (mode 2, descriptor 0x84).
        '''
        if scan_type not in _SCAN_TYPE:
            raise RPLidarException('Unsupported scan_type: %r' % (scan_type,))
        if self.scanning[0]:
            return 'Scanning already running !'
        '''Start the scanning process, enable laser diode and the
        measurement system'''
        if self._serial is not None and self._serial.inWaiting() > 0:
            self._drain_input(quiet_s=0.02, max_wait_s=0.10)
        health = self.get_health()
        status, error_code = health if (isinstance(health, tuple) and len(health) == 2) else ('Good', 0)
        self.logger.debug('Health status: %s [%d]', status, error_code)
        if status == _HEALTH_STATUSES[2]:
            self.logger.warning('Trying to reset sensor due to the error. '
                                'Error code: %d', error_code)
            self.reset()
            health = self.get_health()
            status, error_code = health if (isinstance(health, tuple) and len(health) == 2) else ('Good', 0)
            if status == _HEALTH_STATUSES[2]:
                raise RPLidarException('RPLidar hardware failure. '
                                       'Error code: %d' % error_code)
        elif status == _HEALTH_STATUSES[1]:
            self.logger.warning('Warning sensor status detected! '
                                'Error code: %d', error_code)

        mode_cfg = _SCAN_TYPE[scan_type]
        cmd = mode_cfg['byte']
        self.logger.info('starting scan process in %s mode' % scan_type)
        self._reset_capsule_state()

        if 'payload' in mode_cfg:
            self._send_payload_cmd(cmd, mode_cfg['payload'])
        else:
            self._send_cmd(cmd)

        dsize, is_single, dtype = self._read_descriptor()
        if dsize != mode_cfg['size']:
            raise RPLidarException(
                'Wrong scan response length for %s mode: expected %d, got %d'
                % (scan_type, mode_cfg['size'], dsize)
            )
        if is_single:
            raise RPLidarException('Not a multiple response mode')
        if dtype != mode_cfg['response']:
            raise RPLidarException(
                'Wrong response data type for %s mode: expected 0x%02X, got 0x%02X'
                % (scan_type, mode_cfg['response'], dtype)
            )
        self.scanning = [True, dsize, scan_type]
        self._awaiting_first_measure = True

    def reset(self):
        '''Resets sensor core, reverting it to a similar state as it has
        just been powered up, and drains the A1 ASCII boot banner cleanly.'''
        self.logger.info('Reseting the sensor')
        self.scanning[0] = False
        self._awaiting_first_measure = False
        self._reset_capsule_state()
        self._send_cmd(RESET_BYTE)
        time.sleep(2.0)
        self._drain_input(quiet_s=0.10, max_wait_s=0.50)
        self.clean_input()

    def _read_ultra_capsule_packet(self, dsize, timeout_s):
        '''Reads and validates a single 132-byte 0x84 ultra-capsule packet.'''
        raw = self._read_response(dsize, timeout_s=timeout_s)
        try:
            pkt = UltraCapsulePacket.from_bytes(raw)
        except RPLidarException:
            self.checksum_error_count += 1
            raise
        self.valid_packet_count += 1
        return pkt

    def iter_measures(self, scan_type='normal', max_buf_meas=3000):
        '''Iterate over measures. Note that consumer must be fast enough,
        otherwise data will be accumulated inside buffer and consumer will get
        data with increasing lag.

        Parameters
        ----------
        scan_type : str
            'normal', 'force', 'express', or 'boost' (mode 2, 0x84 ultra-capsule).
        max_buf_meas : int or False if you want unlimited buffer
            Maximum number of bytes to be stored inside the buffer. Once
            number exceeds this limit buffer will be emptied out.

        Yields
        ------
        new_scan : bool
            True if measures belongs to a new scan
        quality : int
            Reflected laser pulse strength (nominal 15 for positive 0x82/0x84 returns, 0 if invalid)
        angle : float
            The measure heading angle in degree unit [0, 360)
        distance : float
            Measured object distance related to the sensor's rotation center.
            In millimeter unit. Set to 0 when measure is invalid.
        '''
        if not self.motor_running:
            self.start_motor()
        if not self.scanning[0]:
            self.start(scan_type)
        while True:
            dsize = self.scanning[1]
            active_mode = self.scanning[2]
            if max_buf_meas:
                data_in_buf = self._serial.inWaiting()
                if data_in_buf > max_buf_meas:
                    self.logger.warning(
                        'Too many bytes in the input buffer: %d/%d. '
                        'Cleaning buffer...',
                        data_in_buf, max_buf_meas)
                    self.stop()
                    self.stream_reset_count += 1
                    self.start(active_mode)
                    continue

            stream_timeout = max(2.0, float(self.timeout or 1.0))

            if active_mode in ('normal', 'force'):
                read_timeout = (
                    self.first_measure_timeout
                    if self._awaiting_first_measure
                    else stream_timeout
                )
                raw = self._read_response(dsize, timeout_s=read_timeout)
                self._awaiting_first_measure = False
                self.valid_packet_count += 1
                yield _process_scan(raw)
            elif active_mode == 'boost':
                if self._ultra_queue_idx >= len(self._ultra_queue):
                    if self._ultra_prev_pkt is None:
                        first_timeout = (
                            self.first_measure_timeout
                            if self._awaiting_first_measure
                            else stream_timeout
                        )
                        self._ultra_prev_pkt = self._read_ultra_capsule_packet(
                            dsize, timeout_s=first_timeout
                        )
                        self._awaiting_first_measure = False

                    cur_pkt = self._read_ultra_capsule_packet(
                        dsize, timeout_s=stream_timeout
                    )
                    samples, next_pending = _decode_ultra_capsule_pair(
                        self._ultra_prev_pkt,
                        cur_pkt,
                        pending_sync=self._ultra_pending_sync,
                        is_first_pair=self._ultra_first_pair,
                        angle_offset_deg=self.boost_angle_offset_deg,
                    )
                    self._ultra_prev_pkt = cur_pkt
                    self._ultra_pending_sync = next_pending
                    self._ultra_first_pair = False
                    self._ultra_queue = samples
                    self._ultra_queue_idx = 0

                item = self._ultra_queue[self._ultra_queue_idx]
                self._ultra_queue_idx += 1
                yield item
            elif active_mode == 'express':
                if self.express_trame == 32:
                    self.express_trame = 0
                    if not self.express_data:
                        self.logger.debug('reading first time bytes')
                        first_timeout = (
                            self.first_measure_timeout
                            if self._awaiting_first_measure
                            else stream_timeout
                        )
                        self.express_data = ExpressPacket.from_string(
                            self._read_response(dsize, timeout_s=first_timeout)
                        )
                        self._awaiting_first_measure = False
                        self.valid_packet_count += 1

                    self.express_old_data = self.express_data
                    self.logger.debug('set old_data with start_angle %f',
                                      self.express_old_data.start_angle)
                    self.express_data = ExpressPacket.from_string(
                        self._read_response(dsize, timeout_s=stream_timeout)
                    )
                    self.valid_packet_count += 1
                    self.logger.debug('set new_data with start_angle %f',
                                      self.express_data.start_angle)

                self.express_trame += 1
                self.logger.debug('process scan of frame %d with angle : '
                                  '%f and angle new : %f', self.express_trame,
                                  self.express_old_data.start_angle,
                                  self.express_data.start_angle)
                yield _process_express_scan(self.express_old_data,
                                            self.express_data.start_angle,
                                            self.express_trame)
            else:
                raise RPLidarException('Unsupported active scan mode: %r' % (active_mode,))

    def iter_scans(self, scan_type='normal', max_buf_meas=3000, min_len=5):
        '''Iterate over scans. Note that consumer must be fast enough,
        otherwise data will be accumulated inside buffer and consumer will get
        data with increasing lag.

        Parameters
        ----------
        max_buf_meas : int
            Maximum number of measures to be stored inside the buffer. Once
            numbe exceeds this limit buffer will be emptied out.
        min_len : int
            Minimum number of measures in the scan for it to be yelded.

        Yields
        ------
        scan : list
            List of the measures. Each measurment is tuple with following
            format: (quality, angle, distance). For values description please
            refer to `iter_measures` method's documentation.
        '''
        scan_list = []
        iterator = self.iter_measures(scan_type, max_buf_meas)
        for new_scan, quality, angle, distance in iterator:
            if new_scan:
                if len(scan_list) > min_len:
                    yield scan_list
                scan_list = []
            if distance > 0:
                scan_list.append((quality, angle, distance))


class ExpressPacket(namedtuple('express_packet',
                               'distance angle new_scan start_angle')):
    sync1 = 0xa
    sync2 = 0x5
    sign = {0: 1, 1: -1}

    @classmethod
    def from_string(cls, data):
        packet = bytearray(data)

        if (packet[0] >> 4) != cls.sync1 or (packet[1] >> 4) != cls.sync2:
            raise ValueError('try to parse corrupted data ({})'.format(packet))

        checksum = 0
        for b in packet[2:]:
            checksum ^= b
        if checksum != (packet[0] & 0b00001111) + ((
                        packet[1] & 0b00001111) << 4):
            raise ValueError('Invalid checksum ({})'.format(packet))

        new_scan = packet[3] >> 7
        start_angle = (packet[2] + ((packet[3] & 0b01111111) << 8)) / 64

        d = a = ()
        for i in range(0,80,5):
            d += ((packet[i+4] >> 2) + (packet[i+5] << 6),)
            a += (((packet[i+8] & 0b00001111) + ((
                    packet[i+4] & 0b00000001) << 4))/8*cls.sign[(
                     packet[i+4] & 0b00000010) >> 1],)
            d += ((packet[i+6] >> 2) + (packet[i+7] << 6),)
            a += (((packet[i+8] >> 4) + (
                (packet[i+6] & 0b00000001) << 4))/8*cls.sign[(
                    packet[i+6] & 0b00000010) >> 1],)
        return cls(d, a, new_scan, start_angle)


class UltraCapsulePacket(namedtuple(
    'ultra_capsule_packet',
    'sync_flag start_angle_q6 start_angle_deg ultra_cabins',
)):
    '''Validated 132-byte RPLiDAR 0x84 Ultra-Capsuled scan packet (Boost/Sensitivity/Stability).'''
    sync1 = 0xA
    sync2 = 0x5

    @classmethod
    def from_bytes(cls, data):
        if not isinstance(data, (bytes, bytearray)) or len(data) != ULTRA_CAPSULE_PACKET_LEN:
            raise RPLidarException(
                'Invalid ultra-capsule length: expected %d bytes, got %s'
                % (ULTRA_CAPSULE_PACKET_LEN, len(data) if isinstance(data, (bytes, bytearray)) else type(data).__name__)
            )
        if (data[0] >> 4) != cls.sync1 or (data[1] >> 4) != cls.sync2:
            raise RPLidarException(
                'Invalid ultra-capsule sync nibbles: 0x%02X 0x%02X' % (data[0], data[1])
            )
        checksum = 0
        for b in data[2:]:
            checksum ^= b
        expected = (data[0] & 0x0F) | ((data[1] & 0x0F) << 4)
        if checksum != expected:
            raise RPLidarException(
                'Invalid ultra-capsule checksum: got 0x%02X, expected 0x%02X'
                % (checksum, expected)
            )
        start_sync_q6 = data[2] | (data[3] << 8)
        sync_flag = bool(start_sync_q6 & 0x8000)
        start_angle_q6 = start_sync_q6 & 0x7FFF
        if start_angle_q6 >= 360 * 64:
            raise RPLidarException(
                'Invalid ultra-capsule start angle: q6=%d (>= %d)'
                % (start_angle_q6, 360 * 64)
            )
        ultra_cabins = struct.unpack('<32I', data[4:ULTRA_CAPSULE_PACKET_LEN])
        return cls(
            sync_flag=sync_flag,
            start_angle_q6=start_angle_q6,
            start_angle_deg=start_angle_q6 / 64.0,
            ultra_cabins=ultra_cabins,
        )

    from_string = from_bytes
