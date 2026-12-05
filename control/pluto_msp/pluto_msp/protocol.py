"""
MSP v1 protocol as implemented by Magis V2 (io/serial_msp.cpp, commit 5982032).

Only commands whose firmware handler was inspected are listed. Payload layouts
are the firmware's, not those assumed by older client code (e.g. MSP_ANALOG is
10 bytes in Magis V2, not 1 byte).
"""
import math
import struct
from dataclasses import dataclass
from enum import IntEnum

# --- command ids (firmware #defines) ---
MSP_SONAR_ALTITUDE = 58  # ToF firmware variant returns mm, tilt cosine × 10000, sample sequence
MSP_RX_CONFIG = 44
MSP_STATUS = 101
MSP_RAW_IMU = 102
MSP_PLUTO_BARO_ALTITUDE = 230
MSP_PLUTO_ALTITUDE_STATUS = 231
MSP_PLUTO_ALTITUDE_RC = 232
MSP_PLUTO_LOOP_STATS = 233   # loop timing and MSP receive health (this project's Primus V5 build)
MSP_MOTOR = 104
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_RC_TUNING = 111
MSP_SET_RAW_RC = 200
MSP_ACC_CALIBRATION = 205
MSP_MAG_CALIBRATION = 206
MSP_SET_COMMAND = 217        # Drona: firmware take-off / land / flip
MSP_ACC_TRIM = 240
MSP_SET_ACC_TRIM = 239
MSP_EEPROM_WRITE = 250
MSP_FLIGHT_STATUS = 255

# MSP_SET_COMMAND values (command/command.h)
CMD_NONE, CMD_TAKE_OFF, CMD_LAND = 0, 1, 2

# flightIndicatorFlag bits (config/runtime_config.h FlightStatus_e), first u16 of MSP_STATUS
FSI_ACCEL_GYRO_CALIBRATION = 1 << 0
FSI_MAG_CALIBRATION = 1 << 1
FSI_CRASH = 1 << 2
FSI_LOW_BATTERY = 1 << 3
FSI_LOW_BATTERY_IN_FLIGHT = 1 << 4
FSI_SIGNAL_LOSS = 1 << 5
FSI_NOT_OK_TO_ARM = 1 << 6
FSI_OK_TO_ARM = 1 << 7
FSI_ARMED = 1 << 8


ALTITUDE_PROTOCOL_VERSION = 2
MAX_ALTITUDE_WAYPOINTS = 8
MAX_ALTITUDE_OFFSET_MM = 300


class AltitudeState(IntEnum):
    IDLE = 0
    PENDING = 1
    RUNNING = 2
    COMPLETE = 3
    CANCELLED = 4
    REJECTED = 5
    EXPIRED = 6
    UNREACHED = 7


def encode(cmd: int, payload: bytes = b"") -> bytes:
    """Build a request frame: $M< len cmd payload xor."""
    body = bytes([len(payload) & 0xFF, cmd & 0xFF]) + payload
    c = 0
    for b in body:
        c ^= b
    return b"$M<" + body + bytes([c])


def encode_raw_rc(roll, pitch, throttle, yaw, aux1, aux2, aux3, aux4) -> bytes:
    """MSP_SET_RAW_RC. Channel order on the wire is R, P, T, Y, AUX1..4 (firmware rcmap AETR1234)."""
    return encode(MSP_SET_RAW_RC, struct.pack("<8H", *(int(v) for v in
                                                       (roll, pitch, throttle, yaw, aux1, aux2, aux3, aux4))))


def quantize_waypoints(offsets_m, durations_s):
    if not 1 <= len(offsets_m) <= MAX_ALTITUDE_WAYPOINTS or len(offsets_m) != len(durations_s):
        raise ValueError("Provide 1–8 matching altitude offsets and durations.")
    points = []
    previous = 0
    for offset, duration in zip(offsets_m, durations_s):
        if (not math.isfinite(offset) or abs(offset) > 0.300001
                or not math.isfinite(duration) or not 0.5 <= duration <= 10.0):
            raise ValueError("Each offset must be within ±0.30 m and each duration within 0.5–10 s.")
        offset_mm, duration_ms = round(offset * 1000), round(duration * 1000)
        if abs(offset_mm - previous) * 1571 > 150 * duration_ms:
            raise ValueError("Waypoint leg exceeds the 0.15 m/s peak climb or descent rate.")
        points.append((offset_mm, duration_ms))
        previous = offset_mm
    return tuple(points)


def encode_altitude_rc(channels, run_id: int, points=()) -> bytes:
    payload = struct.pack("<8HI", *channels, run_id)
    if points:
        payload += bytes([len(points)]) + b"".join(struct.pack("<hH", *point) for point in points)
    return encode(MSP_PLUTO_ALTITUDE_RC, payload)


def encode_set_command(command: int) -> bytes:
    # Firmware reads read16() into a uint8_t; a 2-byte payload is the well-defined form.
    return encode(MSP_SET_COMMAND, struct.pack("<H", command))


class Parser:
    """Incremental parser for reply frames ($M> ok, $M! error)."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"$M")
            if i < 0:
                # A TCP read can end between the first two header bytes.
                self.buf[:] = b"$" if self.buf.endswith(b"$") else b""
                break
            if i:
                del self.buf[:i]
            if len(self.buf) < 6:
                break
            direction, n, cmd = self.buf[2], self.buf[3], self.buf[4]
            if direction not in (ord(">"), ord("!")):
                del self.buf[:2]
                continue
            if len(self.buf) < 6 + n:
                break
            payload = bytes(self.buf[5:5 + n])
            c = 0
            for b in self.buf[3:5 + n]:
                c ^= b
            ok_crc = c == self.buf[5 + n]
            del self.buf[:6 + n]
            if ok_crc:
                out.append((cmd, direction == ord(">"), payload))
            else:
                self.crc_errors += 1
        return out


@dataclass
class Telemetry:
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    heading_deg: float = 0.0
    alt_cm: int = 0
    vario_cm_s: int = 0
    altitude_samples: int = 0
    altitude_received_at: float = -float("inf")
    rc_tuning: tuple[int, int] | None = None
    rc_mid: int | None = None
    baro_cm: int = 0
    baro_sample_ms: int = 0
    altitude_state: AltitudeState | None = None
    altitude_id: int = 0
    altitude_offset_mm: int = 0
    altitude_reached: int = 0
    altitude_status_received_at: float = -float("inf")
    status_samples: int = 0
    status_received_at: float = 0.0
    attitude_received_at: float = 0.0
    imu_received_at: float = 0.0
    tof_mm: int = 0
    tof_cosine: float = 0.0
    tof_sequence: int | None = None
    vbat_mv: int = 0
    current_ma: int = 0
    mah_drawn: int = 0
    mah_remaining: int = 0
    soc_pct: int = 0
    battery_warning: int = 0
    flight_flags: int = 0
    i2c_errors: int = 0
    sensors: int = 0
    loop_cycle_us: int = 0
    loop_cycle_max_us: int = 0      # peak since the previous MSP_PLUTO_LOOP_STATS reply
    looptime_us: int = 0            # configured control period
    uart_rx_dropped: int = 0        # bytes dropped by a full UART RX ring (cumulative, saturating)
    msp_rx_backlog_max: int = 0     # peak unread MSP RX bytes since the previous reply
    loop_stats_samples: int = 0
    rc: tuple = ()          # firmware rcData order: R, P, Y, T, AUX1..
    motors: tuple = ()
    acc: tuple = ()
    gyro: tuple = ()
    mag: tuple = ()
    stamp: float = 0.0

    @property
    def armed(self):
        return bool(self.flight_flags & FSI_ARMED)

    @property
    def ok_to_arm(self):
        return bool(self.flight_flags & FSI_OK_TO_ARM)


def decode_into(t: Telemetry, cmd: int, p: bytes) -> bool:
    """Decode one reply payload into Telemetry. Returns True if recognised."""
    try:
        if cmd == MSP_ATTITUDE:
            r, pi, h = struct.unpack_from("<hhh", p)
            t.roll_deg, t.pitch_deg, t.heading_deg = r / 10.0, pi / 10.0, float(h)
        elif cmd == MSP_ALTITUDE:
            t.alt_cm, t.vario_cm_s = struct.unpack_from("<ih", p)
            t.altitude_samples += 1
        elif cmd == MSP_PLUTO_BARO_ALTITUDE:
            t.baro_cm, t.baro_sample_ms = struct.unpack("<iI", p)
        elif cmd == MSP_PLUTO_ALTITUDE_STATUS:
            version, state, run_id, offset_mm, reached = struct.unpack("<BBIhB", p)
            if (version != ALTITUDE_PROTOCOL_VERSION or abs(offset_mm) > MAX_ALTITUDE_OFFSET_MM
                    or reached > MAX_ALTITUDE_WAYPOINTS or (state == AltitudeState.IDLE) != (run_id == 0)
                    or (state in (AltitudeState.IDLE, AltitudeState.PENDING) and (offset_mm or reached))
                    or (state == AltitudeState.COMPLETE and reached == 0)):
                return False
            t.altitude_state, t.altitude_id = AltitudeState(state), run_id
            t.altitude_offset_mm, t.altitude_reached = offset_mm, reached
        elif cmd == MSP_SONAR_ALTITUDE:
            if len(p) != 8:
                return False  # Stock 4-byte sonar reply is a different format.
            t.tof_mm, cosine, t.tof_sequence = struct.unpack("<HHI", p)
            t.tof_cosine = cosine / 10000.0
        elif cmd == MSP_PLUTO_LOOP_STATS:
            if len(p) != 10 or p[0] != 1:
                return False
            (t.loop_cycle_us, t.loop_cycle_max_us, t.looptime_us,
             t.uart_rx_dropped, t.msp_rx_backlog_max) = struct.unpack_from("<HHHHB", p, 1)
            t.loop_stats_samples += 1
        elif cmd == MSP_ANALOG:
            (t.vbat_mv, t.current_ma, t.mah_drawn, t.mah_remaining,
             t.soc_pct, t.battery_warning) = struct.unpack_from("<HHHHBB", p)
        elif cmd == MSP_STATUS:
            t.flight_flags, t.i2c_errors, t.sensors = struct.unpack_from("<HHH", p)
            t.status_samples += 1
        elif cmd == MSP_RC_TUNING:
            t.rc_tuning = struct.unpack_from("<BB", p)
        elif cmd == MSP_RX_CONFIG:
            t.rc_mid = struct.unpack_from("<H", p, 3)[0]
        elif cmd == MSP_RC:
            t.rc = struct.unpack_from(f"<{len(p) // 2}H", p)
        elif cmd == MSP_MOTOR:
            t.motors = struct.unpack_from("<8H", p)
        elif cmd == MSP_RAW_IMU:
            v = struct.unpack_from("<9h", p)
            t.acc, t.gyro, t.mag = v[0:3], v[3:6], v[6:9]
        else:
            return False
        return True
    except (struct.error, ValueError):
        return False
