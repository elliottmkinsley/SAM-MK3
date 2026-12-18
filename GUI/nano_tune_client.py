from __future__ import annotations

from dataclasses import dataclass
import struct
import time

try:
    import serial
    from serial.tools import list_ports
except Exception:  # noqa: BLE001
    serial = None
    list_ports = None


DESKTOP_PACKET_MARKER = 0xBC

DESKTOP_PING = 0x01
DESKTOP_PONG = 0x02
DESKTOP_SET_FRAME = 0x10
DESKTOP_SET_PID = 0x11
DESKTOP_SET_MODE = 0x12
DESKTOP_STATUS_REQUEST = 0x13
DESKTOP_STATUS_RESPONSE = 0x14
DESKTOP_SAVE_LOOP = 0x20
# Automoton Demos firmware additions (Nano/nano_demo).
DESKTOP_SET_TROT = 0x30
DESKTOP_GET_TROT = 0x31
DESKTOP_TROT_RESPONSE = 0x32
DESKTOP_SET_DRIVE = 0x33
DESKTOP_SET_BOOT = 0x34
DESKTOP_GET_BOOT = 0x35
DESKTOP_BOOT_RESPONSE = 0x36
BOOT_STAND = 1  # power-on: stand still, vision ignored
DESKTOP_ACK = 0x7E

ACK_OK = 0
ACK_BAD_LENGTH = 1
ACK_BAD_VALUE = 2
ACK_BAD_MODE = 3

NANO_MODE_HOME = 0
NANO_MODE_STANDING = 1
NANO_MODE_STRAIGHT_LOOP = 2
NANO_MODE_RIGHT_LOOP = 3
NANO_MODE_LEFT_LOOP = 4
NANO_MODE_DESKTOP_BALANCE = 5
NANO_MODE_AUTO_FOLLOW = 6
NANO_MODE_FAST_TROT = 7
NANO_MODE_DEMO_SEEK = 8
NANO_MODE_DEMO_TRICKS = 9
SAVED_LOOP_FRAME_COUNT = 8


@dataclass
class NanoPidValues:
    kp_pitch: float = 0.3
    kd_pitch: float = 0.04
    kp_roll: float = 0.3
    kd_roll: float = 0.04


@dataclass
class TrotParams:
    cycle_ms: int = 440
    lift_deg: float = 30.0
    fwd_deg: float = 22.0
    back_deg: float = 14.0
    duty: float = 0.56


@dataclass
class NanoStatus:
    mode: int
    pid: NanoPidValues
    filtered_pitch: float
    filtered_roll: float
    pitch_error: float
    roll_error: float
    correction_pitch: float
    correction_roll: float
    stream_active: bool
    frame_age_ms: int
    desktop_timeout_ms: int


class NanoTuneClient:
    def __init__(self, baudrate: int = 115200) -> None:
        self.baudrate = int(baudrate)
        self._ser = None
        self.port_name: str | None = None
        self.last_error: str = ""

    @property
    def available(self) -> bool:
        return serial is not None and list_ports is not None

    @property
    def connected(self) -> bool:
        return self._ser is not None

    def list_ports(self) -> list[str]:
        if not self.available:
            return []
        try:
            return [str(p.device) for p in list_ports.comports()]
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            return []

    def close(self) -> None:
        ser = self._ser
        self._ser = None
        self.port_name = None
        if ser is None:
            return
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass

    def connect(
        self,
        port: str,
        *,
        settle_s: float = 2.2,
        handshake_timeout_s: float = 4.0,
    ) -> bool:
        self.close()
        if not self.available:
            self.last_error = "pyserial is not installed"
            return False
        try:
            ser = serial.Serial(
                port=str(port),
                baudrate=int(self.baudrate),
                timeout=0.15,
                write_timeout=0.15,
            )
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            return False

        self._ser = ser
        self.port_name = str(port)
        self.last_error = ""

        time.sleep(max(0.0, float(settle_s)))
        try:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
        except Exception:  # noqa: BLE001
            pass
        return self.ping(timeout_s=float(handshake_timeout_s))

    def connect_ble(self, address: str, *, handshake_timeout_s: float = 3.0) -> bool:
        """Connect over Bluetooth (Automoton Demos firmware). Same packets as USB."""
        self.close()
        try:
            from ble_transport import BleSerial
            ser = BleSerial(address)
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"Bluetooth connect failed: {exc}"
            return False
        self._ser = ser
        self.port_name = f"BLE {address}"
        self.last_error = ""
        return self.ping(timeout_s=float(handshake_timeout_s))

    def ping(self, *, timeout_s: float = 1.5) -> bool:
        packet = self._exchange(DESKTOP_PING, b"", expected_types={DESKTOP_PONG}, timeout_s=timeout_s)
        return packet is not None

    def set_mode(self, mode: int) -> bool:
        if int(mode) not in {
            NANO_MODE_HOME,
            NANO_MODE_STANDING,
            NANO_MODE_STRAIGHT_LOOP,
            NANO_MODE_RIGHT_LOOP,
            NANO_MODE_LEFT_LOOP,
            NANO_MODE_DESKTOP_BALANCE,
            NANO_MODE_AUTO_FOLLOW,
            NANO_MODE_FAST_TROT,
            NANO_MODE_DEMO_SEEK,
            NANO_MODE_DEMO_TRICKS,
        }:
            self.last_error = f"unsupported mode {mode}"
            return False
        packet = self._exchange(DESKTOP_SET_MODE, bytes([int(mode) & 0xFF]), expected_types={DESKTOP_ACK})
        return self._ack_is_ok(packet, DESKTOP_SET_MODE)

    def send_frame(self, positions: list[int]) -> bool:
        if self._ser is None:
            self.last_error = "not connected"
            return False
        if len(positions) != 8:
            self.last_error = "expected 8 servo positions"
            return False
        frame = bytes(max(0, min(180, int(v))) for v in positions)
        return self._write_packet(DESKTOP_SET_FRAME, frame)

    def set_pid(self, pid: NanoPidValues) -> bool:
        payload = struct.pack(
            "<ffff",
            float(pid.kp_pitch),
            float(pid.kd_pitch),
            float(pid.kp_roll),
            float(pid.kd_roll),
        )
        packet = self._exchange(DESKTOP_SET_PID, payload, expected_types={DESKTOP_ACK})
        return self._ack_is_ok(packet, DESKTOP_SET_PID)

    def request_status(self, *, timeout_s: float = 0.5) -> NanoStatus | None:
        packet = self._exchange(
            DESKTOP_STATUS_REQUEST,
            b"",
            expected_types={DESKTOP_STATUS_RESPONSE},
            timeout_s=timeout_s,
        )
        if packet is None:
            return None
        _msg_type, payload = packet
        if len(payload) != 1 + (10 * 4) + 1 + 2 + 2:
            self.last_error = f"unexpected status payload length {len(payload)}"
            return None
        mode = int(payload[0])
        values = struct.unpack("<ffffffffffBHH", payload[1:])
        self.last_error = ""
        return NanoStatus(
            mode=mode,
            pid=NanoPidValues(
                kp_pitch=float(values[0]),
                kd_pitch=float(values[1]),
                kp_roll=float(values[2]),
                kd_roll=float(values[3]),
            ),
            filtered_pitch=float(values[4]),
            filtered_roll=float(values[5]),
            pitch_error=float(values[6]),
            roll_error=float(values[7]),
            correction_pitch=float(values[8]),
            correction_roll=float(values[9]),
            stream_active=bool(values[10]),
            frame_age_ms=int(values[11]),
            desktop_timeout_ms=int(values[12]),
        )

    # ---- Fast trot (Automoton Demos firmware only) ----
    def set_trot(self, params: TrotParams, *, save: bool = False) -> bool:
        payload = struct.pack(
            "<HffffB",
            max(0, min(65535, int(params.cycle_ms))),
            float(params.lift_deg),
            float(params.fwd_deg),
            float(params.back_deg),
            float(params.duty),
            1 if save else 0,
        )
        packet = self._exchange(DESKTOP_SET_TROT, payload, expected_types={DESKTOP_ACK}, timeout_s=1.5)
        return self._ack_is_ok(packet, DESKTOP_SET_TROT)

    def get_trot(self) -> TrotParams | None:
        packet = self._exchange(DESKTOP_GET_TROT, b"", expected_types={DESKTOP_TROT_RESPONSE}, timeout_s=0.6)
        if packet is None:
            return None
        _t, payload = packet
        if len(payload) != 18:
            self.last_error = f"unexpected trot payload length {len(payload)}"
            return None
        cycle, lift, fwd, back, duty = struct.unpack("<Hffff", payload)
        return TrotParams(int(cycle), float(lift), float(fwd), float(back), float(duty))

    def set_boot_program(self, program: int) -> bool:
        packet = self._exchange(DESKTOP_SET_BOOT, bytes([int(program) & 0xFF]), expected_types={DESKTOP_ACK}, timeout_s=1.5)
        return self._ack_is_ok(packet, DESKTOP_SET_BOOT)

    def get_boot_program(self) -> int | None:
        packet = self._exchange(DESKTOP_GET_BOOT, b"", expected_types={DESKTOP_BOOT_RESPONSE}, timeout_s=0.8)
        if packet is None or len(packet[1]) < 1:
            return None
        return int(packet[1][0])

    def set_drive(self, speed: float, turn: float) -> bool:
        payload = struct.pack("<ff", float(speed), float(turn))
        packet = self._exchange(DESKTOP_SET_DRIVE, payload, expected_types={DESKTOP_ACK}, timeout_s=0.6)
        return self._ack_is_ok(packet, DESKTOP_SET_DRIVE)

    def save_turn_profiles_to_robot(
        self,
        straight_frames: list[list[int]],
        right_frames: list[list[int]],
        left_frames: list[list[int]],
        *,
        pid: NanoPidValues,
        frame_interval_ms: int,
    ) -> bool:
        frame_bytes: list[int] = []
        for label, frames in (
            ("straight", straight_frames),
            ("right", right_frames),
            ("left", left_frames),
        ):
            if len(frames) != SAVED_LOOP_FRAME_COUNT:
                self.last_error = f"expected exactly {SAVED_LOOP_FRAME_COUNT} {label} loop frames"
                return False
            for frame in frames:
                if len(frame) != 8:
                    self.last_error = f"each {label} loop frame must contain 8 servo values"
                    return False
                frame_bytes.extend(max(0, min(180, int(v))) for v in frame)
        interval_ms = max(20, min(2000, int(frame_interval_ms)))
        payload = struct.pack(
            "<Hffff",
            interval_ms,
            float(pid.kp_pitch),
            float(pid.kd_pitch),
            float(pid.kp_roll),
            float(pid.kd_roll),
        ) + bytes(frame_bytes)
        packet = self._exchange(DESKTOP_SAVE_LOOP, payload, expected_types={DESKTOP_ACK}, timeout_s=2.0)
        return self._ack_is_ok(packet, DESKTOP_SAVE_LOOP)

    def _ack_is_ok(self, packet: tuple[int, bytes] | None, expected_type: int) -> bool:
        if packet is None:
            return False
        _msg_type, payload = packet
        if len(payload) != 2 or payload[0] != expected_type:
            self.last_error = "unexpected acknowledgement payload"
            return False
        status = int(payload[1])
        if status == ACK_OK:
            self.last_error = ""
            return True
        if status == ACK_BAD_LENGTH:
            self.last_error = "device rejected packet length"
        elif status == ACK_BAD_VALUE:
            self.last_error = "device rejected one or more values"
        elif status == ACK_BAD_MODE:
            self.last_error = "device rejected mode"
        else:
            self.last_error = f"device returned ack status {status}"
        return False

    def _write_packet(self, msg_type: int, payload: bytes) -> bool:
        if self._ser is None:
            self.last_error = "not connected"
            return False
        if len(payload) > 255:
            self.last_error = "payload too large"
            return False
        packet = bytes(
            [
                DESKTOP_PACKET_MARKER,
                int(msg_type) & 0xFF,
                len(payload) & 0xFF,
                *payload,
                self._checksum(int(msg_type), payload),
            ]
        )
        try:
            self._ser.write(packet)
            self._ser.flush()
            self.last_error = ""
            return True
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            self.close()
            return False

    def _exchange(
        self,
        msg_type: int,
        payload: bytes,
        *,
        expected_types: set[int],
        timeout_s: float = 1.0,
    ) -> tuple[int, bytes] | None:
        if self._ser is None:
            self.last_error = "not connected"
            return None
        try:
            self._ser.reset_input_buffer()
        except Exception:  # noqa: BLE001
            pass
        if not self._write_packet(msg_type, payload):
            return None
        return self._read_packet(expected_types=expected_types, timeout_s=timeout_s)

    def _read_packet(self, *, expected_types: set[int], timeout_s: float) -> tuple[int, bytes] | None:
        if self._ser is None:
            self.last_error = "not connected"
            return None
        deadline = time.monotonic() + max(0.1, float(timeout_s))
        while time.monotonic() < deadline:
            try:
                marker = self._ser.read(1)
            except Exception as exc:  # noqa: BLE001
                self.last_error = str(exc)
                self.close()
                return None
            if not marker:
                continue
            if marker[0] != DESKTOP_PACKET_MARKER:
                continue
            try:
                header = self._ser.read(2)
            except Exception as exc:  # noqa: BLE001
                self.last_error = str(exc)
                self.close()
                return None
            if len(header) != 2:
                continue
            msg_type = int(header[0])
            payload_len = int(header[1])
            payload = self._ser.read(payload_len)
            checksum = self._ser.read(1)
            if len(payload) != payload_len or len(checksum) != 1:
                continue
            if checksum[0] != self._checksum(msg_type, payload):
                continue
            if msg_type in expected_types:
                self.last_error = ""
                return msg_type, payload
        self.last_error = "timed out waiting for device response"
        return None

    @staticmethod
    def _checksum(msg_type: int, payload: bytes) -> int:
        return (int(msg_type) + len(payload) + sum(payload)) & 0xFF
