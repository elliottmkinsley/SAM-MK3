from __future__ import annotations

import time

try:
    import serial
    from serial.tools import list_ports
except Exception:  # noqa: BLE001
    serial = None
    list_ports = None


LIVE_PREVIEW_FRAME_MARKER = 0xAB
LIVE_PREVIEW_PING = 0xAD
LIVE_PREVIEW_PONG = 0xAE


class LivePreviewClient:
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
        handshake_timeout_s: float = 6.0,
        retry_interval_s: float = 0.25,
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

        # Opening the USB serial port typically resets the Uno.
        time.sleep(max(0.0, float(settle_s)))
        try:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
        except Exception:  # noqa: BLE001
            pass
        return self.ping(
            timeout_s=float(handshake_timeout_s),
            retry_interval_s=float(retry_interval_s),
        )

    def ping(self, *, timeout_s: float = 1.0, retry_interval_s: float = 0.2) -> bool:
        if self._ser is None:
            self.last_error = "not connected"
            return False
        deadline = time.monotonic() + max(0.2, float(timeout_s))
        last_resp = b""
        while time.monotonic() < deadline:
            try:
                self._ser.write(bytes([LIVE_PREVIEW_PING]))
                self._ser.flush()
                time.sleep(max(0.01, min(0.05, float(retry_interval_s) * 0.2)))
                resp = self._ser.read(1)
            except Exception as exc:  # noqa: BLE001
                self.last_error = str(exc)
                self.close()
                return False
            if resp == bytes([LIVE_PREVIEW_PONG]):
                self.last_error = ""
                return True
            if resp:
                last_resp = resp
            time.sleep(max(0.05, float(retry_interval_s)))
        if last_resp:
            self.last_error = f"device responded with unexpected byte 0x{last_resp[0]:02X}"
        else:
            self.last_error = "device did not acknowledge live preview. Check COM port and upload the updated RobotControllerSimple sketch."
        return False

    def send_frame(self, positions: list[int]) -> bool:
        if self._ser is None:
            self.last_error = "not connected"
            return False
        if len(positions) != 8:
            self.last_error = "expected 8 servo positions"
            return False

        frame = [max(0, min(180, int(v))) for v in positions]
        checksum = sum(frame) & 0xFF
        packet = bytes([LIVE_PREVIEW_FRAME_MARKER, *frame, checksum])
        try:
            self._ser.write(packet)
            self._ser.flush()
            self.last_error = ""
            return True
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            self.close()
            return False
