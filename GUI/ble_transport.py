"""Bluetooth LE link to the robot's Nano, shaped like a pyserial port.

The Nano (firmware/Nano/nano_demo/ble_link.ino) exposes a Nordic-UART-
style service. Bytes written to RX reach the same 0xBC packet parser the
USB cable feeds; replies come back as notifications on TX. Because this
class offers write()/read()/flush()/reset_input_buffer()/close() with
pyserial semantics, NanoTuneClient uses it exactly like a COM port.

bleak is asyncio-based, so a private event loop runs in a daemon thread
and the blocking methods here hop onto it.
"""
from __future__ import annotations

import asyncio
import threading
import time

try:
    from bleak import BleakClient, BleakScanner
except Exception:  # noqa: BLE001
    BleakClient = None
    BleakScanner = None

ROBOT_NAME = "Automoton"
UART_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
UART_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # PC -> Nano (write)
UART_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # Nano -> PC (notify)
CHUNK = 20  # default ATT MTU (23) - 3


def ble_available() -> bool:
    return BleakClient is not None


class _Loop:
    """One shared asyncio loop in a background thread."""

    _instance: "_Loop | None" = None

    def __init__(self) -> None:
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True, name="ble-loop").start()

    @classmethod
    def get(cls) -> "_Loop":
        if cls._instance is None:
            cls._instance = _Loop()
        return cls._instance

    def run(self, coro, timeout: float):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)

    def submit(self, coro):
        return asyncio.run_coroutine_threadsafe(coro, self.loop)


def start_scan(seconds: float = 4.0):
    """Start a background scan. Returns a Future -> list[(name, address)]."""

    async def _scan():
        found = await BleakScanner.discover(timeout=seconds, return_adv=True)
        out = []
        for dev, adv in found.values():
            name = adv.local_name or dev.name or ""
            uuids = [u.lower() for u in (adv.service_uuids or [])]
            if name.startswith(ROBOT_NAME) or UART_SERVICE in uuids:
                out.append((name or ROBOT_NAME, dev.address))
        return out

    return _Loop.get().submit(_scan())


class BleSerial:
    """Minimal pyserial look-alike over the robot's BLE UART service."""

    def __init__(self, address: str, *, timeout: float = 0.15, connect_timeout: float = 12.0) -> None:
        if BleakClient is None:
            raise RuntimeError("bleak is not installed (py -3.13 -m pip install bleak)")
        self.timeout = float(timeout)
        self.address = address
        self._buf = bytearray()
        self._cv = threading.Condition()
        self._lost = False
        self._loop = _Loop.get()
        self._client = BleakClient(address, disconnected_callback=self._on_disconnect)
        self._loop.run(self._open(), timeout=connect_timeout)

    async def _open(self) -> None:
        await self._client.connect()
        await self._client.start_notify(UART_TX, self._on_notify)

    def _on_notify(self, _sender, data: bytearray) -> None:
        with self._cv:
            self._buf += data
            self._cv.notify_all()

    def _on_disconnect(self, _client) -> None:
        with self._cv:
            self._lost = True
            self._cv.notify_all()

    @property
    def is_open(self) -> bool:
        return not self._lost and self._client.is_connected

    # ---- pyserial-style API used by NanoTuneClient ----
    def write(self, data: bytes) -> int:
        if not self.is_open:
            raise OSError("Bluetooth link lost")
        data = bytes(data)

        async def _send():
            for i in range(0, len(data), CHUNK):
                await self._client.write_gatt_char(UART_RX, data[i:i + CHUNK], response=True)

        self._loop.run(_send(), timeout=3.0)
        return len(data)

    def read(self, n: int = 1) -> bytes:
        deadline = time.monotonic() + self.timeout
        with self._cv:
            while len(self._buf) < n and not self._lost:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cv.wait(remaining)
            if self._lost and not self._buf:
                raise OSError("Bluetooth link lost")
            out = bytes(self._buf[:n])
            del self._buf[:n]
            return out

    def flush(self) -> None:
        pass  # writes complete synchronously (write-with-response)

    def reset_input_buffer(self) -> None:
        with self._cv:
            self._buf.clear()

    def reset_output_buffer(self) -> None:
        pass

    def close(self) -> None:
        try:
            if self._client.is_connected:
                self._loop.run(self._client.disconnect(), timeout=4.0)
        except Exception:  # noqa: BLE001
            pass
        self._lost = True
