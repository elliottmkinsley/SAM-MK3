"""Automoton Walk Studio - the quiet GUI.

One window, three jobs:
  1. Drive  - stand / walk / stop, speed + turn sliders, run the demos,
              hand over to real vision follow, choose the power-on program.
  2. Gait   - tune the fast trot (cycle, lift, reach, push, duty) live,
              then save it to the Nano so it survives power-off.
  3. Status - one line at the bottom. That's it.

Connects over Bluetooth (no cable) or USB - same features either way.

Needs the Automoton Demos Nano firmware (firmware/Nano/nano_demo).
The old full tuner is still here as qt_recording_nano.py ("Advanced").

Run:  py -3.13 walk_studio.py
"""
from __future__ import annotations

import subprocess
import sys
from dataclasses import asdict
from pathlib import Path

from PySide6.QtCore import QSettings, Qt, QTimer
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

import ble_transport
from nano_tune_client import (
    BOOT_STAND,
    NANO_MODE_AUTO_FOLLOW,
    NANO_MODE_DEMO_SEEK,
    NANO_MODE_DEMO_TRICKS,
    NANO_MODE_FAST_TROT,
    NANO_MODE_HOME,
    NANO_MODE_STANDING,
    NanoTuneClient,
    TrotParams,
)

MODE_NAMES = {
    0: "Home", 1: "Standing", 2: "Saved loop", 3: "Saved right", 4: "Saved left",
    5: "Desktop stream", 6: "Auto follow", 7: "Fast trot", 8: "Demo: Seek", 9: "Demo: Tricks",
}

# Power-on choices (saved on the robot). Value = firmware boot program.
BOOT_CHOICES = [
    ("Stand still", BOOT_STAND),
    ("Demo 1 · Seek", NANO_MODE_DEMO_SEEK),
    ("Demo 2 · Tricks", NANO_MODE_DEMO_TRICKS),
    ("Vision follow (real)", NANO_MODE_AUTO_FOLLOW),
    ("Trot forward", NANO_MODE_FAST_TROT),
]

# Presets. MG996R @ 5 V is ~0.16 s / 60 deg, which puts the floor around
# a 340 ms cycle; below that the servos can't finish the swing.
PRESETS: dict[str, TrotParams] = {
    "Safe": TrotParams(600, 28.0, 20.0, 10.0, 0.60),
    "Fast": TrotParams(440, 30.0, 22.0, 14.0, 0.56),
    "Max": TrotParams(360, 32.0, 25.0, 18.0, 0.52),
}

# (key, label, min, max, scale, unit). Sliders are ints; value = int / scale.
GAIT_FIELDS = [
    ("cycle_ms", "Cycle", 250, 1200, 1, "ms"),
    ("lift_deg", "Lift", 0, 35, 1, "°"),
    ("fwd_deg", "Reach forward", 0, 25, 1, "°"),
    ("back_deg", "Push back", 0, 40, 1, "°"),
    ("duty", "Stance duty", 50, 75, 100, ""),
]

STYLE = """
QWidget { background: #15181d; color: #d9dde3; font-size: 13px; }
QFrame#card { background: #1d2128; border: 1px solid #2a2f38; border-radius: 10px; }
QFrame#card QLabel, QFrame#card QSlider { background: transparent; }
QLabel#h { font-size: 12px; color: #8a93a1; letter-spacing: 1px; }
QLabel#title { font-size: 18px; font-weight: 600; color: #f1f3f6; }
QLabel#value { color: #f1f3f6; font-family: Consolas, monospace; min-width: 56px; }
QLabel#estimate { color: #7fd1a8; }
QPushButton { background: #2a2f38; border: 1px solid #353b46; border-radius: 7px; padding: 8px 12px; }
QPushButton:hover { background: #333944; }
QPushButton:disabled { color: #59606b; background: #1f232a; }
QPushButton#go { background: #1f6f4a; border-color: #28875b; font-weight: 600; }
QPushButton#go:hover { background: #24805a; }
QPushButton#stop { background: #7a2b2b; border-color: #943535; font-weight: 600; }
QPushButton#stop:hover { background: #8c3232; }
QPushButton#demo { background: #2b3f6b; border-color: #36508a; }
QPushButton#demo:hover { background: #33497c; }
QComboBox { background: #2a2f38; border: 1px solid #353b46; border-radius: 6px; padding: 5px 8px; }
QSlider::groove:horizontal { height: 4px; background: #2f3540; border-radius: 2px; }
QSlider::sub-page:horizontal { background: #4a8fe0; border-radius: 2px; }
QSlider::handle:horizontal { background: #e7ebf0; width: 14px; margin: -6px 0; border-radius: 7px; }
QLabel#status { color: #8a93a1; padding: 4px 2px; }
QPushButton#vision { background: #4a3a14; border-color: #6b5418; }
QPushButton#vision:hover { background: #5a4719; }
"""


def card(title: str) -> tuple[QFrame, QVBoxLayout]:
    frame = QFrame()
    frame.setObjectName("card")
    lay = QVBoxLayout(frame)
    lay.setContentsMargins(16, 14, 16, 16)
    lay.setSpacing(10)
    h = QLabel(title.upper())
    h.setObjectName("h")
    lay.addWidget(h)
    return frame, lay


class WalkStudio(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Automoton Walk Studio")
        self.client = NanoTuneClient()
        self.settings = QSettings("Automoton", "WalkStudio")
        self._scan_future = None
        self._applying = False
        self._sliders: dict[str, tuple[QSlider, QLabel, int]] = {}

        root = QWidget()
        outer = QVBoxLayout(root)
        outer.setContentsMargins(16, 14, 16, 10)
        outer.setSpacing(12)
        outer.addLayout(self._build_header())

        body = QHBoxLayout()
        body.setSpacing(12)
        body.addWidget(self._build_drive(), 1)
        body.addWidget(self._build_gait(), 1)
        outer.addLayout(body, 1)

        self.status = QLabel("Not connected.")
        self.status.setObjectName("status")
        outer.addWidget(self.status)
        self.setCentralWidget(root)

        # Debounced live apply of gait + drive changes.
        self._gait_timer = QTimer(self, singleShot=True, interval=250, timeout=self.push_gait)
        self._drive_timer = QTimer(self, singleShot=True, interval=120, timeout=self.push_drive)
        self._poll = QTimer(self, interval=1000, timeout=self.poll_status)
        self._scan_timer = QTimer(self, interval=150, timeout=self._check_scan)

        for key, fn in (("Space", self.stop), ("W", self.walk), ("H", self.stand), ("1", self.demo_seek), ("2", self.demo_tricks)):
            QShortcut(QKeySequence(key), self, activated=fn)

        self.load_preset("Fast")
        self._set_connected(False)
        self.refresh_ports()   # also starts a Bluetooth scan

    # ------------------------------------------------------------------ UI
    def _build_header(self) -> QHBoxLayout:
        row = QHBoxLayout()
        title = QLabel("Automoton Walk Studio")
        title.setObjectName("title")
        row.addWidget(title)
        row.addStretch(1)
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(260)
        refresh = QPushButton("Scan")
        refresh.setToolTip("Search for the robot over Bluetooth and list USB ports")
        refresh.clicked.connect(self.refresh_ports)
        self.scan_btn = refresh
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_connection)
        adv = QPushButton("Advanced…")
        adv.setToolTip("Open the original full tuner (PID, keyframe loops, telemetry).\nDisconnects here first.")
        adv.clicked.connect(self.open_advanced)
        for w in (self.port_combo, refresh, self.connect_btn, adv):
            row.addWidget(w)
        return row

    def _build_drive(self) -> QFrame:
        frame, lay = card("Drive")
        grid = QGridLayout()
        grid.setSpacing(8)
        self.walk_btn = QPushButton("▶  Walk   (W)")
        self.walk_btn.setObjectName("go")
        self.stop_btn = QPushButton("■  Stop   (Space)")
        self.stop_btn.setObjectName("stop")
        self.stand_btn = QPushButton("Stand   (H)")
        self.home_btn = QPushButton("Home / rest")
        self.walk_btn.clicked.connect(self.walk)
        self.stop_btn.clicked.connect(self.stop)
        self.stand_btn.clicked.connect(self.stand)
        self.home_btn.clicked.connect(lambda: self.set_mode(NANO_MODE_HOME))
        grid.addWidget(self.walk_btn, 0, 0)
        grid.addWidget(self.stop_btn, 0, 1)
        grid.addWidget(self.stand_btn, 1, 0)
        grid.addWidget(self.home_btn, 1, 1)
        lay.addLayout(grid)

        self.speed = self._slider_row(lay, "Speed", -100, 100, 100, "%")
        self.turn = self._slider_row(lay, "Turn", -100, 100, 0, "%")
        self.speed[0].valueChanged.connect(lambda *_: self._drive_timer.start())
        self.turn[0].valueChanged.connect(lambda *_: self._drive_timer.start())
        quick = QHBoxLayout()
        for label, spd, trn in (("↺ Spin left", 0, -100), ("Straight", 100, 0), ("Spin right ↻", 0, 100)):
            b = QPushButton(label)
            b.clicked.connect(lambda _=False, s=spd, t=trn: self._set_drive_sliders(s, t))
            quick.addWidget(b)
        lay.addLayout(quick)

        lay.addSpacing(6)
        h = QLabel("DEMOS")
        h.setObjectName("h")
        lay.addWidget(h)
        demos = QHBoxLayout()
        self.seek_btn = QPushButton("Demo 1 · Seek   (1)")
        self.tricks_btn = QPushButton("Demo 2 · Tricks   (2)")
        for b in (self.seek_btn, self.tricks_btn):
            b.setObjectName("demo")
            demos.addWidget(b)
        self.seek_btn.clicked.connect(self.demo_seek)
        self.tricks_btn.clicked.connect(self.demo_tricks)
        lay.addLayout(demos)
        self.vision_btn = QPushButton("👁  Vision follow (real: find the iPad and walk to it)")
        self.vision_btn.setObjectName("vision")
        self.vision_btn.clicked.connect(self.vision_follow)
        lay.addWidget(self.vision_btn)
        hint = QLabel("Demos start 3 s after you press them; Stop ends them.")
        hint.setObjectName("h")
        lay.addWidget(hint)

        lay.addSpacing(6)
        h2 = QLabel("POWER-ON")
        h2.setObjectName("h")
        lay.addWidget(h2)
        boot_row = QHBoxLayout()
        boot_row.addWidget(QLabel("When switched on:"))
        self.boot_combo = QComboBox()
        for label, value in BOOT_CHOICES:
            self.boot_combo.addItem(label, value)
        self.boot_combo.activated.connect(self.save_boot_program)
        boot_row.addWidget(self.boot_combo, 1)
        lay.addLayout(boot_row)
        hint2 = QLabel("Saved on the robot instantly. Pick a demo here, then film on battery\n"
                       "with no laptop: it starts 3 s after power-on.")
        hint2.setObjectName("h")
        lay.addWidget(hint2)
        lay.addStretch(1)
        return frame

    def _build_gait(self) -> QFrame:
        frame, lay = card("Fast trot gait")
        top = QHBoxLayout()
        top.addWidget(QLabel("Preset"))
        self.preset_combo = QComboBox()
        self.preset_combo.addItems([*PRESETS.keys(), "Custom"])
        self.preset_combo.textActivated.connect(self.load_preset)
        top.addWidget(self.preset_combo, 1)
        lay.addLayout(top)

        for key, label, lo, hi, scale, unit in GAIT_FIELDS:
            slider, value_lbl = self._slider_row(lay, label, lo, hi, lo, unit, scale=scale)
            self._sliders[key] = (slider, value_lbl, scale)
            slider.valueChanged.connect(self._on_gait_changed)

        self.estimate = QLabel("")
        self.estimate.setObjectName("estimate")
        lay.addWidget(self.estimate)

        row = QHBoxLayout()
        self.load_btn = QPushButton("Load from robot")
        self.save_btn = QPushButton("Save to robot")
        self.load_btn.clicked.connect(self.load_from_robot)
        self.save_btn.clicked.connect(lambda: self.push_gait(save=True))
        row.addWidget(self.load_btn)
        row.addWidget(self.save_btn)
        lay.addLayout(row)
        note = QLabel("Changes apply live while connected. Save makes them the power-on gait\n"
                      "(used by Walk, the demos, and Auto follow).")
        note.setObjectName("h")
        lay.addWidget(note)
        lay.addStretch(1)
        return frame

    def _slider_row(self, lay, label, lo, hi, init, unit, *, scale=1):
        row = QHBoxLayout()
        name = QLabel(label)
        name.setMinimumWidth(100)
        slider = QSlider(Qt.Horizontal)
        slider.setRange(lo, hi)
        slider.setValue(init)
        value = QLabel()
        value.setObjectName("value")
        value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

        def show(v: int) -> None:
            value.setText(f"{v / scale:.2f}" if scale != 1 else f"{v}{unit}")

        slider.valueChanged.connect(show)
        show(init)
        row.addWidget(name)
        row.addWidget(slider, 1)
        row.addWidget(value)
        lay.addLayout(row)
        return slider, value

    # --------------------------------------------------------------- gait
    def gait_params(self) -> TrotParams:
        vals = {k: s.value() / scale for k, (s, _l, scale) in self._sliders.items()}
        return TrotParams(int(vals["cycle_ms"]), vals["lift_deg"], vals["fwd_deg"], vals["back_deg"], vals["duty"])

    def set_gait_widgets(self, p: TrotParams) -> None:
        self._applying = True
        for key, value in asdict(p).items():
            slider, _lbl, scale = self._sliders[key]
            slider.setValue(int(round(value * scale)))
        self._applying = False
        self._update_estimate()

    def load_preset(self, name: str) -> None:
        if name in PRESETS:
            self.set_gait_widgets(PRESETS[name])
            self.preset_combo.setCurrentText(name)
            self._gait_timer.start()

    def _on_gait_changed(self, *_):
        self._update_estimate()
        if self._applying:
            return
        self.preset_combo.setCurrentText("Custom")
        self._gait_timer.start()

    def _update_estimate(self) -> None:
        p = self.gait_params()
        steps = 2000.0 / max(1, p.cycle_ms)
        swing_ms = (1.0 - p.duty) * p.cycle_ms
        # Lower servo must cover reach+push inside ~75% of the swing.
        need_dps = (p.fwd_deg + p.back_deg) / max(1e-3, 0.75 * swing_ms / 1000.0)
        warn = "  ⚠ faster than MG996R (~375°/s) – steps will shorten" if need_dps > 375 else ""
        self.estimate.setText(f"≈ {steps:.1f} steps/s · stride {p.fwd_deg + p.back_deg:.0f}° · swing servo {need_dps:.0f}°/s{warn}")

    def push_gait(self, save: bool = False) -> None:
        if not self.client.connected:
            return
        ok = self.client.set_trot(self.gait_params(), save=save)
        self._report(ok, "Gait saved to robot." if save else "Gait applied.", "Gait update failed")

    def load_from_robot(self) -> None:
        p = self.client.get_trot() if self.client.connected else None
        if p is None:
            self._report(False, "", "Could not read gait (is the Demos firmware flashed?)")
            return
        self.set_gait_widgets(p)
        self.preset_combo.setCurrentText("Custom")
        self._report(True, "Loaded gait from robot.", "")

    # -------------------------------------------------------------- drive
    def _set_drive_sliders(self, speed: int, turn: int) -> None:
        self.speed[0].setValue(speed)
        self.turn[0].setValue(turn)
        self.push_drive()

    def push_drive(self) -> None:
        if self.client.connected:
            self.client.set_drive(self.speed[0].value() / 100.0, self.turn[0].value() / 100.0)

    def set_mode(self, mode: int) -> bool:
        if not self.client.connected:
            self.status.setText("Connect first.")
            return False
        ok = self.client.set_mode(mode)
        self._report(ok, f"Mode → {MODE_NAMES.get(mode, mode)}", "Mode change failed")
        return ok

    def walk(self) -> None:
        if self.set_mode(NANO_MODE_FAST_TROT):
            self.push_gait()
            self.push_drive()

    def stop(self) -> None:
        # In fast trot: ramp down smoothly instead of snapping to stand.
        if self.client.connected:
            self.client.set_drive(0.0, 0.0)
        QTimer.singleShot(700, self.stand)

    def stand(self) -> None:
        self.set_mode(NANO_MODE_STANDING)

    def vision_follow(self) -> None:
        if self.set_mode(NANO_MODE_AUTO_FOLLOW):
            self.status.setText("Vision follow armed: standing until the camera locks the iPad.")

    def save_boot_program(self, *_):
        if not self.client.connected:
            return
        value = self.boot_combo.currentData()
        ok = self.client.set_boot_program(int(value))
        self._report(ok, f"Power-on set to: {self.boot_combo.currentText()}", "Could not save power-on choice")

    def demo_seek(self) -> None:
        self.set_mode(NANO_MODE_DEMO_SEEK)

    def demo_tricks(self) -> None:
        self.set_mode(NANO_MODE_DEMO_TRICKS)

    # --------------------------------------------------------- connection
    def refresh_ports(self) -> None:
        """List USB ports now and start a Bluetooth scan (results appear in ~4 s)."""
        self.port_combo.clear()
        for port in self.client.list_ports():
            self.port_combo.addItem(f"USB · {port}", ("usb", port))
        if not ble_transport.ble_available():
            self.status.setText("Bluetooth unavailable: run  py -3.13 -m pip install bleak")
            return
        if self._scan_future is not None or self.client.connected:
            return
        try:
            self._scan_future = ble_transport.start_scan(4.0)
        except Exception as exc:  # noqa: BLE001
            self.status.setText(f"Bluetooth scan failed: {exc}")
            return
        self.scan_btn.setEnabled(False)
        self.scan_btn.setText("Scanning…")
        self._scan_timer.start()
        self.status.setText("Looking for the robot over Bluetooth… (turn it on)")

    def _check_scan(self) -> None:
        fut = self._scan_future
        if fut is None or not fut.done():
            return
        self._scan_timer.stop()
        self._scan_future = None
        self.scan_btn.setEnabled(True)
        self.scan_btn.setText("Scan")
        try:
            found = fut.result()
        except Exception as exc:  # noqa: BLE001
            self.status.setText(f"Bluetooth scan failed ({exc}). Is Bluetooth on in Windows?")
            return
        for i, (name, addr) in enumerate(found):
            self.port_combo.insertItem(i, f"Bluetooth · {name}  ({addr})", ("ble", addr))
        if found:
            self.port_combo.setCurrentIndex(0)
            last = self.settings.value("last_ble", "")
            self.status.setText(f"Found {len(found)} robot(s) over Bluetooth. Press Connect.")
            if last and any(addr == last for _n, addr in found) and not self.client.connected:
                self.status.setText("Found your robot – connecting over Bluetooth…")
                QTimer.singleShot(50, self.toggle_connection)
        else:
            self.status.setText("Robot not found over Bluetooth. Is it powered on? Press Scan to retry, or use USB.")

    def toggle_connection(self) -> None:
        if self.client.connected:
            self.client.close()
            self._set_connected(False)
            self.status.setText("Disconnected.")
            return
        target = self.port_combo.currentData()
        if not target:
            self.status.setText("Nothing to connect to – press Scan.")
            return
        kind, where = target
        self.status.setText(f"Connecting to {where}…")
        self.connect_btn.setEnabled(False)
        QApplication.processEvents()
        ok = self.client.connect_ble(where) if kind == "ble" else self.client.connect(where)
        self.connect_btn.setEnabled(True)
        if not ok:
            self.status.setText(f"Connect failed: {self.client.last_error}")
            self.client.close()
            return
        if kind == "ble":
            self.settings.setValue("last_ble", where)
        self._set_connected(True)
        link = "Bluetooth" if kind == "ble" else where
        boot = self.client.get_boot_program()
        if boot is not None:
            idx = self.boot_combo.findData(boot)
            if idx >= 0:
                self.boot_combo.setCurrentIndex(idx)
        p = self.client.get_trot()
        if p is not None:
            self.set_gait_widgets(p)
            self.preset_combo.setCurrentText("Custom")
            self.status.setText(f"Connected over {link}. Gait + power-on loaded from robot.")
        else:
            self.status.setText(f"Connected over {link}, but no fast-trot reply – flash firmware/Nano/nano_demo.")

    def _set_connected(self, on: bool) -> None:
        self.connect_btn.setText("Disconnect" if on else "Connect")
        for b in (self.walk_btn, self.stop_btn, self.stand_btn, self.home_btn, self.seek_btn,
                  self.tricks_btn, self.load_btn, self.save_btn, self.vision_btn, self.boot_combo):
            b.setEnabled(on)
        (self._poll.start if on else self._poll.stop)()

    def poll_status(self) -> None:
        if not self.client.connected:
            self._set_connected(False)
            self.status.setText(f"Link lost ({self.client.last_error or 'robot off?'}). Press Scan / Connect.")
            return
        st = self.client.request_status(timeout_s=0.3)
        if st is None:
            return
        self.status.setText(
            f"{MODE_NAMES.get(st.mode, st.mode)}   ·   pitch {st.filtered_pitch:+5.1f}°   roll {st.filtered_roll:+5.1f}°"
        )

    def _report(self, ok: bool, good: str, bad: str) -> None:
        self.status.setText(good if ok else f"{bad}: {self.client.last_error}")

    def open_advanced(self) -> None:
        # The legacy tuner only speaks USB.
        if self.client.connected:
            self.client.close()
            self._set_connected(False)
        subprocess.Popen([sys.executable, str(Path(__file__).with_name("qt_recording_nano.py"))])
        self.status.setText("Opened the advanced tuner (port released).")

    def closeEvent(self, event) -> None:  # noqa: N802
        if self.client.connected:
            # Stop a trot, but leave a running demo / vision follow alone.
            self.client.set_drive(0.0, 0.0)
            self.client.close()
        super().closeEvent(event)


def main() -> None:
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    w = WalkStudio()
    w.resize(980, 560)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
