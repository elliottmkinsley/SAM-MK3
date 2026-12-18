from __future__ import annotations

from collections import deque
import csv
import json
from pathlib import Path
import sys
import time

from frame_builder import build_basic_frame
from gait_engine import GaitParams, TrotGaitEngine
from leg_model import LegModel
from nano_tune_client import NANO_MODE_DESKTOP_BALANCE, NANO_MODE_STANDING, SAVED_LOOP_FRAME_COUNT, NanoPidValues, NanoStatus, NanoTuneClient
from recording import Recorder
from robot_config import STANDING_POSITION, sync_signs_relative_to_fr

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QSlider,
    QVBoxLayout,
    QWidget,
)


class LabeledAngleControl(QWidget):
    def __init__(self, title: str, minimum: float = -90.0, maximum: float = 90.0) -> None:
        super().__init__()
        self._updating = False

        self.label = QLabel(title)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(int(round(minimum * 2.0)), int(round(maximum * 2.0)))
        self.slider.setSingleStep(1)

        self.spin = QDoubleSpinBox()
        self.spin.setRange(minimum, maximum)
        self.spin.setDecimals(1)
        self.spin.setSingleStep(0.5)
        self.spin.setSuffix(" deg")

        layout = QVBoxLayout(self)
        top = QHBoxLayout()
        top.addWidget(self.label)
        top.addStretch(1)
        top.addWidget(self.spin)
        layout.addLayout(top)
        layout.addWidget(self.slider)

        self.slider.valueChanged.connect(self._on_slider_changed)
        self.spin.valueChanged.connect(self._on_spin_changed)
        self.set_value(0.0)

    def value(self) -> float:
        return float(self.spin.value())

    def set_value(self, value: float) -> None:
        self._updating = True
        try:
            self.spin.setValue(float(value))
            self.slider.setValue(int(round(float(value) * 2.0)))
        finally:
            self._updating = False

    def _on_slider_changed(self, value: int) -> None:
        if self._updating:
            return
        self._updating = True
        try:
            self.spin.setValue(float(value) / 2.0)
        finally:
            self._updating = False

    def _on_spin_changed(self, value: float) -> None:
        if self._updating:
            return
        self._updating = True
        try:
            self.slider.setValue(int(round(float(value) * 2.0)))
        finally:
            self._updating = False


class TelemetryPlot(QWidget):
    def __init__(self, title: str, series_specs: list[tuple[str, str]], max_points: int = 180) -> None:
        super().__init__()
        self.title = str(title)
        self.max_points = int(max_points)
        self.series_order = [name for name, _color in series_specs]
        self.series_colors = {name: QColor(color) for name, color in series_specs}
        self.series_data = {name: deque(maxlen=self.max_points) for name in self.series_order}
        self.setMinimumHeight(180)

    def clear(self) -> None:
        for values in self.series_data.values():
            values.clear()
        self.update()

    def append_sample(self, sample: dict[str, float]) -> None:
        for name in self.series_order:
            self.series_data[name].append(float(sample.get(name, 0.0)))
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        rect = self.rect().adjusted(10, 10, -10, -10)
        painter.fillRect(rect, QColor("#111827"))

        title_rect = rect.adjusted(8, 6, -8, -rect.height() + 28)
        painter.setPen(QColor("#E5E7EB"))
        painter.drawText(title_rect, Qt.AlignLeft | Qt.AlignVCenter, self.title)

        legend_x = rect.left() + 8
        legend_y = rect.top() + 32
        for name in self.series_order:
            color = self.series_colors[name]
            painter.fillRect(legend_x, legend_y - 8, 12, 12, color)
            painter.setPen(QColor("#D1D5DB"))
            painter.drawText(legend_x + 18, legend_y + 2, name.replace("_", " "))
            legend_y += 16

        plot_rect = rect.adjusted(8, 64, -8, -8)
        if plot_rect.width() <= 10 or plot_rect.height() <= 10:
            return

        painter.setPen(QPen(QColor("#374151"), 1))
        painter.drawRect(plot_rect)
        mid_y = plot_rect.center().y()
        painter.drawLine(plot_rect.left(), mid_y, plot_rect.right(), mid_y)

        max_abs = 1.0
        for name in self.series_order:
            for value in self.series_data[name]:
                max_abs = max(max_abs, abs(float(value)))

        painter.setPen(QColor("#9CA3AF"))
        painter.drawText(plot_rect.left() + 4, plot_rect.top() + 14, f"+{max_abs:.1f}")
        painter.drawText(plot_rect.left() + 4, plot_rect.bottom() - 4, f"-{max_abs:.1f}")
        painter.drawText(plot_rect.left() + 4, mid_y - 4, "0")

        for name in self.series_order:
            values = list(self.series_data[name])
            if len(values) < 2:
                continue
            pen = QPen(self.series_colors[name], 2)
            painter.setPen(pen)
            for idx in range(1, len(values)):
                x0 = plot_rect.left() + int((idx - 1) * plot_rect.width() / max(1, self.max_points - 1))
                x1 = plot_rect.left() + int(idx * plot_rect.width() / max(1, self.max_points - 1))
                y0 = plot_rect.center().y() - int((values[idx - 1] / max_abs) * (plot_rect.height() * 0.45))
                y1 = plot_rect.center().y() - int((values[idx] / max_abs) * (plot_rect.height() * 0.45))
                painter.drawLine(x0, y0, x1, y1)


class QtRecordingNanoWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Robot Nano PID Tuner")
        self.resize(980, 760)

        self.client = NanoTuneClient()
        self.recorder = Recorder(out_dir=Path(__file__).parent)
        self.sync_signs = sync_signs_relative_to_fr()
        self.pid_presets_dir = Path(__file__).parent / "Nano PID Presets"
        self.pid_presets_dir.mkdir(parents=True, exist_ok=True)
        self.session_logs_dir = Path(__file__).parent / "Nano Tuning Sessions"
        self.session_logs_dir.mkdir(parents=True, exist_ok=True)
        self.current_display_frame: list[int] = list(STANDING_POSITION)
        self.last_frame_sent: list[int] | None = None
        self.last_mode_sent: int | None = None
        self.last_status: NanoStatus | None = None
        self.pid_dirty = False
        self.session_dir: Path | None = None
        self.session_started_wall_s: float | None = None
        self.session_started_mono_s: float | None = None
        self.session_ended_wall_s: float | None = None
        self.telemetry_history: dict[str, deque[float]] = {
            "filtered_pitch": deque(maxlen=180),
            "filtered_roll": deque(maxlen=180),
            "pitch_error": deque(maxlen=180),
            "roll_error": deque(maxlen=180),
            "correction_pitch": deque(maxlen=180),
            "correction_roll": deque(maxlen=180),
        }

        self.gait_start_t = 0.0
        self.gait_engine: TrotGaitEngine | None = None
        self.gait_timer = QTimer(self)
        self.gait_timer.setInterval(40)
        self.gait_timer.timeout.connect(self.on_gait_tick)

        self.pid_apply_timer = QTimer(self)
        self.pid_apply_timer.setSingleShot(True)
        self.pid_apply_timer.setInterval(120)
        self.pid_apply_timer.timeout.connect(self.push_pid_values)

        self.status_timer = QTimer(self)
        self.status_timer.setInterval(500)
        self.status_timer.timeout.connect(self.poll_status)

        try:
            self.gait_engine = TrotGaitEngine(LegModel.load_default(), sync_signs=self.sync_signs)
            gait_status = "Gait engine ready"
        except Exception as exc:  # noqa: BLE001
            self.gait_engine = None
            gait_status = f"Gait engine unavailable: {exc}"

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        root.addWidget(self._build_connection_group())
        root.addWidget(self._build_workflow_group())
        root.addWidget(self._build_control_group())
        root.addWidget(self._build_gait_group())
        root.addWidget(self._build_pid_group())
        root.addWidget(self._build_telemetry_group())
        root.addWidget(self._build_session_group())
        root.addWidget(self._build_record_group())
        root.addWidget(self._build_frame_group())
        root.addStretch(1)

        self.refresh_ports()
        self.status_label.setText(gait_status if "unavailable" in gait_status else "Disconnected")
        self.nano_status_label.setText("Nano telemetry unavailable until connected.")
        self.workflow_status_label.setText("Safe startup: connect to the Nano, support the robot off the ground, then run Safe startup.")
        self.update_frame_preview(send=False, force=True)

    def _build_connection_group(self) -> QGroupBox:
        box = QGroupBox("Nano Connection")
        layout = QVBoxLayout(box)

        top = QHBoxLayout()

        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.refresh_button = QPushButton("Refresh")
        self.connect_button = QPushButton("Connect")
        self.preview_checkbox = QCheckBox("Live gait to Nano")
        self.preview_checkbox.setChecked(False)
        self.status_label = QLabel("Disconnected")
        self.status_label.setMinimumWidth(340)
        self.safe_stop_checkbox = QCheckBox("Return Nano to stand on pause/disconnect")
        self.safe_stop_checkbox.setChecked(True)

        top.addWidget(QLabel("Port"))
        top.addWidget(self.port_combo, 1)
        top.addWidget(self.refresh_button)
        top.addWidget(self.connect_button)
        top.addWidget(self.preview_checkbox)
        top.addWidget(self.status_label, 2)
        layout.addLayout(top)
        layout.addWidget(self.safe_stop_checkbox)

        self.refresh_button.clicked.connect(self.refresh_ports)
        self.connect_button.clicked.connect(self.toggle_connection)
        self.preview_checkbox.toggled.connect(self.on_preview_toggled)
        return box

    def _build_workflow_group(self) -> QGroupBox:
        box = QGroupBox("Operator Workflow")
        layout = QHBoxLayout(box)

        left = QVBoxLayout()
        self.robot_supported_checkbox = QCheckBox("Robot is supported / feet safely off the ground")
        self.safe_startup_button = QPushButton("Run safe startup")
        self.clear_telemetry_button = QPushButton("Clear telemetry")
        left.addWidget(self.robot_supported_checkbox)
        left.addWidget(self.safe_startup_button)
        left.addWidget(self.clear_telemetry_button)
        left.addStretch(1)

        self.workflow_status_label = QLabel("")
        self.workflow_status_label.setWordWrap(True)

        layout.addLayout(left)
        layout.addWidget(self.workflow_status_label, 1)

        self.safe_startup_button.clicked.connect(self.run_safe_startup)
        self.clear_telemetry_button.clicked.connect(self.clear_telemetry)
        self.robot_supported_checkbox.toggled.connect(self.on_robot_supported_toggled)
        return box

    def _build_control_group(self) -> QGroupBox:
        box = QGroupBox("Manual Base Frame")
        layout = QHBoxLayout(box)

        left = QVBoxLayout()
        self.upper_control = LabeledAngleControl("Upper command")
        self.lower_control = LabeledAngleControl("Lower command")
        left.addWidget(self.upper_control)
        left.addWidget(self.lower_control)

        right_box = QGroupBox("Frame Mapping")
        right_form = QFormLayout(right_box)
        self.leg_combo = QComboBox()
        self.leg_combo.addItems(["FL", "FR", "BL", "BR"])
        self.leg_combo.setCurrentText("FR")
        self.sync_checkbox = QCheckBox("Feet sync")
        self.stand_button = QPushButton("Stand")
        self.zero_button = QPushButton("Zero cmds")
        self.send_button = QPushButton("Send now")

        right_form.addRow("Primary leg", self.leg_combo)
        right_form.addRow("", self.sync_checkbox)
        right_form.addRow("", self.stand_button)
        right_form.addRow("", self.zero_button)
        right_form.addRow("", self.send_button)

        layout.addLayout(left, 2)
        layout.addWidget(right_box, 1)

        self.upper_control.slider.valueChanged.connect(self.on_pose_changed)
        self.lower_control.slider.valueChanged.connect(self.on_pose_changed)
        self.upper_control.spin.valueChanged.connect(self.on_pose_changed)
        self.lower_control.spin.valueChanged.connect(self.on_pose_changed)
        self.leg_combo.currentTextChanged.connect(self.on_pose_changed)
        self.sync_checkbox.toggled.connect(self.on_pose_changed)
        self.stand_button.clicked.connect(self.on_stand_clicked)
        self.zero_button.clicked.connect(self.on_zero_clicked)
        self.send_button.clicked.connect(lambda: self.update_frame_preview(send=True, force=True))
        return box

    def _build_gait_group(self) -> QGroupBox:
        box = QGroupBox("Parametric Gait")
        layout = QHBoxLayout(box)

        form_box = QGroupBox("Trot Parameters")
        form = QFormLayout(form_box)

        self.cycle_spin = QDoubleSpinBox()
        self.cycle_spin.setRange(0.25, 10.0)
        self.cycle_spin.setDecimals(2)
        self.cycle_spin.setSingleStep(0.05)
        self.cycle_spin.setValue(2.0)
        self.cycle_spin.setSuffix(" s")

        self.stride_spin = QDoubleSpinBox()
        self.stride_spin.setRange(0.0, 80.0)
        self.stride_spin.setDecimals(1)
        self.stride_spin.setSingleStep(1.0)
        self.stride_spin.setValue(26.0)

        self.lift_spin = QDoubleSpinBox()
        self.lift_spin.setRange(0.0, 60.0)
        self.lift_spin.setDecimals(1)
        self.lift_spin.setSingleStep(1.0)
        self.lift_spin.setValue(14.0)

        self.stance_spin = QSpinBox()
        self.stance_spin.setRange(10, 90)
        self.stance_spin.setSingleStep(1)
        self.stance_spin.setValue(62)
        self.stance_spin.setSuffix(" %")

        self.preview_profile_combo = QComboBox()
        self.preview_profile_combo.addItems(["Straight", "Right", "Left"])

        self.right_turn_spin = QDoubleSpinBox()
        self.right_turn_spin.setRange(0.0, 100.0)
        self.right_turn_spin.setDecimals(1)
        self.right_turn_spin.setSingleStep(1.0)
        self.right_turn_spin.setValue(20.0)
        self.right_turn_spin.setSuffix(" %")

        self.left_turn_spin = QDoubleSpinBox()
        self.left_turn_spin.setRange(0.0, 100.0)
        self.left_turn_spin.setDecimals(1)
        self.left_turn_spin.setSingleStep(1.0)
        self.left_turn_spin.setValue(20.0)
        self.left_turn_spin.setSuffix(" %")

        self.gait_button = QPushButton("Start gait")
        self.save_to_robot_button = QPushButton("Save to robot (2/3/4)")
        self.gait_status = QLabel("Idle")
        self.gait_status.setWordWrap(True)

        form.addRow("Cycle", self.cycle_spin)
        form.addRow("Stride", self.stride_spin)
        form.addRow("Lift", self.lift_spin)
        form.addRow("Stance", self.stance_spin)
        form.addRow("Preview slot", self.preview_profile_combo)
        form.addRow("Right turn", self.right_turn_spin)
        form.addRow("Left turn", self.left_turn_spin)
        form.addRow("", self.gait_button)
        form.addRow("", self.save_to_robot_button)

        layout.addWidget(form_box, 1)
        layout.addWidget(self.gait_status, 2)

        self.gait_button.clicked.connect(self.toggle_gait)
        self.save_to_robot_button.clicked.connect(self.save_to_robot)
        self.cycle_spin.valueChanged.connect(self.on_gait_params_changed)
        self.stride_spin.valueChanged.connect(self.on_gait_params_changed)
        self.lift_spin.valueChanged.connect(self.on_gait_params_changed)
        self.stance_spin.valueChanged.connect(self.on_gait_params_changed)
        self.preview_profile_combo.currentTextChanged.connect(self.on_turn_profile_changed)
        self.right_turn_spin.valueChanged.connect(self.on_turn_profile_changed)
        self.left_turn_spin.valueChanged.connect(self.on_turn_profile_changed)
        self.on_gait_params_changed()
        return box

    def _build_pid_group(self) -> QGroupBox:
        box = QGroupBox("PID Tuning")
        layout = QHBoxLayout(box)

        form_box = QGroupBox("Balance Gains")
        form = QFormLayout(form_box)

        self.kp_pitch_spin = self._make_pid_spin(0.3, 0.01)
        self.kd_pitch_spin = self._make_pid_spin(0.04, 0.005)
        self.kp_roll_spin = self._make_pid_spin(0.3, 0.01)
        self.kd_roll_spin = self._make_pid_spin(0.04, 0.005)
        self.auto_pid_checkbox = QCheckBox("Auto-apply")
        self.auto_pid_checkbox.setChecked(True)
        self.skip_pid_motion_warning_checkbox = QCheckBox("Skip PID-in-motion warning")
        self.skip_pid_motion_warning_checkbox.setChecked(False)
        self.push_pid_button = QPushButton("Apply PID now")
        self.pull_pid_button = QPushButton("Pull Nano PID")
        self.save_pid_button = QPushButton("Save preset")
        self.load_pid_button = QPushButton("Load preset")
        self.pid_state_label = QLabel("PID values match the current form.")
        self.pid_state_label.setWordWrap(True)

        form.addRow("Kp pitch", self.kp_pitch_spin)
        form.addRow("Kd pitch", self.kd_pitch_spin)
        form.addRow("Kp roll", self.kp_roll_spin)
        form.addRow("Kd roll", self.kd_roll_spin)
        form.addRow("", self.auto_pid_checkbox)
        form.addRow("", self.skip_pid_motion_warning_checkbox)
        form.addRow("", self.push_pid_button)
        form.addRow("", self.pull_pid_button)
        form.addRow("", self.save_pid_button)
        form.addRow("", self.load_pid_button)
        form.addRow("", self.pid_state_label)

        status_box = QGroupBox("Nano Telemetry")
        status_layout = QVBoxLayout(status_box)
        self.nano_status_label = QLabel("")
        self.nano_status_label.setWordWrap(True)
        status_layout.addWidget(self.nano_status_label)
        status_layout.addStretch(1)

        layout.addWidget(form_box, 1)
        layout.addWidget(status_box, 2)

        for widget in (
            self.kp_pitch_spin,
            self.kd_pitch_spin,
            self.kp_roll_spin,
            self.kd_roll_spin,
        ):
            widget.valueChanged.connect(self.on_pid_changed)
        self.push_pid_button.clicked.connect(self.push_pid_values)
        self.pull_pid_button.clicked.connect(lambda: self.poll_status(sync_widgets=True))
        self.save_pid_button.clicked.connect(self.save_pid_preset)
        self.load_pid_button.clicked.connect(self.load_pid_preset)
        return box

    def _build_record_group(self) -> QGroupBox:
        box = QGroupBox("Recording")
        layout = QHBoxLayout(box)

        self.record_button = QPushButton("Start recording")
        self.record_status = QLabel("Idle")
        self.record_status.setWordWrap(True)

        layout.addWidget(self.record_button)
        layout.addWidget(self.record_status, 1)

        self.record_button.clicked.connect(self.toggle_recording)
        return box

    def _build_telemetry_group(self) -> QGroupBox:
        box = QGroupBox("Live Telemetry")
        layout = QVBoxLayout(box)

        plots = QHBoxLayout()
        self.attitude_plot = TelemetryPlot(
            "Attitude And Error",
            [
                ("filtered_pitch", "#60A5FA"),
                ("filtered_roll", "#34D399"),
                ("pitch_error", "#F59E0B"),
                ("roll_error", "#F97316"),
            ],
        )
        self.correction_plot = TelemetryPlot(
            "Controller Output",
            [
                ("correction_pitch", "#A78BFA"),
                ("correction_roll", "#F472B6"),
            ],
        )
        plots.addWidget(self.attitude_plot, 1)
        plots.addWidget(self.correction_plot, 1)

        self.telemetry_summary_label = QLabel("No telemetry samples yet.")
        self.telemetry_summary_label.setWordWrap(True)

        layout.addLayout(plots)
        layout.addWidget(self.telemetry_summary_label)
        return box

    def _build_session_group(self) -> QGroupBox:
        box = QGroupBox("Session Logging")
        layout = QHBoxLayout(box)

        controls = QVBoxLayout()
        self.session_button = QPushButton("Start session log")
        self.session_note_button = QPushButton("Add session note")
        self.session_note_button.setEnabled(False)
        controls.addWidget(self.session_button)
        controls.addWidget(self.session_note_button)
        controls.addStretch(1)

        self.session_status_label = QLabel("No active session log.")
        self.session_status_label.setWordWrap(True)

        layout.addLayout(controls)
        layout.addWidget(self.session_status_label, 1)

        self.session_button.clicked.connect(self.toggle_session_logging)
        self.session_note_button.clicked.connect(self.add_session_note)
        return box

    def _build_frame_group(self) -> QGroupBox:
        box = QGroupBox("Current Base 8-Servo Frame")
        layout = QGridLayout(box)

        self.frame_labels: list[QLabel] = []
        labels = ["FL-U", "FL-L", "FR-U", "FR-L", "BL-U", "BL-L", "BR-U", "BR-L"]
        for i, name in enumerate(labels):
            title = QLabel(name)
            title.setAlignment(Qt.AlignCenter)
            value = QLabel(str(STANDING_POSITION[i]))
            value.setAlignment(Qt.AlignCenter)
            value.setStyleSheet("font-size: 20px; font-weight: 600; padding: 8px; border: 1px solid #bbb;")
            layout.addWidget(title, 0 if i < 4 else 2, i % 4)
            layout.addWidget(value, 1 if i < 4 else 3, i % 4)
            self.frame_labels.append(value)

        self.frame_summary = QLabel("")
        self.frame_summary.setWordWrap(True)
        layout.addWidget(self.frame_summary, 4, 0, 1, 4)
        return box

    @staticmethod
    def _make_pid_spin(value: float, step: float) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(0.0, 5.0)
        spin.setDecimals(3)
        spin.setSingleStep(float(step))
        spin.setValue(float(value))
        return spin

    @staticmethod
    def _clip_servo(value: float) -> int:
        return int(max(0, min(180, round(float(value)))))

    def base_manual_frame(self) -> list[int]:
        return build_basic_frame(
            self.upper_control.value(),
            self.lower_control.value(),
            feet_sync=bool(self.sync_checkbox.isChecked()),
            leg=str(self.leg_combo.currentText()),
            sync_signs=self.sync_signs,
        )

    def current_preview_profile(self) -> str:
        return str(self.preview_profile_combo.currentText()).strip().lower()

    def apply_turn_profile(self, frame: list[int], profile: str | None = None) -> list[int]:
        profile_name = (profile or self.current_preview_profile()).strip().lower()
        if profile_name == "straight":
            return [self._clip_servo(v) for v in frame]

        turn_pct = float(self.right_turn_spin.value() if profile_name == "right" else self.left_turn_spin.value())
        turn_gain = max(0.0, min(1.0, turn_pct / 100.0))
        outer_scale = 1.0 + (0.6 * turn_gain)
        inner_scale = max(0.0, 1.0 - (0.6 * turn_gain))
        left_scale = outer_scale if profile_name == "right" else inner_scale
        right_scale = inner_scale if profile_name == "right" else outer_scale

        turned = list(STANDING_POSITION)
        for idx, value in enumerate(frame):
            delta = float(value) - float(STANDING_POSITION[idx])
            scale = left_scale if idx in {0, 1, 4, 5} else right_scale
            turned[idx] = self._clip_servo(float(STANDING_POSITION[idx]) + (delta * scale))
        return turned

    def current_frame(self) -> list[int]:
        return self.apply_turn_profile(self.base_manual_frame())

    def current_gait_params(self) -> GaitParams:
        return GaitParams(
            cycle_s=float(self.cycle_spin.value()),
            stride=float(self.stride_spin.value()),
            lift=float(self.lift_spin.value()),
            stance_ratio=float(self.stance_spin.value()) / 100.0,
        )

    def saved_loop_profiles(self) -> tuple[dict[str, list[list[int]]], int]:
        frame_count = SAVED_LOOP_FRAME_COUNT
        cycle_s = float(max(0.25, self.current_gait_params().cycle_s))
        frame_interval_ms = max(20, int(round((cycle_s * 1000.0) / float(frame_count))))

        if self.gait_engine is None:
            straight_frame = self.base_manual_frame()
            profiles = {
                "straight": [list(straight_frame) for _ in range(frame_count)],
                "right": [self.apply_turn_profile(straight_frame, "right") for _ in range(frame_count)],
                "left": [self.apply_turn_profile(straight_frame, "left") for _ in range(frame_count)],
            }
            return profiles, frame_interval_ms

        self.gait_engine.set_params(self.current_gait_params())
        profiles: dict[str, list[list[int]]] = {"straight": [], "right": [], "left": []}
        for idx in range(frame_count):
            elapsed_s = (cycle_s * float(idx)) / float(frame_count)
            frame, _per_leg_cmds = self.gait_engine.sample(elapsed_s)
            straight_frame = [self._clip_servo(v) for v in frame]
            profiles["straight"].append(straight_frame)
            profiles["right"].append(self.apply_turn_profile(straight_frame, "right"))
            profiles["left"].append(self.apply_turn_profile(straight_frame, "left"))
        return profiles, frame_interval_ms

    def current_pid_values(self) -> NanoPidValues:
        return NanoPidValues(
            kp_pitch=float(self.kp_pitch_spin.value()),
            kd_pitch=float(self.kd_pitch_spin.value()),
            kp_roll=float(self.kp_roll_spin.value()),
            kd_roll=float(self.kd_roll_spin.value()),
        )

    @property
    def session_active(self) -> bool:
        return self.session_dir is not None

    @staticmethod
    def mode_name(mode: int) -> str:
        names = {
            0: "HOME",
            1: "STANDING",
            2: "STRAIGHT_LOOP",
            3: "RIGHT_LOOP",
            4: "LEFT_LOOP",
            5: "DESKTOP_BALANCE",
        }
        return names.get(int(mode), f"UNKNOWN({mode})")

    def set_pid_dirty_state(self, dirty: bool, *, message: str | None = None) -> None:
        self.pid_dirty = bool(dirty)
        if self.pid_dirty:
            self.pid_state_label.setText(message or "PID values changed locally. Apply them to the Nano when ready.")
            self.push_pid_button.setText("Apply PID now *")
        else:
            self.pid_state_label.setText(message or "PID values match the current form.")
            self.push_pid_button.setText("Apply PID now")

    def update_workflow_status(self, extra: str | None = None) -> None:
        connection = "connected" if self.client.connected else "disconnected"
        support = "supported" if self.robot_supported_checkbox.isChecked() else "not confirmed safe"
        preview = "ON" if self.preview_checkbox.isChecked() else "OFF"
        gait = "running" if self.gait_timer.isActive() else "stopped"
        stream = "unknown"
        if self.last_status is not None:
            stream = "active" if self.last_status.stream_active else "stale"
        text = (
            f"Robot state: {connection}, support {support}, preview {preview}, gait {gait}, stream {stream}.\n"
            "Recommended startup: 1) support robot, 2) connect, 3) run safe startup, 4) pull/check PID, 5) enable live gait."
        )
        if extra:
            text += f"\n{extra}"
        self.workflow_status_label.setText(text)

    def on_robot_supported_toggled(self, checked: bool) -> None:
        self.log_session_event("robot_supported_toggled", enabled=bool(checked))
        self.update_workflow_status("Live motion prompts are enabled until support is confirmed." if not checked else "Robot support confirmed.")

    def ensure_live_operation_allowed(self, action: str) -> bool:
        if self.robot_supported_checkbox.isChecked():
            return True
        reply = QMessageBox.warning(
            self,
            "Live Robot Safety",
            f"You are about to {action}, but the app is not marked as safely supported.\n\n"
            "Continue only if the robot is lifted or otherwise safe to move.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        return reply == QMessageBox.Yes

    def run_safe_startup(self) -> None:
        if not self.client.connected:
            QMessageBox.warning(self, "Safe startup", "Connect to the Nano first.")
            return
        self.stop_gait()
        self.preview_checkbox.blockSignals(True)
        try:
            self.preview_checkbox.setChecked(False)
        finally:
            self.preview_checkbox.blockSignals(False)
        self.upper_control.set_value(0.0)
        self.lower_control.set_value(0.0)
        self.leg_combo.setCurrentText("FR")
        self.sync_checkbox.setChecked(False)
        self.safe_stop_nano()
        self.poll_status(sync_widgets=True)
        self.update_frame_preview(send=False, force=True)
        self.log_session_event("safe_startup_ran")
        self.status_label.setText("Safe startup complete")
        self.update_workflow_status("Safe startup complete. Review telemetry, then enable live gait when ready.")

    @staticmethod
    def _slugify(name: str) -> str:
        cleaned = "".join(c if (c.isalnum() or c in {"-", "_"}) else "_" for c in str(name).strip())
        cleaned = "_".join(part for part in cleaned.split("_") if part)
        return cleaned or "session"

    def _session_metadata(self) -> dict:
        elapsed_s = 0.0
        if self.session_started_mono_s is not None:
            elapsed_s = max(0.0, time.monotonic() - float(self.session_started_mono_s))
        return {
            "started_wall_time": self.session_started_wall_s,
            "ended_wall_time": self.session_ended_wall_s,
            "elapsed_s": float(elapsed_s),
            "port": self.client.port_name,
            "preview_enabled": bool(self.preview_checkbox.isChecked()),
            "gait_running": bool(self.gait_timer.isActive()),
            "skip_pid_motion_warning": bool(self.skip_pid_motion_warning_checkbox.isChecked()),
            "preview_profile": self.current_preview_profile(),
            "right_turn_pct": float(self.right_turn_spin.value()),
            "left_turn_pct": float(self.left_turn_spin.value()),
            "current_pid": {
                "kp_pitch": float(self.kp_pitch_spin.value()),
                "kd_pitch": float(self.kd_pitch_spin.value()),
                "kp_roll": float(self.kp_roll_spin.value()),
                "kd_roll": float(self.kd_roll_spin.value()),
            },
            "current_frame": list(self.current_display_frame),
        }

    def _write_session_metadata(self) -> None:
        if not self.session_active or self.session_dir is None:
            return
        metadata = self._session_metadata()
        (self.session_dir / "metadata.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")

    def log_session_event(self, event_type: str, **payload) -> None:
        if not self.session_active or self.session_dir is None:
            return
        event = {
            "timestamp_wall_s": time.time(),
            "elapsed_s": 0.0 if self.session_started_mono_s is None else max(0.0, time.monotonic() - float(self.session_started_mono_s)),
            "event": str(event_type),
            "payload": payload,
        }
        with (self.session_dir / "events.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps(event) + "\n")

    def append_session_telemetry(self, status: NanoStatus) -> None:
        if not self.session_active or self.session_dir is None:
            return
        row = {
            "timestamp_wall_s": time.time(),
            "elapsed_s": 0.0 if self.session_started_mono_s is None else max(0.0, time.monotonic() - float(self.session_started_mono_s)),
            "mode": self.mode_name(status.mode),
            "stream_active": int(bool(status.stream_active)),
            "frame_age_ms": int(status.frame_age_ms),
            "desktop_timeout_ms": int(status.desktop_timeout_ms),
            "filtered_pitch": float(status.filtered_pitch),
            "filtered_roll": float(status.filtered_roll),
            "pitch_error": float(status.pitch_error),
            "roll_error": float(status.roll_error),
            "correction_pitch": float(status.correction_pitch),
            "correction_roll": float(status.correction_roll),
            "kp_pitch": float(status.pid.kp_pitch),
            "kd_pitch": float(status.pid.kd_pitch),
            "kp_roll": float(status.pid.kp_roll),
            "kd_roll": float(status.pid.kd_roll),
            "preview_enabled": int(bool(self.preview_checkbox.isChecked())),
            "gait_running": int(bool(self.gait_timer.isActive())),
            "preview_profile": self.current_preview_profile(),
            "upper_cmd_deg": float(self.upper_control.value()),
            "lower_cmd_deg": float(self.lower_control.value()),
        }
        for idx, value in enumerate(self.current_display_frame):
            row[f"frame_{idx}"] = int(value)
        telemetry_path = self.session_dir / "telemetry.csv"
        with telemetry_path.open("a", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(row.keys()))
            writer.writerow(row)

    def toggle_session_logging(self) -> None:
        if self.session_active:
            self.stop_session_logging()
            return

        name, ok = QInputDialog.getText(self, "Start session log", "Session name (optional):")
        if not ok:
            return
        base_name = self._slugify(name) if str(name).strip() else "session"
        stamp = time.strftime("%Y%m%d-%H%M%S")
        session_dir = self.session_logs_dir / f"{stamp}_{base_name}"
        session_dir.mkdir(parents=True, exist_ok=False)
        self.session_dir = session_dir
        self.session_started_wall_s = time.time()
        self.session_started_mono_s = time.monotonic()
        self.session_ended_wall_s = None

        telemetry_path = session_dir / "telemetry.csv"
        fieldnames = [
            "timestamp_wall_s",
            "elapsed_s",
            "mode",
            "stream_active",
            "frame_age_ms",
            "desktop_timeout_ms",
            "filtered_pitch",
            "filtered_roll",
            "pitch_error",
            "roll_error",
            "correction_pitch",
            "correction_roll",
            "kp_pitch",
            "kd_pitch",
            "kp_roll",
            "kd_roll",
            "preview_enabled",
            "gait_running",
            "preview_profile",
            "upper_cmd_deg",
            "lower_cmd_deg",
            "frame_0",
            "frame_1",
            "frame_2",
            "frame_3",
            "frame_4",
            "frame_5",
            "frame_6",
            "frame_7",
        ]
        with telemetry_path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()

        self._write_session_metadata()
        self.log_session_event("session_started", port=self.client.port_name)
        self.session_button.setText("Stop session log")
        self.session_note_button.setEnabled(True)
        self.session_status_label.setText(f"Logging to {session_dir.name}")
        if self.last_status is not None:
            self.append_session_telemetry(self.last_status)

    def stop_session_logging(self) -> None:
        if not self.session_active or self.session_dir is None:
            return
        session_name = self.session_dir.name
        self.log_session_event("session_stopped")
        self.session_ended_wall_s = time.time()
        self._write_session_metadata()
        self.session_dir = None
        self.session_started_wall_s = None
        self.session_started_mono_s = None
        self.session_ended_wall_s = None
        self.session_button.setText("Start session log")
        self.session_note_button.setEnabled(False)
        self.session_status_label.setText(f"Saved session log to {session_name}")

    def add_session_note(self) -> None:
        if not self.session_active:
            return
        note, ok = QInputDialog.getMultiLineText(self, "Session note", "Note:")
        if not ok:
            return
        note = str(note).strip()
        if not note:
            return
        self.log_session_event("note", text=note)
        self.session_status_label.setText("Session note added.")

    def clear_telemetry(self) -> None:
        for values in self.telemetry_history.values():
            values.clear()
        self.attitude_plot.clear()
        self.correction_plot.clear()
        self.telemetry_summary_label.setText("No telemetry samples yet.")

    def append_telemetry(self, status: NanoStatus) -> None:
        sample = {
            "filtered_pitch": float(status.filtered_pitch),
            "filtered_roll": float(status.filtered_roll),
            "pitch_error": float(status.pitch_error),
            "roll_error": float(status.roll_error),
            "correction_pitch": float(status.correction_pitch),
            "correction_roll": float(status.correction_roll),
        }
        for key, value in sample.items():
            self.telemetry_history[key].append(float(value))
        self.attitude_plot.append_sample(sample)
        self.correction_plot.append_sample(sample)
        self.telemetry_summary_label.setText(
            f"Latest sample | pitch {status.filtered_pitch:+.2f} deg, roll {status.filtered_roll:+.2f} deg, "
            f"pitch error {status.pitch_error:+.2f}, roll error {status.roll_error:+.2f}, "
            f"pitch correction {status.correction_pitch:+.2f}, roll correction {status.correction_roll:+.2f}"
        )

    def safe_stop_nano(self) -> None:
        if not self.client.connected or not self.safe_stop_checkbox.isChecked():
            return
        if self.client.set_mode(NANO_MODE_STANDING):
            self.last_mode_sent = NANO_MODE_STANDING
            self.last_frame_sent = None

    def save_pid_preset(self) -> None:
        name, ok = QInputDialog.getText(self, "Save PID preset", "Preset name:")
        if not ok:
            return
        name = "".join(c for c in str(name).strip() if c not in '<>:"/\\|?*')
        if not name:
            return
        out_path = self.pid_presets_dir / f"{name}.json"
        data = {
            "kp_pitch": float(self.kp_pitch_spin.value()),
            "kd_pitch": float(self.kd_pitch_spin.value()),
            "kp_roll": float(self.kp_roll_spin.value()),
            "kd_roll": float(self.kd_roll_spin.value()),
        }
        out_path.write_text(json.dumps(data, indent=2), encoding="utf-8")
        self.log_session_event("preset_saved", file=out_path.name, **data)
        self.set_pid_dirty_state(self.pid_dirty, message=f"Saved preset to {out_path.name}")

    def load_pid_preset(self) -> None:
        fp, _selected = QFileDialog.getOpenFileName(
            self,
            "Load PID preset",
            str(self.pid_presets_dir),
            "JSON files (*.json);;All files (*.*)",
        )
        if not fp:
            return
        try:
            data = json.loads(Path(fp).read_text(encoding="utf-8"))
            pid = NanoPidValues(
                kp_pitch=float(data["kp_pitch"]),
                kd_pitch=float(data["kd_pitch"]),
                kp_roll=float(data["kp_roll"]),
                kd_roll=float(data["kd_roll"]),
            )
        except Exception as exc:  # noqa: BLE001
            QMessageBox.warning(self, "Load PID preset", f"Could not load preset:\n{exc}")
            return
        self.set_pid_widgets(pid)
        self.on_pid_changed()
        self.log_session_event(
            "preset_loaded",
            file=Path(fp).name,
            kp_pitch=float(pid.kp_pitch),
            kd_pitch=float(pid.kd_pitch),
            kp_roll=float(pid.kp_roll),
            kd_roll=float(pid.kd_roll),
        )
        self.set_pid_dirty_state(True, message=f"Loaded preset {Path(fp).name}. Apply when ready.")

    def refresh_ports(self) -> None:
        current = self.port_combo.currentText().strip()
        ports = self.client.list_ports()
        self.port_combo.blockSignals(True)
        try:
            self.port_combo.clear()
            self.port_combo.addItems(ports)
            if current:
                if current not in ports:
                    self.port_combo.addItem(current)
                self.port_combo.setCurrentText(current)
            elif ports:
                self.port_combo.setCurrentText(ports[0])
        finally:
            self.port_combo.blockSignals(False)
        if not ports and not current:
            self.status_label.setText("No serial ports detected yet")

    def toggle_connection(self) -> None:
        if self.client.connected:
            self.disconnect_client()
            return

        port = self.port_combo.currentText().strip()
        if not port:
            QMessageBox.warning(self, "Nano PID Tuner", "Enter or select a serial port first.")
            return
        if not self.client.connect(port):
            QMessageBox.warning(self, "Nano PID Tuner", self.client.last_error or "Failed to connect.")
            self.status_label.setText("Connection failed")
            return

        self.connect_button.setText("Disconnect")
        self.status_label.setText(f"Connected to {self.client.port_name}")
        self.status_timer.start()
        self.log_session_event("connected", port=self.client.port_name)
        self.arm_desktop_mode(show_error=True)
        self.poll_status(sync_widgets=True)
        if self.preview_checkbox.isChecked():
            self.update_frame_preview(send=True, force=True)
        self.update_workflow_status("Connected. Run safe startup before enabling live motion.")

    def disconnect_client(self) -> None:
        self.safe_stop_nano()
        self.status_timer.stop()
        self.log_session_event("disconnected", port=self.client.port_name)
        self.client.close()
        self.last_frame_sent = None
        self.last_mode_sent = None
        self.last_status = None
        self.clear_telemetry()
        self.connect_button.setText("Connect")
        self.status_label.setText("Disconnected")
        self.update_workflow_status()

    def on_preview_toggled(self, checked: bool) -> None:
        if checked and not self.client.connected:
            self.status_label.setText("Preview armed: connect to the Nano")
            return
        if checked:
            if not self.ensure_live_operation_allowed("enable live gait streaming"):
                self.preview_checkbox.blockSignals(True)
                try:
                    self.preview_checkbox.setChecked(False)
                finally:
                    self.preview_checkbox.blockSignals(False)
                self.update_workflow_status("Live preview stayed off because safety confirmation was not accepted.")
                return
            self.arm_desktop_mode(show_error=True)
            self.update_frame_preview(send=True, force=True)
            self.log_session_event("preview_toggled", enabled=True)
        else:
            self.safe_stop_nano()
            if self.safe_stop_checkbox.isChecked():
                self.status_label.setText("Live gait paused; Nano returned to stand")
            else:
                self.status_label.setText("Live gait paused")
            self.log_session_event("preview_toggled", enabled=False)
        self.update_workflow_status()

    def on_pose_changed(self, *_args) -> None:
        self.update_frame_preview(send=bool(self.preview_checkbox.isChecked()), force=False)

    def on_zero_clicked(self) -> None:
        if self.gait_timer.isActive():
            self.stop_gait()
        self.upper_control.set_value(0.0)
        self.lower_control.set_value(0.0)
        self.update_frame_preview(send=bool(self.preview_checkbox.isChecked()), force=True)

    def on_stand_clicked(self) -> None:
        if self.gait_timer.isActive():
            self.stop_gait()
        self.upper_control.set_value(0.0)
        self.lower_control.set_value(0.0)
        self.leg_combo.setCurrentText("FR")
        self.sync_checkbox.setChecked(False)
        self.update_frame_preview(send=bool(self.preview_checkbox.isChecked()), force=True)

    def on_gait_params_changed(self, *_args) -> None:
        params = self.current_gait_params()
        self.gait_status.setText(
            f"Trot profile ready. Cycle {params.cycle_s:.2f}s, stride {params.stride:.1f}, "
            f"lift {params.lift:.1f}, stance {params.stance_ratio * 100.0:.0f}%, "
            f"right turn {self.right_turn_spin.value():.1f}%, left turn {self.left_turn_spin.value():.1f}%."
        )
        if self.gait_engine is not None:
            self.gait_engine.set_params(params)

    def on_turn_profile_changed(self, *_args) -> None:
        self.on_gait_params_changed()
        if self.gait_timer.isActive():
            return
        self.update_frame_preview(send=bool(self.preview_checkbox.isChecked()), force=True)

    def toggle_gait(self) -> None:
        if self.gait_timer.isActive():
            self.stop_gait()
            return
        if self.gait_engine is None:
            QMessageBox.warning(self, "Gait Engine", "The leg solver could not be initialized for gait mode.")
            return
        if not self.ensure_live_operation_allowed("start the gait"):
            self.update_workflow_status("Gait start was cancelled because safety confirmation was not accepted.")
            return
        self.gait_engine.set_params(self.current_gait_params())
        self.gait_start_t = time.monotonic()
        self.gait_timer.start()
        self.gait_button.setText("Stop gait")
        self.gait_status.setText("Gait running")
        self.log_session_event(
            "gait_started",
            cycle_s=float(self.cycle_spin.value()),
            stride=float(self.stride_spin.value()),
            lift=float(self.lift_spin.value()),
            stance_pct=int(self.stance_spin.value()),
        )
        if self.preview_checkbox.isChecked():
            self.arm_desktop_mode(show_error=True)
        self.update_workflow_status()

    def stop_gait(self) -> None:
        self.gait_timer.stop()
        self.gait_button.setText("Start gait")
        self.gait_status.setText("Gait stopped")
        self.log_session_event("gait_stopped")
        self.update_workflow_status()

    def on_gait_tick(self) -> None:
        if self.gait_engine is None:
            self.stop_gait()
            return
        elapsed_s = float(max(0.0, time.monotonic() - float(self.gait_start_t)))
        frame, per_leg_cmds = self.gait_engine.sample(elapsed_s)
        summary = (
            f"Gait running | Profile {self.current_preview_profile().upper()} | "
            f"FR ({per_leg_cmds['FR'][0]:+.1f}, {per_leg_cmds['FR'][1]:+.1f}) "
            f"FL ({per_leg_cmds['FL'][0]:+.1f}, {per_leg_cmds['FL'][1]:+.1f}) "
            f"BL ({per_leg_cmds['BL'][0]:+.1f}, {per_leg_cmds['BL'][1]:+.1f}) "
            f"BR ({per_leg_cmds['BR'][0]:+.1f}, {per_leg_cmds['BR'][1]:+.1f})"
        )
        frame = self.apply_turn_profile(frame)
        self.render_frame(frame, summary=summary, send=bool(self.preview_checkbox.isChecked()), force=False)

    def on_pid_changed(self, *_args) -> None:
        self.set_pid_dirty_state(True)
        if not self.auto_pid_checkbox.isChecked():
            return
        self.pid_apply_timer.start()

    def push_pid_values(self, *, silent: bool = False) -> None:
        if not self.client.connected:
            if not silent:
                self.status_label.setText("Connect to the Nano before applying PID values")
            return
        if (
            (self.preview_checkbox.isChecked() or self.gait_timer.isActive())
            and not self.skip_pid_motion_warning_checkbox.isChecked()
            and not self.ensure_live_operation_allowed("apply PID changes during live motion")
        ):
            self.update_workflow_status("PID apply was cancelled because safety confirmation was not accepted.")
            return
        if not self.client.set_pid(self.current_pid_values()):
            if not silent:
                self.status_label.setText(self.client.last_error or "PID update failed")
            return
        self.log_session_event(
            "pid_applied",
            kp_pitch=float(self.kp_pitch_spin.value()),
            kd_pitch=float(self.kd_pitch_spin.value()),
            kp_roll=float(self.kp_roll_spin.value()),
            kd_roll=float(self.kd_roll_spin.value()),
        )
        self.set_pid_dirty_state(False, message="PID values applied to the Nano.")
        if not silent:
            self.status_label.setText("PID values pushed to Nano")
        self.poll_status(sync_widgets=False)

    def save_to_robot(self) -> None:
        if not self.client.connected:
            QMessageBox.warning(self, "Save to robot", "Connect to the Nano first.")
            return
        profiles, frame_interval_ms = self.saved_loop_profiles()
        if not self.client.save_turn_profiles_to_robot(
            profiles["straight"],
            profiles["right"],
            profiles["left"],
            pid=self.current_pid_values(),
            frame_interval_ms=frame_interval_ms,
        ):
            QMessageBox.warning(self, "Save to robot", self.client.last_error or "Failed to save loop to robot.")
            return
        self.log_session_event(
            "saved_to_robot",
            frame_interval_ms=int(frame_interval_ms),
            right_turn_pct=float(self.right_turn_spin.value()),
            left_turn_pct=float(self.left_turn_spin.value()),
            kp_pitch=float(self.kp_pitch_spin.value()),
            kd_pitch=float(self.kd_pitch_spin.value()),
            kp_roll=float(self.kp_roll_spin.value()),
            kd_roll=float(self.kd_roll_spin.value()),
        )
        self.status_label.setText("Saved straight/right/left loops + PID to robot. Remote 2/3/4 now play the stored slots.")
        self.gait_status.setText(
            f"Saved {SAVED_LOOP_FRAME_COUNT} keyframes per slot at ~{frame_interval_ms} ms/frame. Remote 2=straight, 3=right, 4=left."
        )
        self.update_workflow_status("Saved straight/right/left loops and PID to robot. Power cycles keep them, and remote 2/3/4 play the stored slots.")

    def poll_status(self, *, sync_widgets: bool = False) -> None:
        if not self.client.connected:
            return
        status = self.client.request_status(timeout_s=0.25)
        if status is None:
            self.last_status = None
            self.nano_status_label.setText(self.client.last_error or "Nano status unavailable")
            return
        self.last_status = status
        self.append_telemetry(status)
        self.append_session_telemetry(status)
        freshness = "ACTIVE" if status.stream_active else "STALE"
        self.nano_status_label.setText(
            f"Mode: {self.mode_name(status.mode)} | Stream: {freshness} | "
            f"Frame age {status.frame_age_ms} ms / timeout {status.desktop_timeout_ms} ms\n"
            f"Pitch {status.filtered_pitch:+.2f} deg | Roll {status.filtered_roll:+.2f} deg\n"
            f"Kp_pitch {status.pid.kp_pitch:.3f}  Kd_pitch {status.pid.kd_pitch:.3f}  "
            f"Kp_roll {status.pid.kp_roll:.3f}  Kd_roll {status.pid.kd_roll:.3f}\n"
            f"Pitch error {status.pitch_error:+.2f} | Roll error {status.roll_error:+.2f} | "
            f"Pitch correction {status.correction_pitch:+.2f} | Roll correction {status.correction_roll:+.2f}"
        )
        if sync_widgets:
            self.set_pid_widgets(status.pid)
            self.set_pid_dirty_state(False, message="PID values pulled from the Nano.")
        if self.preview_checkbox.isChecked() and not status.stream_active:
            self.status_label.setText("Nano desktop stream is stale; send a new frame or restart live gait.")
        self.update_workflow_status()

    def set_pid_widgets(self, pid: NanoPidValues) -> None:
        widgets = (
            (self.kp_pitch_spin, pid.kp_pitch),
            (self.kd_pitch_spin, pid.kd_pitch),
            (self.kp_roll_spin, pid.kp_roll),
            (self.kd_roll_spin, pid.kd_roll),
        )
        for widget, value in widgets:
            widget.blockSignals(True)
            try:
                widget.setValue(float(value))
            finally:
                widget.blockSignals(False)

    def arm_desktop_mode(self, *, show_error: bool) -> bool:
        if not self.client.connected:
            return False
        if self.last_mode_sent == NANO_MODE_DESKTOP_BALANCE:
            return True
        if self.client.set_mode(NANO_MODE_DESKTOP_BALANCE):
            self.last_mode_sent = NANO_MODE_DESKTOP_BALANCE
            return True
        if show_error:
            self.status_label.setText(self.client.last_error or "Failed to arm Nano desktop mode")
        return False

    def update_frame_preview(self, *, send: bool, force: bool) -> None:
        frame = self.current_frame()
        summary = (
            f"Leg: {self.leg_combo.currentText()} | "
            f"Profile: {self.current_preview_profile().upper()} | "
            f"Feet sync: {'ON' if self.sync_checkbox.isChecked() else 'OFF'} | "
            f"Upper: {self.upper_control.value():.1f} deg | Lower: {self.lower_control.value():.1f} deg | "
            f"Right turn: {self.right_turn_spin.value():.1f}% | Left turn: {self.left_turn_spin.value():.1f}%"
        )
        self.render_frame(frame, summary=summary, send=send, force=force)

    def render_frame(self, frame: list[int], *, summary: str, send: bool, force: bool) -> None:
        frame = [int(max(0, min(180, int(v)))) for v in frame]
        self.current_display_frame = list(frame)
        for i, value in enumerate(frame):
            self.frame_labels[i].setText(str(value))
        self.frame_summary.setText(summary)

        if self.recorder.is_recording:
            self.recorder.append(None, None, positions=frame, force=bool(self.gait_timer.isActive()))

        if not send or not self.preview_checkbox.isChecked() or not self.client.connected:
            return
        if not self.arm_desktop_mode(show_error=False):
            self.status_label.setText(self.client.last_error or "Failed to arm Nano desktop mode")
            return
        if not force and self.last_frame_sent == frame:
            return
        if self.client.send_frame(frame):
            self.last_frame_sent = list(frame)
            self.status_label.setText(f"Live base frame sent to {self.client.port_name}")
            return
        self.status_label.setText(self.client.last_error or "Live frame send failed")
        self.disconnect_client()

    def toggle_recording(self) -> None:
        if self.recorder.is_recording:
            self.recorder.stop()
            self.record_button.setText("Start recording")
            self.log_session_event("recording_stopped", file=self.recorder.out_path.name if self.recorder.out_path is not None else None)
            if self.recorder.out_path is not None:
                self.record_status.setText(f"Saved {self.recorder.out_path.name}")
            else:
                self.record_status.setText("Recording stopped")
            return

        out_path = self.recorder.start(None, None, positions=self.current_display_frame)
        self.record_button.setText("Stop recording")
        self.record_status.setText(f"Recording base frame stream to {out_path.name}")
        self.log_session_event("recording_started", file=out_path.name)

    def closeEvent(self, event) -> None:  # noqa: N802
        self.status_timer.stop()
        self.pid_apply_timer.stop()
        self.gait_timer.stop()
        if self.recorder.is_recording:
            self.recorder.stop()
            self.log_session_event("recording_stopped", file=self.recorder.out_path.name if self.recorder.out_path is not None else None)
        self.stop_session_logging()
        self.safe_stop_nano()
        self.client.close()
        super().closeEvent(event)


def main() -> None:
    app = QApplication(sys.argv)
    window = QtRecordingNanoWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
