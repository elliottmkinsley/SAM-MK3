from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import time

import numpy as np

from robot_config import LOWER_CHANNEL_INDICES, STANDING_POSITION, UPPER_CHANNEL_INDICES


@dataclass
class Recorder:
    """
    Minimal recorder: writes a .txt file with lines you can paste directly into
    `inmotion_angles.h` inside `INMOTION_FRAMES`.

    Throttles recording so you do not get too many points while dragging.
    """

    out_dir: Path
    is_recording: bool = False
    out_path: Path | None = None
    start_t: float = 0.0
    last_write_t: float = 0.0
    last_upper_deg: float | None = None
    last_lower_deg: float | None = None
    last_pos: list[int] | None = None
    first_frame: list[int] | None = None
    min_interval_s: float = 0.15
    min_delta_deg: float = 1.0
    rows_written: int = 0

    def _positions_array(self, upper_servo_deg: float, lower_servo_deg: float) -> list[int]:
        pos = list(STANDING_POSITION)
        u = int(np.clip(int(round(upper_servo_deg)), 0, 180))
        l = int(np.clip(int(round(lower_servo_deg)), 0, 180))
        for idx in UPPER_CHANNEL_INDICES:
            pos[idx] = u
        for idx in LOWER_CHANNEL_INDICES:
            pos[idx] = l
        return pos

    @staticmethod
    def _format_line(pos: list[int]) -> str:
        return "    {" + ", ".join(str(v) for v in pos) + "},\n"

    def _append_line(self, pos: list[int]) -> None:
        if self.out_path is None:
            return
        with self.out_path.open("a", encoding="utf-8") as f:
            f.write(self._format_line(pos))
        self.rows_written += 1

    def start(
        self,
        upper_servo_deg: float | None = None,
        lower_servo_deg: float | None = None,
        *,
        positions: list[int] | None = None,
    ) -> Path:
        self.is_recording = True
        self.start_t = time.monotonic()
        self.last_write_t = 0.0
        self.last_upper_deg = None
        self.last_lower_deg = None
        self.last_pos = None
        self.first_frame = None
        self.rows_written = 0

        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.out_path = self.out_dir / f"horn_recording_{stamp}.txt"

        self.append(upper_servo_deg, lower_servo_deg, positions=positions, force=True)
        if self.last_pos is not None:
            self.first_frame = list(self.last_pos)
        return self.out_path

    def stop(self) -> None:
        self.is_recording = False
        if self.out_path is None:
            return
        try:
            elapsed_s = float(max(0.0, time.monotonic() - float(self.start_t)))
        except Exception:
            elapsed_s = 0.0
        n = int(self.rows_written)
        if n <= 0:
            return

        total_ms = int(round(1000.0 * elapsed_s))
        intervals = max(1, n - 1)
        suggested_delay_ms = max(1, int(round(float(total_ms) / float(intervals))))
        try:
            with self.out_path.open("a", encoding="utf-8") as f:
                f.write(
                    "\n"
                    f"// Recorded {n} frames over ~{elapsed_s:.3f} s\n"
                    f"// Suggested Arduino (RobotControllerSimple):\n"
                    f"//   #define INMOTION_TOTAL_DURATION_MS {total_ms}\n"
                    f"//   // or: constexpr int INMOTION_FRAME_DELAY_MS = {suggested_delay_ms};\n"
                )
        except Exception:
            pass

    def append(
        self,
        upper_servo_deg: float | None,
        lower_servo_deg: float | None,
        *,
        positions: list[int] | None = None,
        force: bool = False,
    ) -> None:
        now = time.monotonic()
        if not force:
            if (now - self.last_write_t) < self.min_interval_s:
                return
            if positions is not None:
                if self.last_pos is not None and len(self.last_pos) == len(positions):
                    md = max(abs(int(a) - int(b)) for a, b in zip(positions, self.last_pos))
                    if md < int(round(self.min_delta_deg)):
                        return
            else:
                if upper_servo_deg is None or lower_servo_deg is None:
                    return
                if self.last_upper_deg is not None and abs(upper_servo_deg - self.last_upper_deg) < self.min_delta_deg:
                    if self.last_lower_deg is not None and abs(lower_servo_deg - self.last_lower_deg) < self.min_delta_deg:
                        return

        if positions is not None:
            pos = [int(np.clip(int(v), 0, 180)) for v in positions]
        else:
            if upper_servo_deg is None or lower_servo_deg is None:
                return
            pos = self._positions_array(float(upper_servo_deg), float(lower_servo_deg))
        self._append_line(pos)
        self.last_write_t = now
        self.last_pos = list(pos)
        if upper_servo_deg is not None:
            self.last_upper_deg = float(upper_servo_deg)
        if lower_servo_deg is not None:
            self.last_lower_deg = float(lower_servo_deg)
