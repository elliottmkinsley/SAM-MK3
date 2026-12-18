"""
Minimal planar (2D) servo horn model.

Scope (intentionally minimal):
- Model TWO rigid servo horns as line segments in 2D.
- Motor centers are fixed in world coordinates.
- Horn tips are computed from center + length + angle.

Coordinate system / angle convention (explicit):
- World frame: +X to the right, +Y up.
- Angles are in DEGREES for the public API.
- angle_deg = 0 points along +X.
- Positive angles rotate counter-clockwise (CCW) toward +Y.

Point names
- umm: upper motor middle (fixed motor center)
- uhm: upper horn middle (horn tip / crank pin)
- lmm: lower motor middle (fixed motor center)
- lhm: lower horn middle (horn tip / crank pin)

The linkage solver in kinematics_core.py uses the horn tips as crank pins.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

import numpy as np
import numpy.typing as npt


Vec2 = npt.NDArray[np.float64]


def _vec2(xy: Iterable[float]) -> Vec2:
    """Convert an (x, y) iterable into a float64 numpy (2,) vector."""
    a = np.asarray(tuple(xy), dtype=np.float64)
    if a.shape != (2,):
        raise ValueError(f"Expected shape (2,), got {a.shape}")
    return a


def point_from_angle(center_xy: Iterable[float], length: float, angle_deg: float) -> Vec2:
    """
    Compute horn tip position given:
    - center_xy: motor center (x, y)
    - length: horn length (same units as center coordinates)
    - angle_deg: absolute world angle in degrees (0° along +X, CCW positive)
    """
    c = _vec2(center_xy)
    theta = np.deg2rad(angle_deg)
    offset = np.array([np.cos(theta), np.sin(theta)], dtype=np.float64) * float(length)
    return c + offset


def angle_deg_from_points(center_xy: Iterable[float], tip_xy: Iterable[float]) -> float:
    """
    Compute absolute world angle in degrees from center->tip.
    Returns angle in degrees in range (-180, 180].
    """
    c = _vec2(center_xy)
    t = _vec2(tip_xy)
    v = t - c
    return float(np.rad2deg(np.arctan2(v[1], v[0])))


def _iter_dxf_tags_text(dxf_path: Path) -> Iterable[Tuple[int, str]]:
    """
    Minimal DXF tag iterator for ASCII DXF files.

    DXF stores entities as pairs of lines: group-code line, then value line.
    This function yields (group_code, value_str).

    Notes:
    - This is intentionally minimal; it supports the simple plotting needs of this project.
    - It assumes the DXF is text (ASCII-like). If you have binary DXF, convert/export as ASCII.
    """
    with dxf_path.open("r", encoding="utf-8", errors="ignore") as f:
        while True:
            code_line = f.readline()
            if not code_line:
                break
            value_line = f.readline()
            if not value_line:
                break
            try:
                code = int(code_line.strip())
            except ValueError:
                # Skip malformed records
                continue
            yield code, value_line.rstrip("\r\n")


@dataclass(frozen=True)
class _DxfLine:
    p0: Vec2
    p1: Vec2
    layer: str


@dataclass(frozen=True)
class _DxfPolyline:
    pts: List[Vec2]
    closed: bool
    layer: str


@dataclass(frozen=True)
class _DxfCircle:
    center: Vec2
    radius: float
    layer: str


@dataclass(frozen=True)
class _DxfArc:
    center: Vec2
    radius: float
    start_deg: float
    end_deg: float
    layer: str


def read_dxf_geometry_2d(dxf_path: Path) -> Tuple[List[_DxfLine], List[_DxfPolyline], List[_DxfCircle], List[_DxfArc]]:
    """
    Read a subset of 2D DXF geometry from the ENTITIES section:
    - LINE
    - LWPOLYLINE
    - CIRCLE
    - ARC

    Returns lists of lightweight entity records suitable for matplotlib plotting.
    """
    lines: List[_DxfLine] = []
    polylines: List[_DxfPolyline] = []
    circles: List[_DxfCircle] = []
    arcs: List[_DxfArc] = []

    in_entities = False
    current_type: Optional[str] = None
    current_layer = "0"

    # Accumulators for the currently-parsed entity
    x10 = y20 = x11 = y21 = None
    lw_pts: List[Vec2] = []
    lw_closed = False
    cx = cy = r40 = a50 = a51 = None

    def _flush_current() -> None:
        nonlocal current_type, current_layer
        nonlocal x10, y20, x11, y21, lw_pts, lw_closed
        nonlocal cx, cy, r40, a50, a51

        if current_type == "LINE":
            if None not in (x10, y20, x11, y21):
                lines.append(_DxfLine(_vec2((x10, y20)), _vec2((x11, y21)), current_layer))
        elif current_type == "LWPOLYLINE":
            if lw_pts:
                polylines.append(_DxfPolyline(list(lw_pts), lw_closed, current_layer))
        elif current_type == "CIRCLE":
            if None not in (cx, cy, r40):
                circles.append(_DxfCircle(_vec2((cx, cy)), float(r40), current_layer))
        elif current_type == "ARC":
            if None not in (cx, cy, r40, a50, a51):
                arcs.append(_DxfArc(_vec2((cx, cy)), float(r40), float(a50), float(a51), current_layer))

        # Reset for next entity
        current_type = None
        current_layer = "0"
        x10 = y20 = x11 = y21 = None
        lw_pts = []
        lw_closed = False
        cx = cy = r40 = a50 = a51 = None

    for code, value in _iter_dxf_tags_text(dxf_path):
        if code == 0 and value == "SECTION":
            continue
        if code == 2 and value == "ENTITIES":
            in_entities = True
            continue
        if code == 0 and value == "ENDSEC":
            if in_entities:
                _flush_current()
            in_entities = False
            continue
        if not in_entities:
            continue

        # Entity boundary
        if code == 0:
            _flush_current()
            if value in {"LINE", "LWPOLYLINE", "CIRCLE", "ARC"}:
                current_type = value
            else:
                current_type = None
            continue

        if current_type is None:
            continue

        # Common: layer name
        if code == 8:
            current_layer = value
            continue

        # Parse supported entity fields
        if current_type == "LINE":
            if code == 10:
                x10 = float(value)
            elif code == 20:
                y20 = float(value)
            elif code == 11:
                x11 = float(value)
            elif code == 21:
                y21 = float(value)
        elif current_type == "LWPOLYLINE":
            if code == 70:
                # bit 1 means "closed"
                lw_closed = (int(float(value)) & 1) == 1
            elif code == 10:
                lw_pts.append(_vec2((float(value), 0.0)))  # y filled when code 20 arrives
            elif code == 20 and lw_pts:
                lw_pts[-1][1] = float(value)
        elif current_type in {"CIRCLE", "ARC"}:
            if code == 10:
                cx = float(value)
            elif code == 20:
                cy = float(value)
            elif code == 40:
                r40 = float(value)
            elif current_type == "ARC":
                if code == 50:
                    a50 = float(value)
                elif code == 51:
                    a51 = float(value)

    # If file ends while still in ENTITIES
    if in_entities:
        _flush_current()

    return lines, polylines, circles, arcs


def plot_dxf(ax, dxf_path: Path, *, color: str = "0.75", lw: float = 1.0, alpha: float = 0.8, label: str = "DXF") -> None:
    """Plot supported DXF geometry on the given matplotlib axes."""
    lines, polylines, circles, arcs = read_dxf_geometry_2d(dxf_path)

    did_label = False
    def _maybe_label() -> Optional[str]:
        nonlocal did_label
        if did_label:
            return None
        did_label = True
        return label

    for ent in lines:
        ax.plot([ent.p0[0], ent.p1[0]], [ent.p0[1], ent.p1[1]], color=color, lw=lw, alpha=alpha, label=_maybe_label())

    for ent in polylines:
        if len(ent.pts) < 2:
            continue
        pts = ent.pts + ([ent.pts[0]] if ent.closed else [])
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        ax.plot(xs, ys, color=color, lw=lw, alpha=alpha, label=_maybe_label())

    # Circles/arcs are sampled as polylines for simplicity.
    for ent in circles:
        t = np.linspace(0.0, 2.0 * np.pi, 180)
        xs = ent.center[0] + ent.radius * np.cos(t)
        ys = ent.center[1] + ent.radius * np.sin(t)
        ax.plot(xs, ys, color=color, lw=lw, alpha=alpha, label=_maybe_label())

    for ent in arcs:
        start = float(ent.start_deg)
        end = float(ent.end_deg)
        # DXF arcs are CCW from start to end; if end < start, wrap through 360.
        if end < start:
            end += 360.0
        t = np.deg2rad(np.linspace(start, end, 120))
        xs = ent.center[0] + ent.radius * np.cos(t)
        ys = ent.center[1] + ent.radius * np.sin(t)
        ax.plot(xs, ys, color=color, lw=lw, alpha=alpha, label=_maybe_label())


def horns_from_dxf(dxf_path: Path) -> Tuple[ServoHorn2D, ServoHorn2D]:
    """
    Create (upper, lower) ServoHorn2D instances from a DXF that contains exactly
    the two horn segments as LINE entities.

    How it assigns upper vs lower:
    - Sorts LINE entities by the Y value of their midpoint (higher midpoint => upper).

    Which endpoint is treated as motor center vs horn tip:
    - The endpoint with the smaller X is used as the "center" for the upper horn (left motor).
    - The endpoint with the larger Y is used as the "tip" for the lower horn (upper crank pin),
      so the center becomes the lower endpoint.

    This matches the typical layout in your reference sketch (upper motor on the left, lower motor at the bottom).
    If your DXF changes, adjust this function (kept intentionally small).
    """
    lines, _, _, _ = read_dxf_geometry_2d(dxf_path)
    if len(lines) < 2:
        raise ValueError(f"Expected at least 2 LINE entities in {dxf_path.name}, found {len(lines)}")

    def seg_len(ent: _DxfLine) -> float:
        v = ent.p1 - ent.p0
        return float(np.hypot(v[0], v[1]))

    # If the DXF contains more than the two horns (e.g. extra linkage lines),
    # select the *pair* of long segments with the most similar lengths.
    # This matches the common case where upper/lower horns are the same length.
    if len(lines) > 2:
        lens = [seg_len(ln) for ln in lines]
        max_len = max(lens)
        cand_count = min(12, len(lines))
        cand_idx = sorted(range(len(lines)), key=lambda i: lens[i], reverse=True)[:cand_count]

        best_pair = None
        best_diff = float("inf")
        best_avg = -float("inf")
        for a_i in range(len(cand_idx)):
            i = cand_idx[a_i]
            for b_i in range(a_i + 1, len(cand_idx)):
                j = cand_idx[b_i]
                li = lens[i]
                lj = lens[j]
                avg = 0.5 * (li + lj)
                # Avoid picking two tiny equal-length construction lines.
                if avg < 0.35 * max_len:
                    continue
                diff = abs(li - lj)
                if (diff < best_diff) or (diff == best_diff and avg > best_avg):
                    best_diff = diff
                    best_avg = avg
                    best_pair = (i, j)

        if best_pair is not None:
            lines_sorted = [lines[best_pair[0]], lines[best_pair[1]]]
        else:
            lines_sorted = sorted(lines, key=seg_len, reverse=True)[:2]
    else:
        lines_sorted = list(lines)

    # Upper vs lower by midpoint Y
    lines_sorted = sorted(lines_sorted, key=lambda e: float(((e.p0 + e.p1) * 0.5)[1]), reverse=True)
    upper_line, lower_line = lines_sorted[0], lines_sorted[1]

    # Upper: motor is on the left in the sketch (smaller X).
    if upper_line.p0[0] <= upper_line.p1[0]:
        umm, uhm = upper_line.p0, upper_line.p1
    else:
        umm, uhm = upper_line.p1, upper_line.p0

    # Lower: motor is at the bottom in the sketch (smaller Y). Tip is the upper endpoint.
    if lower_line.p0[1] <= lower_line.p1[1]:
        lmm, lhm = lower_line.p0, lower_line.p1
    else:
        lmm, lhm = lower_line.p1, lower_line.p0

    # Your DXF endpoint ordering is opposite to the labels we want here:
    # swap center<->tip so the plotted labels match your convention.
    umm, uhm = uhm, umm
    lmm, lhm = lhm, lmm

    upper_len = float(np.linalg.norm(uhm - umm))
    lower_len = float(np.linalg.norm(lhm - lmm))
    upper_start = angle_deg_from_points(umm, uhm)
    lower_start = angle_deg_from_points(lmm, lhm)

    upper = ServoHorn2D(name="upper", center_xy=umm, length=upper_len, start_angle_deg=upper_start)
    lower = ServoHorn2D(name="lower", center_xy=lmm, length=lower_len, start_angle_deg=lower_start)
    return upper, lower


@dataclass
class ServoHorn2D:
    """
    Single servo horn in 2D.

    - `center_xy` is fixed in world coordinates.
    - `start_angle_deg` defines the reference pose (NOT an extra DOF).
    - `command_deg` is the commanded offset relative to the start angle.
      The absolute horn angle is: start_angle_deg + command_deg
    """

    name: str
    center_xy: Vec2
    length: float
    start_angle_deg: float
    command_deg: float = 0.0

    @property
    def angle_deg(self) -> float:
        """Absolute world angle of the horn (degrees)."""
        return float(self.start_angle_deg + self.command_deg)

    @property
    def tip_xy(self) -> Vec2:
        """Computed tip position in world coordinates."""
        return point_from_angle(self.center_xy, self.length, self.angle_deg)

    def set_command_deg(self, command_deg: float) -> None:
        """Update horn pose from a commanded offset angle (degrees)."""
        self.command_deg = float(command_deg)

    def set_absolute_angle_deg(self, angle_deg: float) -> None:
        """
        Set the horn to an absolute world angle (degrees) and update command offset accordingly.
        Useful if you have an absolute angle from measurement/simulation.
        """
        self.command_deg = float(angle_deg - self.start_angle_deg)

    def measured_angle_deg(self) -> float:
        """
        Report the current horn angle in degrees based on the current geometry (center->tip).
        For this minimal model it should match `angle_deg` (modulo numeric precision).
        """
        return angle_deg_from_points(self.center_xy, self.tip_xy)

    def segment_xy(self) -> Tuple[Vec2, Vec2]:
        """Return (center_xy, tip_xy) endpoints for plotting."""
        return self.center_xy, self.tip_xy


def plot_horns(ax, upper: ServoHorn2D, lower: ServoHorn2D, title: str) -> None:
    """Simple matplotlib plot: centers, segments, and point labels."""
    umm, uhm = upper.segment_xy()
    lmm, lhm = lower.segment_xy()

    # Segments
    ax.plot([umm[0], uhm[0]], [umm[1], uhm[1]], "-", lw=3, label=f"{upper.name} horn")
    ax.plot([lmm[0], lhm[0]], [lmm[1], lhm[1]], "-", lw=3, label=f"{lower.name} horn")

    # Centers + tips
    ax.scatter([umm[0], lmm[0]], [umm[1], lmm[1]], s=60, marker="o", zorder=3, label="motor centers")
    ax.scatter([uhm[0], lhm[0]], [uhm[1], lhm[1]], s=60, marker="s", zorder=3, label="horn tips")

    # Labels for the 4 named points
    ax.annotate("umm", xy=(umm[0], umm[1]), xytext=(6, 6), textcoords="offset points")
    ax.annotate("uhm", xy=(uhm[0], uhm[1]), xytext=(6, 6), textcoords="offset points")
    ax.annotate("lmm", xy=(lmm[0], lmm[1]), xytext=(6, 6), textcoords="offset points")
    ax.annotate("lhm", xy=(lhm[0], lhm[1]), xytext=(6, 6), textcoords="offset points")

    ax.set_title(title)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.legend(loc="best")


def main() -> None:
    """
    Demo:
    - define example motor centers (umm, lmm)
    - define horn lengths + start angles
    - plot initial pose
    - update to a second test pose and plot that too
    """
    import matplotlib.pyplot as plt

    # If a DXF exists next to this script, we use it as the source-of-truth geometry
    # so the plotted horns match your CAD sketch directly.
    dxf_path = Path(__file__).with_name("Leg_Kinematics.dxf")

    if dxf_path.exists():
        upper, lower = horns_from_dxf(dxf_path)
    else:
        # Fallback example if the DXF isn't present.
        umm = _vec2((0.0, 0.0))
        lmm = _vec2((60.0, -10.0))
        upper = ServoHorn2D(name="upper", center_xy=umm, length=25.0, start_angle_deg=20.0)
        lower = ServoHorn2D(name="lower", center_xy=lmm, length=30.0, start_angle_deg=-15.0)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 5), constrained_layout=True)

    # Initial pose: exactly the DXF-defined reference (commanded offsets = 0)
    if dxf_path.exists():
        plot_dxf(ax1, dxf_path, color="0.15", lw=2.0, alpha=0.9, label="CAD")
    plot_horns(
        ax1,
        upper,
        lower,
        title=(
            "Initial pose (reference)\n"
            f"upper={upper.angle_deg:.1f}°, lower={lower.angle_deg:.1f}°"
        ),
    )

    # Second pose: apply small commanded offsets (easy to change)
    upper.set_command_deg(+15.0)
    lower.set_command_deg(-15.0)

    if dxf_path.exists():
        plot_dxf(ax2, dxf_path, color="0.15", lw=2.0, alpha=0.35, label="CAD")
    plot_horns(
        ax2,
        upper,
        lower,
        title=(
            "Second pose (commanded offsets)\n"
            f"upper={upper.angle_deg:.1f}°, lower={lower.angle_deg:.1f}°"
        ),
    )

    plt.show()


if __name__ == "__main__":
    main()
