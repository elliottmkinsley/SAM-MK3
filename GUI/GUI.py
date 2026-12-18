"""
Planar leg editor and trajectory recorder.

Loads the two servo horns and linkage from Leg_Kinematics.dxf. An optional
Servo_Kinematics.dxf beside this module takes precedence. Use the drawing
tools to map a foot path to a sequence of servo targets. The older live
preview uses a separate protocol from the MK3 Nano.

Coordinate system / angle convention:
- +X right, +Y up
- 0° along +X
- CCW positive

Run:
  python GUI.py
"""

from __future__ import annotations

from dataclasses import dataclass
from collections import deque
import json
from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import numpy.typing as npt

import matplotlib.pyplot as plt
from matplotlib.axes import Axes
from matplotlib.lines import Line2D
from matplotlib.text import Text
from matplotlib.widgets import Button, CheckButtons, RadioButtons, Slider, TextBox

from kinematics_core import (
    Vec2,
    _flat_tol_from_percent,
    _flp_from_llc_ulc_lowercmd,
    _foot_flat_error_y,
    _lhm_from_lower_cmd,
    _lhm_llc_len_from_linkage,
    _rot2,
    _solve_cmds_for_flp_target,
    _solve_llc_from_ulc_and_lhm,
    _solve_nearest_flat_pose,
    _solve_slc_pure,
    _ulc_from_ba_slc,
    _unit,
    _v2,
)
from frame_builder import build_basic_frame
from live_preview import LivePreviewClient
from recording import Recorder
from robot_config import STANDING_POSITION, sync_signs_relative_to_fr
from servo_horns import ServoHorn2D, horns_from_dxf, plot_dxf
from trajectory_model import (
    _arc_height_from_signed_amount,
    _circle_from_3pts,
    _preview_segment_points,
    _sample_arc,
    _sample_line,
    _snap_to_existing_vertex,
)

import flp
import foot_points

import time
import importlib.util

try:
    import tkinter as _tk
    from tkinter import filedialog as _filedialog
    from tkinter import simpledialog as _simpledialog
except Exception:  # noqa: BLE001
    _tk = None
    _filedialog = None
    _simpledialog = None

def _set_slider_enabled(sl: Slider, enabled: bool) -> None:
    sl.set_active(bool(enabled))
    if enabled:
        sl.ax.set_facecolor((1, 1, 1, 1))
        sl.poly.set_facecolor("#1f77b4")
        sl.valtext.set_color("black")
        sl.label.set_color("black")
    else:
        sl.ax.set_facecolor((0.92, 0.92, 0.92, 1))
        sl.poly.set_facecolor((0.75, 0.75, 0.75, 1))
        sl.valtext.set_color("0.4")
        sl.label.set_color("0.4")
@dataclass
class HornArtists:
    upper_line: Line2D
    lower_line: Line2D
    uhm_slc_line: Line2D
    ba_slc_line: Line2D
    slc_ulc_line: Line2D
    lhm_llc_line: Line2D
    ulc_llc_line: Line2D
    llc_flp_line: Line2D
    flp_fb_line: Line2D
    flp_ff_line: Line2D
    centers_scatter: any
    tips_scatter: any
    slc_ba_scatter: any
    ulc_llc_scatter: any
    flp_scatter: any
    fb_ff_scatter: any
    umm_label: Text
    uhm_label: Text
    lmm_label: Text
    lhm_label: Text
    ba_label: Text
    slc_label: Text
    ulc_label: Text
    llc_label: Text
    flp_label: Text
    fb_label: Text
    ff_label: Text
    angles_text: Text
    slc_ba: any
    ulc_llc: any
    flp: any
    foot_points: any
    ulc_llc_len: float


def _make_artists(ax: Axes, upper: ServoHorn2D, lower: ServoHorn2D, *, dxf_path: Path | None, status_ax: Axes | None = None) -> HornArtists:
    umm, uhm = upper.segment_xy()
    lmm, lhm = lower.segment_xy()

    (upper_line,) = ax.plot([umm[0], uhm[0]], [umm[1], uhm[1]], "-", lw=3, color="#f39c12", label="upper horn")
    (lower_line,) = ax.plot([lmm[0], lhm[0]], [lmm[1], lhm[1]], "-", lw=3, color="#f39c12", alpha=0.9, label="lower horn")

    # SLC + BA linkage (loaded dynamically from `slc+ba.py`)
    slc_ba = _load_slc_ba_linkage(upper, dxf_path=dxf_path)
    slc = slc_ba.solve_slc(uhm)
    ba = slc_ba.ba_xy

    (uhm_slc_line,) = ax.plot([uhm[0], slc[0]], [uhm[1], slc[1]], "-", lw=3, color="#2a9d8f", label="uhm→slc")
    (ba_slc_line,) = ax.plot([ba[0], slc[0]], [ba[1], slc[1]], "-", lw=3, color="#2a9d8f", alpha=0.95, label="ba→slc")

    # ULC + LLC linkage (loaded dynamically from `ulc+llc.py`)
    ulc_llc = _load_ulc_llc_linkage(dxf_path=dxf_path, ba=ba, slc=slc, uhm=uhm, lmm=lmm, lhm=lhm)
    ulc = ulc_llc.solve_ulc(ba_xy=ba, slc_xy=slc)
    llc_raw = ulc_llc.solve_llc(lmm_xy=lmm, lhm_xy=lhm, lower_cmd_deg=float(lower.command_deg))
    ulc_llc_len = float(np.linalg.norm(llc_raw - ulc))
    lhm_llc_len = _lhm_llc_len_from_linkage(ulc_llc)
    llc = _solve_llc_from_ulc_and_lhm(
        ulc_xy=ulc,
        ulc_llc_len=ulc_llc_len,
        lhm_xy=lhm,
        lhm_llc_len=lhm_llc_len,
        last_llc_xy=llc_raw,
    )
    if llc is None:
        llc = llc_raw
    ulc_llc.last_llc_xy = np.asarray(llc, dtype=np.float64).copy()

    (slc_ulc_line,) = ax.plot([slc[0], ulc[0]], [slc[1], ulc[1]], "-", lw=3, color="#457b9d", alpha=0.95, label="slc→ulc")
    (lhm_llc_line,) = ax.plot([lhm[0], llc[0]], [lhm[1], llc[1]], "-", lw=3, color="#457b9d", alpha=0.95, label="lhm→llc")
    (ulc_llc_line,) = ax.plot([ulc[0], llc[0]], [ulc[1], llc[1]], "-", lw=3, color="#457b9d", alpha=0.95, label="ulc→llc")

    flp_link = flp.init_linkage(
        dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None,
        ulc_xy=ulc,
        lhm_xy=lhm,
        llc_xy=llc,
    )
    flp_xy = flp_link.solve_flp(llc_xy=llc, ulc_xy=ulc, lower_cmd_deg=float(lower.command_deg))
    (llc_flp_line,) = ax.plot([llc[0], flp_xy[0]], [llc[1], flp_xy[1]], "-", lw=3, color="#457b9d", alpha=0.95, label="llc→flp")

    foot = foot_points.init_linkage(
        dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None,
        ulc_xy=ulc,
        llc_xy=llc,
        flp_xy=flp_xy,
    )
    fb_xy, ff_xy = foot.solve(ulc_xy=ulc, llc_xy=llc, flp_xy=flp_xy)
    (flp_fb_line,) = ax.plot([flp_xy[0], fb_xy[0]], [flp_xy[1], fb_xy[1]], "-", lw=3, color="#457b9d", alpha=0.95, label="flp→fb")
    (flp_ff_line,) = ax.plot([flp_xy[0], ff_xy[0]], [flp_xy[1], ff_xy[1]], "-", lw=3, color="#457b9d", alpha=0.95, label="flp→ff")

    centers_scatter = ax.scatter([umm[0], lmm[0]], [umm[1], lmm[1]], s=70, marker="o", zorder=3, color="#f39c12", edgecolor="k", linewidths=0.5, label="motor centers")
    tips_scatter = ax.scatter([uhm[0], lhm[0]], [uhm[1], lhm[1]], s=70, marker="s", zorder=3, color="#f39c12", edgecolor="k", linewidths=0.5, label="horn tips")
    slc_ba_scatter = ax.scatter([ba[0], slc[0]], [ba[1], slc[1]], s=70, marker="D", zorder=3, color="#2a9d8f", edgecolor="k", linewidths=0.5, label="ba/slc")
    ulc_llc_scatter = ax.scatter([ulc[0], llc[0]], [ulc[1], llc[1]], s=70, marker="^", zorder=3, color="#457b9d", edgecolor="k", linewidths=0.5, label="ulc/llc")
    flp_scatter = ax.scatter(
        [flp_xy[0]],
        [flp_xy[1]],
        s=70,
        marker="v",
        zorder=3,
        color="#457b9d",
        edgecolor="k",
        linewidths=0.5,
        label="flp",
        picker=10,
    )
    fb_ff_scatter = ax.scatter([fb_xy[0], ff_xy[0]], [fb_xy[1], ff_xy[1]], s=60, marker=">", zorder=3, color="#457b9d", edgecolor="k", linewidths=0.5, label="fb/ff")

    umm_label = ax.text(umm[0], umm[1], "umm", ha="left", va="bottom")
    uhm_label = ax.text(uhm[0], uhm[1], "uhm", ha="left", va="bottom")
    lmm_label = ax.text(lmm[0], lmm[1], "lmm", ha="left", va="bottom")
    lhm_label = ax.text(lhm[0], lhm[1], "lhm", ha="left", va="bottom")
    ba_label = ax.text(ba[0], ba[1], "ba", ha="left", va="bottom")
    slc_label = ax.text(slc[0], slc[1], "slc", ha="left", va="bottom")
    ulc_label = ax.text(ulc[0], ulc[1], "ulc", ha="left", va="bottom")
    llc_label = ax.text(llc[0], llc[1], "llc", ha="left", va="bottom")
    flp_label = ax.text(flp_xy[0], flp_xy[1], "flp", ha="left", va="bottom")
    fb_label = ax.text(fb_xy[0], fb_xy[1], "fb", ha="left", va="bottom")
    ff_label = ax.text(ff_xy[0], ff_xy[1], "ff", ha="left", va="bottom")

    host_ax = status_ax if status_ax is not None else ax
    angles_text = host_ax.text(
        0.02,
        0.98,
        "",
        transform=host_ax.transAxes,
        ha="left",
        va="top",
        fontsize=10,
        bbox=dict(boxstyle="round,pad=0.3", facecolor="white", alpha=0.75, edgecolor="0.7"),
    )

    return HornArtists(
        upper_line=upper_line,
        lower_line=lower_line,
        uhm_slc_line=uhm_slc_line,
        ba_slc_line=ba_slc_line,
        slc_ulc_line=slc_ulc_line,
        lhm_llc_line=lhm_llc_line,
        ulc_llc_line=ulc_llc_line,
        llc_flp_line=llc_flp_line,
        flp_fb_line=flp_fb_line,
        flp_ff_line=flp_ff_line,
        centers_scatter=centers_scatter,
        tips_scatter=tips_scatter,
        slc_ba_scatter=slc_ba_scatter,
        ulc_llc_scatter=ulc_llc_scatter,
        flp_scatter=flp_scatter,
        fb_ff_scatter=fb_ff_scatter,
        umm_label=umm_label,
        uhm_label=uhm_label,
        lmm_label=lmm_label,
        lhm_label=lhm_label,
        ba_label=ba_label,
        slc_label=slc_label,
        ulc_label=ulc_label,
        llc_label=llc_label,
        flp_label=flp_label,
        fb_label=fb_label,
        ff_label=ff_label,
        angles_text=angles_text,
        slc_ba=slc_ba,
        ulc_llc=ulc_llc,
        flp=flp_link,
        foot_points=foot,
        ulc_llc_len=ulc_llc_len,
    )


def _update_artists(artists: HornArtists, upper: ServoHorn2D, lower: ServoHorn2D) -> None:
    umm, uhm = upper.segment_xy()
    artists.upper_line.set_data([umm[0], uhm[0]], [umm[1], uhm[1]])

    lmm, lhm = lower.segment_xy()
    artists.lower_line.set_data([lmm[0], lhm[0]], [lmm[1], lhm[1]])

    artists.centers_scatter.set_offsets(np.array([[umm[0], umm[1]], [lmm[0], lmm[1]]], dtype=np.float64))
    artists.tips_scatter.set_offsets(np.array([[uhm[0], uhm[1]], [lhm[0], lhm[1]]], dtype=np.float64))

    slc = artists.slc_ba.solve_slc(uhm)
    ba = artists.slc_ba.ba_xy
    artists.uhm_slc_line.set_data([uhm[0], slc[0]], [uhm[1], slc[1]])
    artists.ba_slc_line.set_data([ba[0], slc[0]], [ba[1], slc[1]])
    artists.slc_ba_scatter.set_offsets(np.array([[ba[0], ba[1]], [slc[0], slc[1]]], dtype=np.float64))

    ulc = artists.ulc_llc.solve_ulc(ba_xy=ba, slc_xy=slc)
    lhm_llc_len = _lhm_llc_len_from_linkage(artists.ulc_llc)
    llc = _solve_llc_from_ulc_and_lhm(
        ulc_xy=ulc,
        ulc_llc_len=float(artists.ulc_llc_len),
        lhm_xy=lhm,
        lhm_llc_len=lhm_llc_len,
        last_llc_xy=getattr(artists.ulc_llc, "last_llc_xy", None),
    )
    if llc is None:
        # Infeasible pose; keep continuity (callback will revert sliders).
        llc = getattr(artists.ulc_llc, "last_llc_xy", None)
        if llc is None:
            llc = artists.ulc_llc.solve_llc(lmm_xy=lmm, lhm_xy=lhm, lower_cmd_deg=float(lower.command_deg))
    artists.ulc_llc.last_llc_xy = np.asarray(llc, dtype=np.float64).copy()
    artists.slc_ulc_line.set_data([slc[0], ulc[0]], [slc[1], ulc[1]])
    artists.lhm_llc_line.set_data([lhm[0], llc[0]], [lhm[1], llc[1]])
    artists.ulc_llc_line.set_data([ulc[0], llc[0]], [ulc[1], llc[1]])
    artists.ulc_llc_scatter.set_offsets(np.array([[ulc[0], ulc[1]], [llc[0], llc[1]]], dtype=np.float64))

    flp_xy = artists.flp.solve_flp(llc_xy=llc, ulc_xy=ulc, lower_cmd_deg=float(lower.command_deg))
    artists.llc_flp_line.set_data([llc[0], flp_xy[0]], [llc[1], flp_xy[1]])
    artists.flp_scatter.set_offsets(np.array([[flp_xy[0], flp_xy[1]]], dtype=np.float64))

    fb_xy, ff_xy = artists.foot_points.solve(ulc_xy=ulc, llc_xy=llc, flp_xy=flp_xy)
    artists.flp_fb_line.set_data([flp_xy[0], fb_xy[0]], [flp_xy[1], fb_xy[1]])
    artists.flp_ff_line.set_data([flp_xy[0], ff_xy[0]], [flp_xy[1], ff_xy[1]])
    artists.fb_ff_scatter.set_offsets(np.array([[fb_xy[0], fb_xy[1]], [ff_xy[0], ff_xy[1]]], dtype=np.float64))

    # Nudge labels slightly so they don't sit directly on points
    def _set_label(lbl: Text, p: Vec2, name: str) -> None:
        lbl.set_position((float(p[0]) + 2.0, float(p[1]) + 2.0))
        lbl.set_text(name)

    _set_label(artists.umm_label, umm, "umm")
    _set_label(artists.uhm_label, uhm, "uhm")
    _set_label(artists.lmm_label, lmm, "lmm")
    _set_label(artists.lhm_label, lhm, "lhm")
    _set_label(artists.ba_label, ba, "ba")
    _set_label(artists.slc_label, slc, "slc")
    _set_label(artists.ulc_label, ulc, "ulc")
    _set_label(artists.llc_label, llc, "llc")
    _set_label(artists.flp_label, flp_xy, "flp")
    _set_label(artists.fb_label, fb_xy, "fb")
    _set_label(artists.ff_label, ff_xy, "ff")

    artists.angles_text.set_text(
        "Angles (deg)\n"
        f"upper: {upper.angle_deg:7.2f} (cmd {upper.command_deg:+.2f})\n"
        f"lower: {lower.angle_deg:7.2f} (cmd {lower.command_deg:+.2f})"
    )


def _load_slc_ba_linkage(upper: ServoHorn2D, *, dxf_path: Path | None) -> any:
    """
    Load `slc+ba.py` by filename (the '+' isn't importable normally),
    and create the linkage object.
    """
    mod_path = Path(__file__).with_name("slc+ba.py")
    if not mod_path.exists():
        raise FileNotFoundError(f"Missing {mod_path.name}. Expected it next to GUI.py")

    spec = importlib.util.spec_from_file_location("slc_ba_module", str(mod_path))
    if spec is None or spec.loader is None:
        raise ImportError(f"Could not load module spec for {mod_path}")
    mod = importlib.util.module_from_spec(spec)
    # Ensure the module is visible in sys.modules (dataclasses relies on it).
    import sys

    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)  # type: ignore[attr-defined]

    umm, uhm = upper.segment_xy()
    return mod.init_linkage(dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None, umm_xy=umm, uhm_xy=uhm)


def _load_ulc_llc_linkage(*, dxf_path: Path | None, ba: Vec2, slc: Vec2, uhm: Vec2, lmm: Vec2, lhm: Vec2) -> any:
    """
    Load `ulc+llc.py` by filename (the '+' isn't importable normally),
    and create the linkage object.
    """
    mod_path = Path(__file__).with_name("ulc+llc.py")
    if not mod_path.exists():
        raise FileNotFoundError(f"Missing {mod_path.name}. Expected it next to GUI.py")

    spec = importlib.util.spec_from_file_location("ulc_llc_module", str(mod_path))
    if spec is None or spec.loader is None:
        raise ImportError(f"Could not load module spec for {mod_path}")
    mod = importlib.util.module_from_spec(spec)
    # Ensure the module is visible in sys.modules (dataclasses relies on it).
    import sys

    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)  # type: ignore[attr-defined]

    return mod.init_linkage(
        dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None,
        ba_xy=ba,
        slc_xy=slc,
        uhm_xy=uhm,
        lmm_xy=lmm,
        lhm_xy=lhm,
    )


def load_horns() -> Tuple[ServoHorn2D, ServoHorn2D, Path | None]:
    dxf_path = Path(__file__).with_name("Servo_Kinematics.dxf")
    if dxf_path.exists():
        upper, lower = horns_from_dxf(dxf_path)
        return upper, lower, dxf_path

    # Common filename in this workspace.
    dxf_path2 = Path(__file__).with_name("Leg_Kinematics.dxf")
    if dxf_path2.exists():
        upper, lower = horns_from_dxf(dxf_path2)
        return upper, lower, dxf_path2

    # Fallback if DXF is missing
    upper = ServoHorn2D(name="upper", center_xy=_v2(0.0, 0.0), length=40.64, start_angle_deg=0.0)
    lower = ServoHorn2D(name="lower", center_xy=_v2(60.0, -60.0), length=40.64, start_angle_deg=60.0)
    return upper, lower, None


def main() -> None:
    upper, lower, dxf_path = load_horns()

    # Slider settings (commanded offsets relative to start pose)
    cmd_min = -90.0
    cmd_max = +90.0

    # A nicer default look + a bigger window.
    plt.style.use("seaborn-v0_8-whitegrid")

    # Wider window to fit side panels.
    fig = plt.figure(figsize=(12.6, 7.2), constrained_layout=False)

    # Layout: big plot in the middle, mapping tools on the left, play/rec on the right.
    # Sliders + legacy buttons stay below the plot.
    gs = fig.add_gridspec(
        nrows=6,
        ncols=3,
        width_ratios=[3.4, 16.0, 3.4],
        height_ratios=[16, 0.9, 0.9, 0.9, 1.1, 0.1],
        hspace=0.35,
        wspace=0.25,
    )
    ax = fig.add_subplot(gs[0, 1])

    # Left panel (mapping tools)
    left_gs = gs[0, 0].subgridspec(
        nrows=10,
        ncols=1,
        height_ratios=[0.7, 2.3, 0.25, 1.0, 0.25, 1.55, 0.2, 0.9, 0.2, 0.65],
        hspace=0.35,
    )
    ax_left_title = fig.add_subplot(left_gs[0, 0])
    ax_left_title.axis("off")
    ax_left_title.text(0.0, 0.65, "Mapping tool", fontsize=10, weight="bold")

    ax_seg = fig.add_subplot(left_gs[1, 0])
    ax_seg.set_facecolor("0.97")
    ax_seg.set_title("Segment", fontsize=9, pad=6)

    ax_arc_height = fig.add_subplot(left_gs[3, 0])
    s_arc = Slider(ax_arc_height, "Arc amount (%)", 0.0, 100.0, valinit=0.0, valstep=1.0)

    ax_left_hint = fig.add_subplot(left_gs[5, 0])
    ax_left_hint.axis("off")
    ax_left_hint.text(
        0.0,
        0.95,
        "Draw Mapping ON:\n- Click points in order\n- Backspace: delete last\n- Space: invert arc",
        fontsize=8.5,
        va="top",
        linespacing=1.35,
    )
    arc_dir_text = ax_left_hint.text(0.0, 0.02, "Arc dir: +", fontsize=9, va="bottom", color="0.25")

    ax_map_io = fig.add_subplot(left_gs[7, 0])
    ax_map_io.axis("off")
    map_io_gs = left_gs[7, 0].subgridspec(nrows=1, ncols=2, wspace=0.25)
    ax_btn_save_map = fig.add_subplot(map_io_gs[0, 0])
    ax_btn_load_map = fig.add_subplot(map_io_gs[0, 1])

    # Right panel (draw/play/rec + status + legend)
    right_gs = gs[0, 2].subgridspec(
        nrows=17,
        ncols=1,
        height_ratios=[1.0, 0.14, 1.0, 0.14, 1.0, 0.14, 1.0, 0.14, 1.0, 1.05, 1.0, 0.22, 0.9, 0.35, 2.3, 0.35, 6.0],
        hspace=0.2,
    )
    ax_btn_map = fig.add_subplot(right_gs[0, 0])
    ax_btn_play = fig.add_subplot(right_gs[2, 0])
    ax_btn_rec = fig.add_subplot(right_gs[4, 0])
    ax_btn_leg = fig.add_subplot(right_gs[6, 0])
    ax_btn_sync = fig.add_subplot(right_gs[8, 0])
    diag_gs = right_gs[9, 0].subgridspec(nrows=2, ncols=1, height_ratios=[1.0, 1.0], hspace=0.35)
    ax_chk_diag = fig.add_subplot(diag_gs[0, 0])
    ax_chk_opp = fig.add_subplot(diag_gs[1, 0])
    ax_btn_lag = fig.add_subplot(right_gs[10, 0])
    ax_lag = fig.add_subplot(right_gs[12, 0])
    ax_status = fig.add_subplot(right_gs[14, 0])
    ax_legend = fig.add_subplot(right_gs[16, 0])
    ax_status.set_facecolor("0.97")
    ax_status.axis("off")
    ax_legend.axis("off")

    # Optional CAD overlay
    if dxf_path is not None:
        plot_dxf(ax, dxf_path, color="0.25", lw=2.0, alpha=0.22, label="CAD")

    artists = _make_artists(ax, upper, lower, dxf_path=dxf_path, status_ax=ax_status)
    _update_artists(artists, upper, lower)

    ax.set_title("Servo horn sliders (2D)", fontsize=14, pad=12)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.22)
    ax.set_xlabel("X", fontsize=11)
    ax.set_ylabel("Y", fontsize=11)

    # Give some padding around the drawing.
    ax.relim()
    ax.autoscale_view()
    ax.margins(x=0.12, y=0.12)

    # Legend is moved to the right-side panel (keeps plot unobstructed).

    # Sliders
    ax_upper = fig.add_subplot(gs[1, 1])
    ax_lower = fig.add_subplot(gs[2, 1])
    ax_flatness = fig.add_subplot(gs[3, 1])

    s_upper = Slider(ax_upper, "Upper command (deg)", cmd_min, cmd_max, valinit=upper.command_deg, valstep=0.5)
    s_lower = Slider(ax_lower, "Lower command (deg)", cmd_min, cmd_max, valinit=lower.command_deg, valstep=0.5)
    s_flat = Slider(ax_flatness, "Flatness (%)", 0.0, 100.0, valinit=85.0, valstep=1.0)

    # Bottom buttons row (legacy controls)
    btn_gs = gs[4, 1].subgridspec(nrows=1, ncols=7, wspace=0.25)
    ax_btn_reset = fig.add_subplot(btn_gs[0, 0])
    ax_btn_zero = fig.add_subplot(btn_gs[0, 1])
    ax_btn_home = fig.add_subplot(btn_gs[0, 2])
    ax_btn_foot = fig.add_subplot(btn_gs[0, 3])
    ax_btn_flat = fig.add_subplot(btn_gs[0, 4])
    ax_btn_port = fig.add_subplot(btn_gs[0, 5])
    ax_btn_live = fig.add_subplot(btn_gs[0, 6])

    btn_reset = Button(ax_btn_reset, "Reset", hovercolor="0.95")
    btn_zero = Button(ax_btn_zero, "Zero cmds", hovercolor="0.95")
    btn_home = Button(ax_btn_home, "Fit view", hovercolor="0.95")
    btn_foot = Button(ax_btn_foot, "Foot dependent: OFF", hovercolor="0.95")
    btn_flat = Button(ax_btn_flat, "Flat foot: OFF", hovercolor="0.95")
    btn_port = Button(ax_btn_port, "Port", hovercolor="0.95")
    btn_live = Button(ax_btn_live, "Preview: OFF", hovercolor="0.95")
    btn_map = Button(ax_btn_map, "Draw Mapping: OFF", hovercolor="0.95")
    btn_play = Button(ax_btn_play, "Play", hovercolor="0.95")
    btn_rec = Button(ax_btn_rec, "REC", hovercolor="#ff6b6b")
    btn_leg = Button(ax_btn_leg, "Record leg: FR", hovercolor="0.95")
    btn_sync = Button(ax_btn_sync, "Feet sync: OFF", hovercolor="0.95")
    btn_lag = Button(ax_btn_lag, "Leg lag: OFF", hovercolor="0.95")
    s_lag = Slider(ax_lag, "Lag", 0.0, 20.0, valinit=4.0, valstep=1.0)
    btn_rec.color = "#d90429"  # red idle
    btn_rec.hovercolor = "#ff6b6b"
    ax_btn_rec.set_facecolor("#d90429")

    def _on_reset(event) -> None:  # noqa: ARG001 (matplotlib callback signature)
        s_upper.reset()
        s_lower.reset()

    def _on_zero(event) -> None:  # noqa: ARG001
        s_upper.set_val(0.0)
        s_lower.set_val(0.0)

    def _on_home(event) -> None:  # noqa: ARG001
        ax.relim()
        ax.autoscale_view()
        ax.margins(x=0.12, y=0.12)
        fig.canvas.draw_idle()

    btn_reset.on_clicked(_on_reset)
    btn_zero.on_clicked(_on_zero)
    btn_home.on_clicked(_on_home)

    foot_dep = {"on": False, "dragging": False}
    flat_foot = {"on": False}
    flat_cfg = {"pct": float(s_flat.val)}
    mapping = {
        "on": False,
        "vertices": [],  # list[Vec2]
        "segments": [],  # list[dict]
        "spacing": 3.0,
        "sampled": None,  # Optional[list[Vec2]]
        "playing": False,
        "seg_mode": "line",  # "line" | "arc"
        "arc_sign": 1.0,
    }

    # Path artists (created once; updated on edits)
    (mapping_line,) = ax.plot([], [], "-", lw=2.2, color="#6f42c1", alpha=0.9, zorder=2, label="mapping")
    mapping_pts = ax.scatter([], [], s=35, marker="o", zorder=3, color="#6f42c1", edgecolor="k", linewidths=0.5)
    mapping_labels: list[Text] = []
    mapping_time_labels: list[Text] = []
    (mapping_preview_line,) = ax.plot([], [], "--", lw=2.0, color="#6f42c1", alpha=0.28, zorder=2, label="_mapping_preview")
    opp_vertex_scatter = ax.scatter([], [], s=120, marker="o", zorder=3.2, facecolor="none", edgecolor="#e63946", linewidths=2.0, label="_opp_start_vertex")

    TRAJ_DIR = Path(__file__).parent / "Trajectory Mappings"
    try:
        TRAJ_DIR.mkdir(parents=True, exist_ok=True)
    except Exception:  # noqa: BLE001
        pass

    btn_save_map = Button(ax_btn_save_map, "Save", hovercolor="0.95")
    btn_load_map = Button(ax_btn_load_map, "Load", hovercolor="0.95")

    # Speed mode: click a mapping segment to select it, then type seconds in the box.
    speed_mode = {"on": False}
    speed_sel = {"idx": None}
    speed_panel = left_gs[9, 0].subgridspec(nrows=2, ncols=1, height_ratios=[1.0, 1.1], hspace=0.25)
    ax_speed_chk = fig.add_subplot(speed_panel[0, 0])
    ax_speed_box = fig.add_subplot(speed_panel[1, 0])

    ax_speed_chk.set_facecolor("0.97")
    ax_speed_chk.set_xticks([])
    ax_speed_chk.set_yticks([])
    for sp in ax_speed_chk.spines.values():
        sp.set_visible(False)
    chk_speed = CheckButtons(ax_speed_chk, ["Speed"], [False])
    for lbl in chk_speed.labels:
        lbl.set_fontsize(9)

    # Segment time entry box
    ax_speed_box.set_facecolor("0.97")
    for sp in ax_speed_box.spines.values():
        sp.set_visible(False)
    ax_speed_box.set_xticks([])
    ax_speed_box.set_yticks([])
    tb_speed = TextBox(ax_speed_box, "sec", initial="")

    # Highlight the currently selected segment (Speed mode).
    (speed_pick_line,) = ax.plot([], [], "-", lw=4.0, color="#e63946", alpha=0.70, zorder=2.4, label="_speed_pick")

    def _set_speed_checked(on: bool) -> None:
        on = bool(on)
        try:
            cur = bool(list(chk_speed.get_status())[0])
        except Exception:
            cur = False
        if cur != on:
            chk_speed.set_active(0)

    def _on_speed_clicked(_: str) -> None:
        try:
            speed_mode["on"] = bool(list(chk_speed.get_status())[0])
        except Exception:
            speed_mode["on"] = False
            _set_speed_checked(False)
        if not speed_mode["on"]:
            speed_sel["idx"] = None
            try:
                tb_speed.set_val("")
            except Exception:
                pass
            speed_pick_line.set_data([], [])
        _rebuild_mapping_artists()
        fig.canvas.draw_idle()

    chk_speed.on_clicked(_on_speed_clicked)

    def _set_selected_segment(idx: int | None) -> None:
        if idx is None:
            speed_sel["idx"] = None
            speed_pick_line.set_data([], [])
            try:
                tb_speed.set_val("")
            except Exception:
                pass
            fig.canvas.draw_idle()
            return
        segs: list[dict] = mapping["segments"]
        if not (0 <= int(idx) < len(segs)):
            return
        speed_sel["idx"] = int(idx)
        pts = _segment_points(segs[int(idx)])
        if pts.shape[0] >= 2:
            speed_pick_line.set_data(pts[:, 0], pts[:, 1])
        else:
            speed_pick_line.set_data([], [])
        cur = segs[int(idx)].get("duration_s", 1.0)
        try:
            cur = float(cur)
        except Exception:
            cur = 1.0
        cur = float(np.clip(cur, 1e-3, 1e6))
        try:
            tb_speed.set_val(f"{cur:.2f}")
        except Exception:
            pass
        fig.canvas.draw_idle()

    def _on_speed_submit(text: str) -> None:
        idx = speed_sel.get("idx", None)
        if idx is None:
            return
        segs: list[dict] = mapping["segments"]
        if not (0 <= int(idx) < len(segs)):
            return
        try:
            dur = float(str(text).strip())
        except Exception:
            _set_selected_segment(int(idx))
            return
        dur = float(np.clip(dur, 1e-3, 1e6))
        segs[int(idx)]["duration_s"] = dur
        _rebuild_mapping_artists()
        _set_selected_segment(int(idx))

    tb_speed.on_submit(_on_speed_submit)

    def _mapping_to_dict() -> dict:
        verts: list[Vec2] = mapping["vertices"]
        segs: list[dict] = mapping["segments"]
        return {
            "version": 2,
            "vertices": [[float(p[0]), float(p[1])] for p in verts],
            "segments": [
                {
                    "kind": str(s.get("kind", "line")),
                    "p0": [float(np.asarray(s["p0"])[0]), float(np.asarray(s["p0"])[1])],
                    "p1": [float(np.asarray(s["p1"])[0]), float(np.asarray(s["p1"])[1])],
                    "duration_s": float(s.get("duration_s", 1.0) or 1.0),
                    **({"signed_amt": float(s["signed_amt"])} if "signed_amt" in s else {}),
                    **({"height": float(s["height"])} if "height" in s else {}),
                }
                for s in segs
            ],
        }

    def _load_mapping_from_dict(d: dict) -> None:
        verts_in = d.get("vertices", [])
        segs_in = d.get("segments", [])
        verts: list[Vec2] = []
        for p in verts_in:
            if not isinstance(p, (list, tuple)) or len(p) != 2:
                continue
            verts.append(np.array([float(p[0]), float(p[1])], dtype=np.float64))
        segs: list[dict] = []
        for s in segs_in:
            if not isinstance(s, dict):
                continue
            kind = str(s.get("kind", "line"))
            p0 = s.get("p0", None)
            p1 = s.get("p1", None)
            if not (isinstance(p0, (list, tuple)) and len(p0) == 2 and isinstance(p1, (list, tuple)) and len(p1) == 2):
                continue
            seg: dict = {
                "kind": kind,
                "p0": np.array([float(p0[0]), float(p0[1])], dtype=np.float64),
                "p1": np.array([float(p1[0]), float(p1[1])], dtype=np.float64),
            }
            if "signed_amt" in s:
                seg["signed_amt"] = float(s["signed_amt"])
            if "height" in s:
                seg["height"] = float(s["height"])
            if "duration_s" in s:
                try:
                    seg["duration_s"] = float(s["duration_s"])
                except Exception:
                    seg["duration_s"] = 1.0
            else:
                # Back-compat: old mappings didn't store per-segment timing.
                seg["duration_s"] = 1.0
            segs.append(seg)

        mapping["vertices"] = verts
        mapping["segments"] = segs
        mapping_preview_line.set_data([], [])
        _resample_mapping()
        _rebuild_mapping_artists()

    def _ensure_tk() -> _tk.Tk | None:
        if _tk is None:
            return None
        root = _tk.Tk()
        root.withdraw()
        root.attributes("-topmost", True)
        return root

    def _on_save_map(event) -> None:  # noqa: ARG001
        if len(mapping["vertices"]) < 2:
            return
        root = _ensure_tk()
        if root is None or _simpledialog is None:
            artists.angles_text.set_text(artists.angles_text.get_text() + "\nSave failed: tkinter unavailable")
            fig.canvas.draw_idle()
            return
        name = _simpledialog.askstring("Save mapping", "Name this trajectory:", parent=root)
        root.destroy()
        if name is None:
            return
        name = "".join(c for c in name.strip() if c not in '<>:"/\\|?*')
        if not name:
            return
        if not name.lower().endswith(".json"):
            name += ".json"
        out_path = TRAJ_DIR / name
        try:
            out_path.write_text(json.dumps(_mapping_to_dict(), indent=2), encoding="utf-8")
            artists.angles_text.set_text(artists.angles_text.get_text() + f"\nSaved mapping → {out_path.name}")
            fig.canvas.draw_idle()
        except Exception:  # noqa: BLE001
            artists.angles_text.set_text(artists.angles_text.get_text() + "\nSave failed")
            fig.canvas.draw_idle()

    def _on_load_map(event) -> None:  # noqa: ARG001
        root = _ensure_tk()
        if root is None or _filedialog is None:
            artists.angles_text.set_text(artists.angles_text.get_text() + "\nLoad failed: tkinter unavailable")
            fig.canvas.draw_idle()
            return
        fp = _filedialog.askopenfilename(
            parent=root,
            initialdir=str(TRAJ_DIR),
            title="Load trajectory mapping",
            filetypes=[("Trajectory mapping", "*.json"), ("All files", "*.*")],
        )
        root.destroy()
        if not fp:
            return
        try:
            d = json.loads(Path(fp).read_text(encoding="utf-8"))
            if not isinstance(d, dict):
                raise ValueError("not a dict")
            _load_mapping_from_dict(d)
            artists.angles_text.set_text(artists.angles_text.get_text() + f"\nLoaded mapping → {Path(fp).name}")
            fig.canvas.draw_idle()
        except Exception:  # noqa: BLE001
            artists.angles_text.set_text(artists.angles_text.get_text() + "\nLoad failed")
            fig.canvas.draw_idle()

    btn_save_map.on_clicked(_on_save_map)
    btn_load_map.on_clicked(_on_load_map)

    # Segment chooser (left panel)
    seg_radio = RadioButtons(ax_seg, ("Line", "Arc"), active=0)

    def _on_seg_change(label: str) -> None:
        mapping["seg_mode"] = "arc" if str(label).strip().lower().startswith("arc") else "line"
        _set_slider_enabled(s_arc, mapping["seg_mode"] == "arc")
        fig.canvas.draw_idle()

    seg_radio.on_clicked(_on_seg_change)
    _set_slider_enabled(s_arc, False)

    def _build_side_legend() -> None:
        ax_legend.cla()
        ax_legend.axis("off")
        handles, labels = ax.get_legend_handles_labels()
        if len(handles) == 0:
            return
        # De-duplicate while preserving order.
        seen: set[str] = set()
        uniq_h: list[any] = []
        uniq_l: list[str] = []
        for h, lab in zip(handles, labels):
            if lab in seen:
                continue
            seen.add(lab)
            uniq_h.append(h)
            uniq_l.append(str(lab))
        ax_legend.legend(uniq_h, uniq_l, loc="upper left", frameon=True, fontsize=8, borderaxespad=0.0)

    _build_side_legend()

    def _set_foot_button_state(on: bool) -> None:
        if on:
            ax_btn_foot.set_facecolor("#6c757d")  # muted gray
            btn_foot.label.set_text("Foot dependent: ON")
        else:
            ax_btn_foot.set_facecolor("0.94")
            btn_foot.label.set_text("Foot dependent: OFF")
        fig.canvas.draw_idle()

    def _on_foot(event) -> None:  # noqa: ARG001
        foot_dep["on"] = not bool(foot_dep["on"])
        _set_slider_enabled(s_upper, not foot_dep["on"])
        _set_slider_enabled(s_lower, not foot_dep["on"])
        _set_foot_button_state(bool(foot_dep["on"]))

    btn_foot.on_clicked(_on_foot)
    _set_foot_button_state(False)

    def _set_map_button_state(on: bool) -> None:
        if on:
            ax_btn_map.set_facecolor("#6c757d")
            btn_map.label.set_text("Draw Mapping: ON")
        else:
            ax_btn_map.set_facecolor("0.94")
            btn_map.label.set_text("Draw Mapping: OFF")
        fig.canvas.draw_idle()

    def _set_flat_button_state(on: bool) -> None:
        if on:
            ax_btn_flat.set_facecolor("#6c757d")
            btn_flat.label.set_text("Flat foot: ON")
        else:
            ax_btn_flat.set_facecolor("0.94")
            btn_flat.label.set_text("Flat foot: OFF")
        fig.canvas.draw_idle()

    def _on_flat(event) -> None:  # noqa: ARG001
        flat_foot["on"] = not bool(flat_foot["on"])
        _set_flat_button_state(bool(flat_foot["on"]))
        if flat_foot["on"]:
            sol = _solve_nearest_flat_pose(
                upper=upper,
                lower=lower,
                slc_ba=artists.slc_ba,
                ulc_llc=artists.ulc_llc,
                flp_link=artists.flp,
                foot=artists.foot_points,
                ulc_llc_len=float(artists.ulc_llc_len),
                cmd_min=float(cmd_min),
                cmd_max=float(cmd_max),
                u_des=float(upper.command_deg),
                l_des=float(lower.command_deg),
                flat_tol_y=_flat_tol_from_percent(float(flat_cfg["pct"])),
            )
            if sol is not None:
                u_cmd, l_cmd = sol
                guard["in_callback"] = True
                try:
                    s_upper.set_val(float(u_cmd))
                    s_lower.set_val(float(l_cmd))
                finally:
                    guard["in_callback"] = False
                upper.set_command_deg(float(u_cmd))
                lower.set_command_deg(float(l_cmd))
        _update_artists(artists, upper, lower)
        fig.canvas.draw_idle()

    btn_flat.on_clicked(_on_flat)
    _set_flat_button_state(False)

    def _rebuild_mapping_artists() -> None:
        # Labels are only updated on edits (not per-frame), so it's cheap.
        nonlocal mapping_labels, mapping_time_labels
        for t in mapping_labels:
            try:
                t.remove()
            except Exception:
                pass
        mapping_labels = []
        for t in mapping_time_labels:
            try:
                t.remove()
            except Exception:
                pass
        mapping_time_labels = []

        verts: list[Vec2] = mapping["vertices"]
        if len(verts) == 0:
            mapping_pts.set_offsets(np.zeros((0, 2), dtype=np.float64))
            mapping_line.set_data([], [])
            fig.canvas.draw_idle()
            return

        arr = np.array([[float(p[0]), float(p[1])] for p in verts], dtype=np.float64)
        mapping_pts.set_offsets(arr)
        for i, p in enumerate(verts):
            mapping_labels.append(ax.text(float(p[0]) + 2.0, float(p[1]) + 2.0, str(i + 1), color="#4b2aad", fontsize=9))

        # Optional per-segment time labels (shown in Speed mode).
        if speed_mode["on"]:
            segs: list[dict] = mapping["segments"]
            for seg in segs:
                p0 = np.asarray(seg.get("p0", [0.0, 0.0]), dtype=np.float64)
                p1 = np.asarray(seg.get("p1", [0.0, 0.0]), dtype=np.float64)
                pm = 0.5 * (p0 + p1)
                try:
                    dur = float(seg.get("duration_s", 1.0) or 1.0)
                except Exception:
                    dur = 1.0
                dur = float(np.clip(dur, 1e-3, 1e6))
                mapping_time_labels.append(
                    ax.text(
                        float(pm[0]),
                        float(pm[1]),
                        f"{dur:.2f}s",
                        color="#2b2d42",
                        fontsize=8,
                        ha="center",
                        va="center",
                        bbox=dict(boxstyle="round,pad=0.18", facecolor="white", alpha=0.75, edgecolor="0.7"),
                    )
                )

        pts = mapping.get("sampled", None)
        if pts is None or len(pts) == 0:
            mapping_line.set_data([], [])
        else:
            xs = [float(p[0]) for p in pts]
            ys = [float(p[1]) for p in pts]
            mapping_line.set_data(xs, ys)
        fig.canvas.draw_idle()

    def _resample_mapping() -> None:
        verts: list[Vec2] = mapping["vertices"]
        segs: list[dict] = mapping["segments"]
        if len(verts) < 2 or len(segs) == 0:
            mapping["sampled"] = None
            return

        spacing = float(mapping["spacing"])
        dense: list[Vec2] = []
        for i, seg in enumerate(segs):
            kind = str(seg.get("kind", "line"))
            p0 = np.asarray(seg["p0"], dtype=np.float64)
            p1 = np.asarray(seg["p1"], dtype=np.float64)
            if kind == "arc":
                if "signed_amt" in seg:
                    h = _arc_height_from_signed_amount(p0=p0, p1=p1, signed_amount=float(seg.get("signed_amt", 0.0)))
                else:
                    # Back-compat with older sessions
                    h = float(seg.get("height", 0.0))
                pts = _sample_arc(p0, p1, height=h, spacing=spacing)
            else:
                pts = _sample_line(p0, p1, spacing)
            if i > 0 and len(pts) > 0:
                pts = pts[1:]  # drop duplicate join point
            dense.extend(pts)
        mapping["sampled"] = dense

    def _segment_points(seg: dict) -> npt.NDArray[np.float64]:
        spacing = float(mapping["spacing"])
        kind = str(seg.get("kind", "line"))
        p0 = np.asarray(seg.get("p0", [0.0, 0.0]), dtype=np.float64)
        p1 = np.asarray(seg.get("p1", [0.0, 0.0]), dtype=np.float64)
        if kind == "arc":
            if "signed_amt" in seg:
                h = _arc_height_from_signed_amount(p0=p0, p1=p1, signed_amount=float(seg.get("signed_amt", 0.0)))
            else:
                h = float(seg.get("height", 0.0))
            pts = _sample_arc(p0, p1, height=h, spacing=spacing)
        else:
            pts = _sample_line(p0, p1, spacing)
        arr = np.asarray(pts, dtype=np.float64)
        if arr.ndim != 2 or arr.shape[1] != 2:
            return np.zeros((0, 2), dtype=np.float64)
        return arr

    def _polyline_s(pts: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        if pts.shape[0] < 2:
            return np.array([0.0], dtype=np.float64)
        d = np.sqrt(np.sum((pts[1:] - pts[:-1]) ** 2, axis=1))
        return np.concatenate(([0.0], np.cumsum(d)))

    def _point_at_distance(pts: npt.NDArray[np.float64], s: npt.NDArray[np.float64], dist: float) -> Vec2:
        if pts.shape[0] == 0:
            return np.array([0.0, 0.0], dtype=np.float64)
        if pts.shape[0] == 1 or s.shape[0] <= 1:
            return np.asarray(pts[0], dtype=np.float64).copy()
        dist = float(np.clip(float(dist), 0.0, float(s[-1])))
        j = int(np.searchsorted(s, dist, side="right") - 1)
        j = int(np.clip(j, 0, int(pts.shape[0]) - 2))
        s0 = float(s[j])
        s1 = float(s[j + 1])
        if abs(s1 - s0) <= 1e-12:
            return np.asarray(pts[j], dtype=np.float64).copy()
        t = (dist - s0) / (s1 - s0)
        return (1.0 - t) * np.asarray(pts[j], dtype=np.float64) + t * np.asarray(pts[j + 1], dtype=np.float64)

    def _min_dist2_point_to_segment_px(p: npt.NDArray[np.float64], a: npt.NDArray[np.float64], b: npt.NDArray[np.float64]) -> float:
        ab = b - a
        denom = float(np.dot(ab, ab))
        if denom <= 1e-12:
            d = p - a
            return float(np.dot(d, d))
        t = float(np.dot(p - a, ab) / denom)
        t = float(np.clip(t, 0.0, 1.0))
        proj = a + t * ab
        d = p - proj
        return float(np.dot(d, d))

    def _pick_segment_index_from_click(event, tol_px: float = 12.0) -> int | None:
        if event.inaxes != ax:
            return None
        if getattr(event, "x", None) is None or getattr(event, "y", None) is None:
            return None
        segs: list[dict] = mapping["segments"]
        if len(segs) == 0:
            return None
        p = np.array([float(event.x), float(event.y)], dtype=np.float64)
        best_i: int | None = None
        best_d2 = float(tol_px) * float(tol_px)
        for i, seg in enumerate(segs):
            pts = _segment_points(seg)
            if pts.shape[0] < 2:
                continue
            pts_px = np.asarray(ax.transData.transform(pts), dtype=np.float64)
            d2 = float("inf")
            for k in range(pts_px.shape[0] - 1):
                d2 = min(d2, _min_dist2_point_to_segment_px(p, pts_px[k], pts_px[k + 1]))
                if d2 <= best_d2:
                    break
            if d2 <= best_d2:
                best_d2 = d2
                best_i = int(i)
        return best_i

    def _pick_vertex_index_from_click(event, tol_px: float = 12.0) -> int | None:
        if event.inaxes != ax:
            return None
        if getattr(event, "x", None) is None or getattr(event, "y", None) is None:
            return None
        verts: list[Vec2] = mapping["vertices"]
        if len(verts) == 0:
            return None
        p = np.array([float(event.x), float(event.y)], dtype=np.float64)
        best_i: int | None = None
        best_d2 = float(tol_px) * float(tol_px)
        for i, v in enumerate(verts):
            v = np.asarray(v, dtype=np.float64)
            vp = np.asarray(ax.transData.transform(v), dtype=np.float64)
            d2 = float(np.sum((vp - p) ** 2))
            if d2 <= best_d2:
                best_d2 = d2
                best_i = int(i)
        return best_i

    def _set_play_button_state(on: bool) -> None:
        if on:
            ax_btn_play.set_facecolor("#6c757d")
            btn_play.label.set_text("Stop")
        else:
            ax_btn_play.set_facecolor("0.94")
            btn_play.label.set_text("Play")
        fig.canvas.draw_idle()

    def _on_map(event) -> None:  # noqa: ARG001
        mapping["on"] = not bool(mapping["on"])
        if mapping["on"]:
            # Mapping uses clicks in the plot; disable foot-dependent click-to-move to avoid conflicts.
            foot_dep["on"] = False
            foot_dep["dragging"] = False
            _set_slider_enabled(s_upper, True)
            _set_slider_enabled(s_lower, True)
            _set_foot_button_state(False)
        _set_map_button_state(bool(mapping["on"]))

        # Light UX hint in the corner.
        base = artists.angles_text.get_text().split("\nREC →")[0]
        if mapping["on"]:
            artists.angles_text.set_text(base + "\nDraw Mapping: click points in order (Arc height ≠ 0 makes an arc)")
        else:
            artists.angles_text.set_text(base)
        fig.canvas.draw_idle()

    btn_map.on_clicked(_on_map)
    _set_map_button_state(False)

    def _on_flatness(_: float) -> None:
        flat_cfg["pct"] = float(s_flat.val)
        if not flat_foot["on"]:
            _send_live_preview(force=True)
            fig.canvas.draw_idle()
            return
        sol = _solve_nearest_flat_pose(
            upper=upper,
            lower=lower,
            slc_ba=artists.slc_ba,
            ulc_llc=artists.ulc_llc,
            flp_link=artists.flp,
            foot=artists.foot_points,
            ulc_llc_len=float(artists.ulc_llc_len),
            cmd_min=float(cmd_min),
            cmd_max=float(cmd_max),
            u_des=float(upper.command_deg),
            l_des=float(lower.command_deg),
            flat_tol_y=_flat_tol_from_percent(float(flat_cfg["pct"])),
        )
        if sol is not None:
            u_cmd, l_cmd = sol
            guard["in_callback"] = True
            try:
                s_upper.set_val(float(u_cmd))
                s_lower.set_val(float(l_cmd))
            finally:
                guard["in_callback"] = False
            upper.set_command_deg(float(u_cmd))
            lower.set_command_deg(float(l_cmd))
        _update_artists(artists, upper, lower)
        _send_live_preview(force=True)
        fig.canvas.draw_idle()

    s_flat.on_changed(_on_flatness)

    def _on_arc_change(_: float) -> None:
        # Keep this lightweight; arc height is only consumed when adding the next vertex.
        fig.canvas.draw_idle()

    s_arc.on_changed(_on_arc_change)

    # Recorder: maps slider commanded offsets onto your robot's standing servo degrees.
    # We treat 0 command as STANDING_POSITION (upper=35 at index 2, lower=155 at index 3),
    # then add offsets.
    out_dir = Path(__file__).parent
    recorder = Recorder(out_dir=out_dir)
    live_client = LivePreviewClient()
    live_preview = {"enabled": False, "last_frame": None, "port_hint": None}

    def _refresh_port_button_label() -> None:
        label = "Port"
        if live_client.connected and live_client.port_name:
            label = f"Port: {live_client.port_name}"
        btn_port.label.set_text(label)
        fig.canvas.draw_idle()

    def _set_live_button_state(on: bool) -> None:
        live_preview["enabled"] = bool(on)
        if live_preview["enabled"]:
            ax_btn_live.set_facecolor("#6c757d")
            btn_live.label.set_text("Preview: ON")
        else:
            ax_btn_live.set_facecolor("0.94")
            btn_live.label.set_text("Preview: OFF")
        fig.canvas.draw_idle()

    def _disconnect_live_preview() -> None:
        live_client.close()
        live_preview["last_frame"] = None
        _set_live_button_state(False)
        _refresh_port_button_label()

    def _send_live_preview(*, force: bool = False) -> None:
        if not live_preview["enabled"] or not live_client.connected:
            return
        positions = _record_positions()
        if not force and live_preview.get("last_frame") == positions:
            return
        ok = live_client.send_frame(positions)
        if ok:
            live_preview["last_frame"] = list(positions)
            return
        _disconnect_live_preview()

    def _on_port(event) -> None:  # noqa: ARG001
        if live_client.connected:
            _disconnect_live_preview()
            return
        if _simpledialog is None:
            return
        ports = live_client.list_ports()
        prompt = "Enter the robot serial port (for example COM3)."
        if ports:
            prompt += "\nAvailable ports: " + ", ".join(ports)
        default_port = str(live_preview.get("port_hint") or (ports[0] if ports else "COM3"))
        port = _simpledialog.askstring("Live Preview Port", prompt, initialvalue=default_port)
        if not port:
            return
        live_preview["port_hint"] = str(port).strip()
        if live_client.connect(str(port).strip()):
            _refresh_port_button_label()
            if live_preview["enabled"]:
                _send_live_preview(force=True)
            return
        _disconnect_live_preview()

    def _on_live(event) -> None:  # noqa: ARG001
        if not live_client.connected:
            return
        enable = not bool(live_preview["enabled"])
        _set_live_button_state(enable)
        live_preview["last_frame"] = None
        if enable:
            _send_live_preview(force=True)

    btn_port.on_clicked(_on_port)
    btn_live.on_clicked(_on_live)
    _refresh_port_button_label()
    _set_live_button_state(False)

    record_leg = {"name": "FR"}  # FL | FR | BL | BR
    feet_sync = {"on": False}
    diag_sync = {"on": False, "enabled": False}
    opp_diag = {"on": False, "enabled": False, "vertex_idx": None, "offset_s": 0.0, "u_last": 0.0, "l_last": 0.0}
    leg_lag = {"on": False, "samples": int(round(float(s_lag.val))), "hist_u": deque(maxlen=600), "hist_l": deque(maxlen=600)}

    def _set_leg_button_state(enabled: bool) -> None:
        if enabled:
            ax_btn_leg.set_facecolor("0.94")
            btn_leg.label.set_color("black")
        else:
            ax_btn_leg.set_facecolor((0.92, 0.92, 0.92, 1))
            btn_leg.label.set_color("0.4")
        fig.canvas.draw_idle()

    def _refresh_leg_button_label() -> None:
        btn_leg.label.set_text(f"Record leg: {record_leg['name']}")
        fig.canvas.draw_idle()

    def _on_leg_select(event) -> None:  # noqa: ARG001
        # Only selectable when Feet sync is OFF (otherwise we record all legs),
        # except when Diagonal sync is enabled (we need a "primary" leg).
        if feet_sync["on"] and not diag_sync["on"]:
            return
        order = ["FL", "FR", "BL", "BR"]
        cur = str(record_leg.get("name", "FR")).upper()
        try:
            i = order.index(cur)
        except ValueError:
            i = 1
        record_leg["name"] = order[(i + 1) % len(order)]
        _refresh_leg_button_label()
        _send_live_preview(force=True)

    btn_leg.on_clicked(_on_leg_select)
    _refresh_leg_button_label()
    _set_leg_button_state(True)

    # Diagonal selectors (only meaningful when Feet sync is ON).
    for _ax in (ax_chk_diag, ax_chk_opp):
        _ax.set_facecolor((0.92, 0.92, 0.92, 1))
        _ax.set_xticks([])
        _ax.set_yticks([])
        for sp in _ax.spines.values():
            sp.set_visible(False)

    chk_diag = CheckButtons(ax_chk_diag, ["Diagonal"], [False])
    chk_opp = CheckButtons(ax_chk_opp, ["Opp start"], [False])
    for lbl in chk_diag.labels + chk_opp.labels:
        lbl.set_fontsize(8)

    def _set_diag_checked(on: bool) -> None:
        on = bool(on)
        try:
            cur = bool(list(chk_diag.get_status())[0])
        except Exception:
            cur = False
        if cur != on:
            chk_diag.set_active(0)

    def _set_opp_checked(on: bool) -> None:
        on = bool(on)
        try:
            cur = bool(list(chk_opp.get_status())[0])
        except Exception:
            cur = False
        if cur != on:
            chk_opp.set_active(0)

    def _set_diag_enabled(enabled: bool) -> None:
        diag_sync["enabled"] = bool(enabled)
        ax_chk_diag.set_facecolor("0.94" if enabled else (0.92, 0.92, 0.92, 1))
        color = "black" if enabled else "0.4"
        try:
            chk_diag.labels[0].set_color(color)
            for ln in chk_diag.lines[0]:
                ln.set_color(color)
        except Exception:
            pass
        fig.canvas.draw_idle()

    def _set_opp_enabled(enabled: bool) -> None:
        opp_diag["enabled"] = bool(enabled)
        ax_chk_opp.set_facecolor("0.94" if enabled else (0.92, 0.92, 0.92, 1))
        color = "black" if enabled else "0.4"
        try:
            chk_opp.labels[0].set_color(color)
            for ln in chk_opp.lines[0]:
                ln.set_color(color)
        except Exception:
            pass
        fig.canvas.draw_idle()

    def _on_diag_clicked(_: str) -> None:
        if not diag_sync["enabled"]:
            _set_diag_checked(bool(diag_sync["on"]))
            return
        try:
            diag_sync["on"] = bool(list(chk_diag.get_status())[0])
        except Exception:
            diag_sync["on"] = False
            _set_diag_checked(False)

        # Opp-start only makes sense when diagonal mode is active.
        if not diag_sync["on"]:
            opp_diag["on"] = False
            opp_diag["vertex_idx"] = None
            opp_diag["offset_s"] = 0.0
            _set_opp_checked(False)
            _set_opp_enabled(False)
        else:
            _set_opp_enabled(bool(feet_sync["on"]))

        # Leg selection is needed to choose which diagonal pair to record.
        _set_leg_button_state((not bool(feet_sync["on"])) or bool(diag_sync["on"]))

        # Leg lag is designed for 4-leg sequencing; disable it in diagonal-only mode.
        _set_leg_lag_enabled(bool(feet_sync["on"]) and (not bool(diag_sync["on"])))
        _send_live_preview(force=True)
        fig.canvas.draw_idle()

    def _on_opp_clicked(_: str) -> None:
        if not opp_diag["enabled"]:
            _set_opp_checked(bool(opp_diag["on"]))
            return
        try:
            opp_diag["on"] = bool(list(chk_opp.get_status())[0])
        except Exception:
            opp_diag["on"] = False
            _set_opp_checked(False)
        if not opp_diag["on"]:
            opp_diag["vertex_idx"] = None
            opp_diag["offset_s"] = 0.0
        _send_live_preview(force=True)
        fig.canvas.draw_idle()

    chk_diag.on_clicked(_on_diag_clicked)
    chk_opp.on_clicked(_on_opp_clicked)
    _set_diag_checked(False)
    _set_diag_enabled(False)
    _set_opp_checked(False)
    _set_opp_enabled(False)

    def _set_sync_button_state(on: bool) -> None:
        if on:
            ax_btn_sync.set_facecolor("#6c757d")
            btn_sync.label.set_text("Feet sync: ON")
        else:
            ax_btn_sync.set_facecolor("0.94")
            btn_sync.label.set_text("Feet sync: OFF")
        fig.canvas.draw_idle()

    def _set_leg_lag_button_state(on: bool) -> None:
        if on:
            ax_btn_lag.set_facecolor("#6c757d")
            btn_lag.label.set_text("Leg lag: ON")
        else:
            ax_btn_lag.set_facecolor("0.94")
            btn_lag.label.set_text("Leg lag: OFF")
        fig.canvas.draw_idle()

    def _set_leg_lag_enabled(enabled: bool) -> None:
        # Only meaningful when feet sync is on.
        _set_slider_enabled(s_lag, enabled)
        if not enabled:
            leg_lag["on"] = False
            _set_leg_lag_button_state(False)
            leg_lag["hist_u"].clear()
            leg_lag["hist_l"].clear()
        ax_btn_lag.set_facecolor("0.94" if enabled else (0.92, 0.92, 0.92, 1))
        btn_lag.label.set_color("black" if enabled else "0.4")
        fig.canvas.draw_idle()

    def _on_lag_slider(_: float) -> None:
        leg_lag["samples"] = int(round(float(s_lag.val)))
        fig.canvas.draw_idle()

    s_lag.on_changed(_on_lag_slider)

    _SYNC_SIGNS = sync_signs_relative_to_fr()

    def _lagged_du_dl_for_leg(leg: str, du_now: float, dl_now: float) -> tuple[float, float]:
        """
        Leg lag order (trot-like): FR -> BL -> FL -> BR
        Each "step" is `leg_lag["samples"]` recorded samples.
        """
        if not (feet_sync["on"] and leg_lag["on"]):
            return du_now, dl_now

        leg = leg.upper()
        order = {"FR": 0, "BL": 1, "FL": 2, "BR": 3}
        k = order.get(leg, 0)
        d = int(leg_lag["samples"]) * int(k)
        if d <= 0:
            return du_now, dl_now

        hu: deque = leg_lag["hist_u"]
        hl: deque = leg_lag["hist_l"]
        if len(hu) == 0 or len(hl) == 0:
            return 0.0, 0.0
        idx = max(0, len(hu) - 1 - d)
        try:
            return float(list(hu)[idx]), float(list(hl)[idx])
        except Exception:
            return 0.0, 0.0

    def _record_positions() -> list[int]:
        """
        Returns a full 8-channel frame for recording.
        When Feet sync is OFF, only indices 2/3 vary from STANDING_POSITION.
        When ON, all legs get the same delta with sign flips from PITCH_SIGN/ROLL_SIGN.
        """
        base = list(STANDING_POSITION)
        du = float(upper.command_deg)
        dl = float(lower.command_deg)
        if not feet_sync["on"]:
            return build_basic_frame(
                du,
                dl,
                feet_sync=False,
                leg=str(record_leg.get("name", "FR")).upper(),
                sync_signs=_SYNC_SIGNS,
            )

        if diag_sync["on"]:
            # Record the selected diagonal pair, and optionally the opposite diagonal pair
            # starting at a chosen mapping vertex (phase offset).
            #
            # Diagonals:
            # - FL <-> BR
            # - FR <-> BL
            leg = str(record_leg.get("name", "FR")).upper()
            diag_of = {"FL": "BR", "BR": "FL", "FR": "BL", "BL": "FR"}
            mate = str(diag_of.get(leg, "BL"))
            leg_to_idx = {"FL": (0, 1), "FR": (2, 3), "BL": (4, 5), "BR": (6, 7)}

            # Primary diagonal uses current commanded offsets.
            for nm in (leg, mate):
                ui, li = leg_to_idx.get(nm, (2, 3))
                base[ui] = int(np.clip(int(round(float(STANDING_POSITION[ui]) + float(_SYNC_SIGNS[ui]) * du)), 0, 180))
                base[li] = int(np.clip(int(round(float(STANDING_POSITION[li]) + float(_SYNC_SIGNS[li]) * dl)), 0, 180))

            if not (opp_diag["on"] and (opp_diag.get("vertex_idx", None) is not None)):
                return base

            # Need active playback cache to phase-shift the opposite diagonal.
            segs = play_state.get("segs", None)
            t_total = float(play_state.get("t_total", 0.0) or 0.0)
            t_now = float(play_state.get("t_elapsed", 0.0) or 0.0)
            tp = play_state.get("t_prefix", None)
            if segs is None or t_total <= 1e-9 or not isinstance(tp, list):
                return base

            vi = int(opp_diag["vertex_idx"])
            vi = int(np.clip(vi, 0, max(0, len(tp) - 1)))
            try:
                offset_s = float(tp[vi])
            except Exception:
                offset_s = 0.0
            opp_diag["offset_s"] = float(offset_s)

            # Other diagonal "time" is offset forward so it starts at the selected vertex at t=0.
            t_other = float((t_now + float(offset_s)) % float(t_total))

            # Find which segment contains t_other.
            seg_i = 0
            while (seg_i + 1) < len(tp) and float(tp[seg_i + 1]) <= t_other + 1e-12:
                seg_i += 1
            seg_i = int(np.clip(seg_i, 0, max(0, len(segs) - 1)))
            seg = segs[seg_i]
            dur = float(max(1e-6, float(seg["duration"])))
            t_in = float(np.clip(t_other - float(tp[seg_i]), 0.0, dur))
            frac = float(np.clip(t_in / dur, 0.0, 1.0))
            dist = frac * float(seg["length"])
            p_other = _point_at_distance(seg["pts"], seg["s"], dist)

            # Solve commanded offsets for the opposite-diagonal target point without touching the UI state.
            sol = _solve_cmds_for_flp_target(
                target_flp_xy=np.array([float(p_other[0]), float(p_other[1])], dtype=np.float64),
                upper=upper,
                lower=lower,
                slc_ba=artists.slc_ba,
                ulc_llc=artists.ulc_llc,
                flp_link=artists.flp,
                foot=artists.foot_points,
                ulc_llc_len=float(artists.ulc_llc_len),
                cmd_min=float(cmd_min),
                cmd_max=float(cmd_max),
                prefer_upper=float(opp_diag.get("u_last", 0.0) or 0.0),
                prefer_lower=float(opp_diag.get("l_last", 0.0) or 0.0),
                require_flat=bool(flat_foot["on"]),
                flat_tol_y=_flat_tol_from_percent(float(flat_cfg["pct"])) if flat_foot["on"] else 1e9,
                allow_global=False,
                profile="fast",
            )
            if sol is None:
                return base
            u_other, l_other, _ = sol
            opp_diag["u_last"] = float(u_other)
            opp_diag["l_last"] = float(l_other)

            # Opposite diagonal legs are the remaining two legs.
            all_legs = ["FL", "FR", "BL", "BR"]
            opp_legs = [nm for nm in all_legs if nm not in {leg, mate}]
            for nm in opp_legs:
                ui, li = leg_to_idx.get(nm, (2, 3))
                base[ui] = int(np.clip(int(round(float(STANDING_POSITION[ui]) + float(_SYNC_SIGNS[ui]) * float(u_other))), 0, 180))
                base[li] = int(np.clip(int(round(float(STANDING_POSITION[li]) + float(_SYNC_SIGNS[li]) * float(l_other))), 0, 180))

            return base

        # Update lag history once per recorded sample.
        if leg_lag["on"]:
            leg_lag["hist_u"].append(float(du))
            leg_lag["hist_l"].append(float(dl))

        du_fl, dl_fl = _lagged_du_dl_for_leg("FL", du, dl)
        du_fr, dl_fr = _lagged_du_dl_for_leg("FR", du, dl)
        du_bl, dl_bl = _lagged_du_dl_for_leg("BL", du, dl)
        du_br, dl_br = _lagged_du_dl_for_leg("BR", du, dl)

        fl_frame = build_basic_frame(du_fl, dl_fl, feet_sync=True, sync_signs=_SYNC_SIGNS)
        fr_frame = build_basic_frame(du_fr, dl_fr, feet_sync=True, sync_signs=_SYNC_SIGNS)
        bl_frame = build_basic_frame(du_bl, dl_bl, feet_sync=True, sync_signs=_SYNC_SIGNS)
        br_frame = build_basic_frame(du_br, dl_br, feet_sync=True, sync_signs=_SYNC_SIGNS)

        # uppers
        base[0] = fl_frame[0]
        base[2] = fr_frame[2]
        base[4] = bl_frame[4]
        base[6] = br_frame[6]
        # lowers
        base[1] = fl_frame[1]
        base[3] = fr_frame[3]
        base[5] = bl_frame[5]
        base[7] = br_frame[7]
        return base

    def _set_rec_button_state(on: bool) -> None:
        if on:
            ax_btn_rec.set_facecolor("#2b9348")  # green while recording
            btn_rec.label.set_text("STOP")
        else:
            ax_btn_rec.set_facecolor("#d90429")  # red idle
            btn_rec.label.set_text("REC")
        fig.canvas.draw_idle()

    def _on_rec(event) -> None:  # noqa: ARG001
        if recorder.is_recording:
            recorder.stop()
            _set_rec_button_state(False)
        else:
            # Reset lag buffers at the start of a recording so legs phase in cleanly.
            leg_lag["hist_u"].clear()
            leg_lag["hist_l"].clear()
            pos = _record_positions()
            out_path = recorder.start(None, None, positions=pos)
            _set_rec_button_state(True)
            artists.angles_text.set_text(artists.angles_text.get_text() + f"\nREC → {out_path.name}")

            # Convenience: pressing REC also starts playback (if there's a mapping ready).
            # If playback is already running, we just record until it ends.
            if not mapping["playing"]:
                _start_playback()

    btn_rec.on_clicked(_on_rec)

    def _on_sync(event) -> None:  # noqa: ARG001
        feet_sync["on"] = not bool(feet_sync["on"])
        _set_sync_button_state(bool(feet_sync["on"]))
        if not feet_sync["on"]:
            diag_sync["on"] = False
            opp_diag["on"] = False
            opp_diag["vertex_idx"] = None
            opp_vertex_scatter.set_offsets(np.zeros((0, 2), dtype=np.float64))
            _set_diag_checked(False)
            _set_diag_enabled(False)
            _set_opp_checked(False)
            _set_opp_enabled(False)
        else:
            _set_diag_enabled(True)

        _set_leg_lag_enabled(bool(feet_sync["on"]) and (not bool(diag_sync["on"])))
        _set_leg_button_state((not bool(feet_sync["on"])) or bool(diag_sync["on"]))
        _send_live_preview(force=True)

    btn_sync.on_clicked(_on_sync)
    _set_sync_button_state(False)
    _set_leg_lag_enabled(False)

    def _on_leg_lag(event) -> None:  # noqa: ARG001
        if not feet_sync["on"]:
            return
        if diag_sync["on"]:
            return
        leg_lag["on"] = not bool(leg_lag["on"])
        if leg_lag["on"]:
            leg_lag["hist_u"].clear()
            leg_lag["hist_l"].clear()
        _set_leg_lag_button_state(bool(leg_lag["on"]))
        _send_live_preview(force=True)

    btn_lag.on_clicked(_on_leg_lag)
    _set_leg_lag_button_state(False)

    # Scroll-to-zoom, centered on the current view center (not the cursor).
    # This makes it predictable when you're trying to keep the mechanism centered.
    base_scale = 1.15

    def _on_scroll(event) -> None:
        if event.inaxes != ax:
            return

        # Matplotlib provides either event.step (+/-) or button 'up'/'down'.
        direction = 0
        if getattr(event, "step", None) is not None:
            direction = int(np.sign(event.step))
        elif getattr(event, "button", None) in {"up", "down"}:
            direction = +1 if event.button == "up" else -1

        if direction == 0:
            return

        # Zoom around the view center.
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        cx = 0.5 * (x0 + x1)
        cy = 0.5 * (y0 + y1)
        w = (x1 - x0)
        h = (y1 - y0)

        # direction > 0 => zoom in (smaller window)
        scale = base_scale if direction > 0 else 1.0 / base_scale
        new_w = w / scale
        new_h = h / scale

        ax.set_xlim(cx - 0.5 * new_w, cx + 0.5 * new_w)
        ax.set_ylim(cy - 0.5 * new_h, cy + 0.5 * new_h)
        fig.canvas.draw_idle()

    fig.canvas.mpl_connect("scroll_event", _on_scroll)

    # Keep whitespace tight; legend is now inside the plot.
    fig.subplots_adjust(left=0.06, right=0.97, top=0.93, bottom=0.07)

    # Hook recording into slider updates (throttled).
    last_valid = {"upper_cmd": float(upper.command_deg), "lower_cmd": float(lower.command_deg)}
    guard = {"in_callback": False}

    def _on_change(_: float) -> None:
        if guard["in_callback"]:
            return
        if foot_dep["on"]:
            return

        desired_upper = float(s_upper.val)
        desired_lower = float(s_lower.val)

        upper.set_command_deg(desired_upper)
        lower.set_command_deg(float(desired_lower))

        # Check feasibility of rigid ulc<->llc given current horn poses.
        _, uhm_xy = upper.segment_xy()
        slc_xy = artists.slc_ba.solve_slc(uhm_xy)
        ba_xy = artists.slc_ba.ba_xy
        ulc_xy = artists.ulc_llc.solve_ulc(ba_xy=ba_xy, slc_xy=slc_xy)

        _, lhm_xy = lower.segment_xy()
        lhm_llc_len = _lhm_llc_len_from_linkage(artists.ulc_llc)
        llc_xy = _solve_llc_from_ulc_and_lhm(
            ulc_xy=ulc_xy,
            ulc_llc_len=float(artists.ulc_llc_len),
            lhm_xy=lhm_xy,
            lhm_llc_len=lhm_llc_len,
            last_llc_xy=getattr(artists.ulc_llc, "last_llc_xy", None),
        )

        if llc_xy is None:
            # Can't satisfy rigidity: revert to last valid pose ("it just stops").
            guard["in_callback"] = True
            try:
                upper.set_command_deg(float(last_valid["upper_cmd"]))
                lower.set_command_deg(float(last_valid["lower_cmd"]))
                s_upper.set_val(float(last_valid["upper_cmd"]))
                s_lower.set_val(float(last_valid["lower_cmd"]))
            finally:
                guard["in_callback"] = False
            _update_artists(artists, upper, lower)
            fig.canvas.draw_idle()
            return

        # If flat-foot is enabled, project to the nearest pose that stays within the current flatness tolerance.
        if flat_foot["on"]:
            sol = _solve_nearest_flat_pose(
                upper=upper,
                lower=lower,
                slc_ba=artists.slc_ba,
                ulc_llc=artists.ulc_llc,
                flp_link=artists.flp,
                foot=artists.foot_points,
                ulc_llc_len=float(artists.ulc_llc_len),
                cmd_min=float(cmd_min),
                cmd_max=float(cmd_max),
                u_des=float(desired_upper),
                l_des=float(desired_lower),
                flat_tol_y=_flat_tol_from_percent(float(flat_cfg["pct"])),
            )
            if sol is None:
                # Can't keep flat: revert
                guard["in_callback"] = True
                try:
                    upper.set_command_deg(float(last_valid["upper_cmd"]))
                    lower.set_command_deg(float(last_valid["lower_cmd"]))
                    s_upper.set_val(float(last_valid["upper_cmd"]))
                    s_lower.set_val(float(last_valid["lower_cmd"]))
                finally:
                    guard["in_callback"] = False
                _update_artists(artists, upper, lower)
                fig.canvas.draw_idle()
                return
            u_cmd, l_cmd = sol
            if abs(float(s_upper.val) - float(u_cmd)) > 1e-9 or abs(float(s_lower.val) - float(l_cmd)) > 1e-9:
                guard["in_callback"] = True
                try:
                    s_upper.set_val(float(u_cmd))
                    s_lower.set_val(float(l_cmd))
                finally:
                    guard["in_callback"] = False
            upper.set_command_deg(float(u_cmd))
            lower.set_command_deg(float(l_cmd))

        _update_artists(artists, upper, lower)
        last_valid["upper_cmd"] = float(upper.command_deg)
        last_valid["lower_cmd"] = float(lower.command_deg)

        if recorder.is_recording:
            recorder.append(None, None, positions=_record_positions())

        _send_live_preview()
        fig.canvas.draw_idle()

    # Bind slider callbacks (single handler).
    s_upper.on_changed(_on_change)
    s_lower.on_changed(_on_change)

    def _apply_solution(u_cmd: float, l_cmd: float, *, update_slider_ui: bool) -> None:
        upper.set_command_deg(float(u_cmd))
        lower.set_command_deg(float(l_cmd))

        # Updating the full Slider widget every drag tick is expensive.
        # When foot-dependent is ON, update only the numeric readout unless requested.
        if update_slider_ui:
            guard["in_callback"] = True
            try:
                s_upper.set_val(float(u_cmd))
                s_lower.set_val(float(l_cmd))
            finally:
                guard["in_callback"] = False
        else:
            s_upper.val = float(u_cmd)
            s_lower.val = float(l_cmd)
            s_upper.valtext.set_text(f"{float(u_cmd):.2f}")
            s_lower.valtext.set_text(f"{float(l_cmd):.2f}")
        _update_artists(artists, upper, lower)
        last_valid["upper_cmd"] = float(upper.command_deg)
        last_valid["lower_cmd"] = float(lower.command_deg)
        if recorder.is_recording and not mapping["playing"]:
            recorder.append(None, None, positions=_record_positions())
        _send_live_preview()
        fig.canvas.draw_idle()

    def _solve_to_target(x: float, y: float, *, accurate: bool, update_slider_ui: bool) -> bool:
        sol = _solve_cmds_for_flp_target(
            target_flp_xy=np.array([float(x), float(y)], dtype=np.float64),
            upper=upper,
            lower=lower,
            slc_ba=artists.slc_ba,
            ulc_llc=artists.ulc_llc,
            flp_link=artists.flp,
            foot=artists.foot_points,
            ulc_llc_len=float(artists.ulc_llc_len),
            cmd_min=float(cmd_min),
            cmd_max=float(cmd_max),
            prefer_upper=float(last_valid["upper_cmd"]),
            prefer_lower=float(last_valid["lower_cmd"]),
            require_flat=bool(flat_foot["on"]),
            flat_tol_y=_flat_tol_from_percent(float(flat_cfg["pct"])) if flat_foot["on"] else 1e9,
            allow_global=bool(accurate),
            profile="accurate" if accurate else "fast",
        )
        if sol is None:
            return False
        u_cmd, l_cmd, _ = sol
        _apply_solution(u_cmd, l_cmd, update_slider_ui=bool(update_slider_ui))
        return True

    def _on_pick(event) -> None:
        if not foot_dep["on"]:
            return
        if mapping["on"]:
            return
        if event.artist is artists.flp_scatter:
            foot_dep["dragging"] = True

    def _on_release(event) -> None:  # noqa: ARG001
        foot_dep["dragging"] = False
        # Sync slider handles once at the end of a drag.
        guard["in_callback"] = True
        try:
            s_upper.set_val(float(upper.command_deg))
            s_lower.set_val(float(lower.command_deg))
        finally:
            guard["in_callback"] = False

    solve_sched = {"pending": None, "timer": None, "running": False}

    def _drain_pending() -> None:
        # Stop timer when idle.
        if not foot_dep["on"] or not foot_dep["dragging"]:
            solve_sched["pending"] = None
            solve_sched["running"] = False
            solve_sched["timer"].stop()
            return

        pend = solve_sched["pending"]
        if pend is None:
            solve_sched["running"] = False
            solve_sched["timer"].stop()
            return

        solve_sched["pending"] = None
        x, y = pend
        _solve_to_target(float(x), float(y), accurate=False, update_slider_ui=False)

        # If no new pending target arrived during solve, stop the timer.
        if solve_sched["pending"] is None:
            solve_sched["running"] = False
            solve_sched["timer"].stop()

    # Coalesce drag IK to ~12.5 FPS (avoids backlog / stutter).
    solve_sched["timer"] = fig.canvas.new_timer(interval=80)
    solve_sched["timer"].add_callback(_drain_pending)

    def _on_motion(event) -> None:
        # Mapping preview (very lightweight; no IK).
        if mapping["on"] and (event.inaxes == ax) and (event.xdata is not None) and (event.ydata is not None):
            verts: list[Vec2] = mapping["vertices"]
            if len(verts) >= 1:
                p0 = np.asarray(verts[-1], dtype=np.float64)
                p1_raw = np.array([float(event.xdata), float(event.ydata)], dtype=np.float64)
                p1 = _snap_to_existing_vertex(ax=ax, p=p1_raw, vertices=verts, tol_px=10.0)
                if mapping["seg_mode"] == "arc":
                    signed_amt = float(mapping["arc_sign"]) * (float(s_arc.val) / 100.0)
                    h = _arc_height_from_signed_amount(p0=p0, p1=p1, signed_amount=signed_amt)
                    xs, ys = _preview_segment_points(p0=p0, p1=p1, kind="arc", arc_height=h)
                else:
                    xs, ys = _preview_segment_points(p0=p0, p1=p1, kind="line", arc_height=0.0)
                mapping_preview_line.set_data(xs, ys)
                fig.canvas.draw_idle()
            return
        else:
            # Clear preview if we leave mapping mode or cursor leaves plot.
            if mapping_preview_line.get_xdata() is not None and len(mapping_preview_line.get_xdata()) > 0:
                mapping_preview_line.set_data([], [])
                fig.canvas.draw_idle()

        # Foot-dependent drag IK (coalesced).
        if not foot_dep["on"] or not foot_dep["dragging"]:
            return
        if mapping["on"]:
            return
        if event.inaxes != ax:
            return
        if event.xdata is None or event.ydata is None:
            return
        solve_sched["pending"] = (float(event.xdata), float(event.ydata))
        if not solve_sched["running"]:
            solve_sched["running"] = True
            solve_sched["timer"].start()

    def _on_press(event) -> None:
        if event.inaxes != ax:
            return
        if event.xdata is None or event.ydata is None:
            return

        # Draw Mapping mode: left-click to add vertices in order.
        if mapping["on"]:
            if event.button != 1:
                return
            p_raw = np.array([float(event.xdata), float(event.ydata)], dtype=np.float64)
            verts: list[Vec2] = mapping["vertices"]
            segs: list[dict] = mapping["segments"]
            if len(verts) == 0:
                p = _snap_to_existing_vertex(ax=ax, p=p_raw, vertices=verts, tol_px=10.0)
                verts.append(p)
            else:
                p0 = np.asarray(verts[-1], dtype=np.float64)
                p = _snap_to_existing_vertex(ax=ax, p=p_raw, vertices=verts, tol_px=10.0)
                if float(np.linalg.norm(p - p0)) <= 1e-9:
                    return
                if mapping["seg_mode"] == "arc":
                    signed_amt = float(mapping["arc_sign"]) * (float(s_arc.val) / 100.0)
                    segs.append({"kind": "arc", "p0": p0.copy(), "p1": p.copy(), "signed_amt": float(signed_amt), "duration_s": 1.0})
                else:
                    segs.append({"kind": "line", "p0": p0.copy(), "p1": p.copy(), "duration_s": 1.0})
                verts.append(p)
            _resample_mapping()
            _rebuild_mapping_artists()
            mapping_preview_line.set_data([], [])
            return

        # Opposite-diagonal start: click a mapping vertex to choose the phase offset.
        if opp_diag["on"] and event.button == 1:
            idx = _pick_vertex_index_from_click(event, tol_px=12.0)
            if idx is not None:
                opp_diag["vertex_idx"] = int(idx)
                verts: list[Vec2] = mapping["vertices"]
                v = np.asarray(verts[int(idx)], dtype=np.float64)
                opp_vertex_scatter.set_offsets(np.array([[float(v[0]), float(v[1])]], dtype=np.float64))
                # Helpful hint in the status text.
                base = artists.angles_text.get_text().split("\nREC →")[0]
                artists.angles_text.set_text(base + f"\nOpp start vertex: {int(idx) + 1}")
                fig.canvas.draw_idle()
                return

        # Speed mode: click a mapping segment to select it, then edit seconds in the box.
        if speed_mode["on"] and event.button == 1:
            idx = _pick_segment_index_from_click(event, tol_px=12.0)
            if idx is not None:
                _set_selected_segment(int(idx))
                return

        # Normal mode: click-to-move when foot-dependent is enabled.
        if not foot_dep["on"]:
            return
        if event.button == 1:
            _solve_to_target(float(event.xdata), float(event.ydata), accurate=True, update_slider_ui=True)

    fig.canvas.mpl_connect("pick_event", _on_pick)
    fig.canvas.mpl_connect("button_release_event", _on_release)
    fig.canvas.mpl_connect("motion_notify_event", _on_motion)
    fig.canvas.mpl_connect("button_press_event", _on_press)

    play_sched = {"timer": None}
    play_state = {"segs": None, "seg_i": 0, "t_in": 0.0, "last_t": 0.0, "t_elapsed": 0.0, "t_total": 0.0, "t_prefix": None}
    rec_auto = {"stop_on_play_end": False}

    def _start_playback() -> bool:
        seg_defs: list[dict] = mapping["segments"]
        if len(seg_defs) == 0:
            return False

        # Build per-segment playback cache (arc-length parameterized).
        segs: list[dict] = []
        for seg in seg_defs:
            pts = _segment_points(seg)
            if pts.shape[0] < 2:
                continue
            s = _polyline_s(pts)
            length = float(s[-1]) if s.shape[0] > 0 else 0.0
            try:
                dur = float(seg.get("duration_s", 1.0) or 1.0)
            except Exception:
                dur = 1.0
            dur = float(np.clip(dur, 1e-3, 1e6))
            segs.append({"pts": pts, "s": s, "length": float(max(0.0, length)), "duration": dur})
        if len(segs) == 0:
            return False
        # Precompute cumulative segment start times for fast lookup.
        t_prefix: list[float] = [0.0]
        for s in segs:
            t_prefix.append(float(t_prefix[-1]) + float(s["duration"]))
        play_state["t_total"] = float(t_prefix[-1])
        play_state["t_prefix"] = t_prefix

        # While playing, disable mapping edits to avoid surprises.
        mapping["playing"] = True
        mapping["on"] = False
        _set_map_button_state(False)
        _set_play_button_state(True)

        # If we are recording when playback starts, treat it as a "record this play"
        # session and auto-stop when playback finishes.
        rec_auto["stop_on_play_end"] = bool(recorder.is_recording)

        play_state["segs"] = segs
        play_state["seg_i"] = 0
        play_state["t_in"] = 0.0
        play_state["t_elapsed"] = 0.0
        play_state["last_t"] = float(time.monotonic())

        # Jump to the start immediately.
        p0 = np.asarray(segs[0]["pts"][0], dtype=np.float64)
        _solve_to_target(float(p0[0]), float(p0[1]), accurate=False, update_slider_ui=False)

        play_sched["timer"].start()
        return True

    def _stop_playback() -> None:
        # If the user started recording specifically to capture this playback,
        # stop recording automatically when playback ends.
        if recorder.is_recording and bool(rec_auto.get("stop_on_play_end", False)):
            rec_auto["stop_on_play_end"] = False
            recorder.stop()
            _set_rec_button_state(False)

        mapping["playing"] = False
        _set_play_button_state(False)
        if play_sched["timer"] is not None:
            play_sched["timer"].stop()
        # Sync slider handles once at the end.
        guard["in_callback"] = True
        try:
            s_upper.set_val(float(upper.command_deg))
            s_lower.set_val(float(lower.command_deg))
        finally:
            guard["in_callback"] = False

    def _play_tick() -> None:
        if not mapping["playing"]:
            return
        segs = play_state.get("segs", None)
        if segs is None or len(segs) == 0:
            _stop_playback()
            return

        now = time.monotonic()
        last_t = float(play_state.get("last_t", 0.0) or 0.0)
        dt = 0.0 if last_t <= 0.0 else float(max(0.0, now - last_t))
        play_state["last_t"] = float(now)

        i = int(play_state.get("seg_i", 0) or 0)
        t_in = float(play_state.get("t_in", 0.0) or 0.0)

        # Advance time across segments.
        while dt > 0.0 and i < len(segs):
            dur = float(segs[i]["duration"])
            dur = float(max(1e-6, dur))
            rem = dur - t_in
            if dt < rem:
                t_in += dt
                dt = 0.0
            else:
                dt -= max(0.0, rem)
                i += 1
                t_in = 0.0

        if i >= len(segs):
            # Ensure we render the final endpoint before stopping (foot always reaches the end).
            last_seg = segs[-1]
            p_end = np.asarray(last_seg["pts"][-1], dtype=np.float64)
            ok_end = _solve_to_target(float(p_end[0]), float(p_end[1]), accurate=False, update_slider_ui=False)
            if not ok_end and flat_foot["on"]:
                _solve_to_target(float(p_end[0]), float(p_end[1]), accurate=True, update_slider_ui=False)
            if recorder.is_recording:
                # Use first frame as last frame for seamless loop (no jitter when Arduino restarts).
                final_pos = recorder.first_frame if recorder.first_frame is not None else _record_positions()
                recorder.append(None, None, positions=final_pos, force=True)
            _stop_playback()
            return

        play_state["seg_i"] = int(i)
        play_state["t_in"] = float(t_in)
        # Global time along the cycle.
        try:
            tp = play_state.get("t_prefix", None)
            if isinstance(tp, list) and len(tp) >= (int(i) + 1):
                play_state["t_elapsed"] = float(tp[int(i)]) + float(t_in)
            else:
                play_state["t_elapsed"] = float(t_in)
        except Exception:
            play_state["t_elapsed"] = float(t_in)

        seg = segs[i]
        dur = float(max(1e-6, float(seg["duration"])))
        frac = float(np.clip(t_in / dur, 0.0, 1.0))
        dist = frac * float(seg["length"])
        p = _point_at_distance(seg["pts"], seg["s"], dist)

        ok = _solve_to_target(float(p[0]), float(p[1]), accurate=False, update_slider_ui=False)
        if not ok and flat_foot["on"]:
            _solve_to_target(float(p[0]), float(p[1]), accurate=True, update_slider_ui=False)

        # If recording during playback, force one row per timer tick.
        if recorder.is_recording:
            recorder.append(None, None, positions=_record_positions(), force=True)

    # NOTE: This timer interval controls both playback smoothness and how many rows are recorded
    # when you press REC during playback (one row per tick). Keep it aligned with your Arduino
    # `INMOTION_FRAME_DELAY_MS` so "seconds" in the GUI matches robot runtime.
    play_sched["timer"] = fig.canvas.new_timer(interval=40)  # ~25 FPS
    play_sched["timer"].add_callback(_play_tick)

    def _on_play(event) -> None:  # noqa: ARG001
        if mapping["playing"]:
            _stop_playback()
            return
        _start_playback()

    btn_play.on_clicked(_on_play)
    _set_play_button_state(False)

    def _on_key(event) -> None:
        # Quick editing helpers in mapping mode.
        if not mapping["on"]:
            return
        if event.key in {" ", "space"}:
            mapping["arc_sign"] = -float(mapping["arc_sign"])
            arc_dir_text.set_text("Arc dir: +" if float(mapping["arc_sign"]) >= 0.0 else "Arc dir: -")
            fig.canvas.draw_idle()
            return
        if event.key in {"escape"}:
            mapping["on"] = False
            _set_map_button_state(False)
            fig.canvas.draw_idle()
            return
        if event.key in {"backspace", "delete", "ctrl+z"}:
            verts: list[Vec2] = mapping["vertices"]
            segs: list[dict] = mapping["segments"]
            if len(verts) == 0:
                return
            if len(verts) == 1:
                verts.clear()
                segs.clear()
            else:
                verts.pop()
                if len(segs) > 0:
                    segs.pop()
            _resample_mapping()
            _rebuild_mapping_artists()

    fig.canvas.mpl_connect("key_press_event", _on_key)

    def _on_close(_event) -> None:
        live_client.close()

    fig.canvas.mpl_connect("close_event", _on_close)

    plt.show()


if __name__ == "__main__":
    main()
