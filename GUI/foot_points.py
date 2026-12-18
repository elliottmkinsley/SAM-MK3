"""
Foot points helper (FB + FF).

Adds two new points:
- fb: foot back (moving)
- ff: foot front (moving)

Connections / constraints:
- flp -> fb is rigid (fixed vector in reference pose, rotated by lower command angle)
- flp -> ff is rigid (fixed vector in reference pose, rotated by lower command angle)

If the DXF contains the segments (flp->fb) and (flp->ff) in the reference pose,
we infer the two vectors; otherwise we use editable defaults.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional, Tuple

import numpy as np
import numpy.typing as npt

from servo_horns import read_dxf_geometry_2d

Vec2 = npt.NDArray[np.float64]


def _as_v2(xy: Iterable[float]) -> Vec2:
    a = np.asarray(tuple(xy), dtype=np.float64)
    if a.shape != (2,):
        raise ValueError(f"Expected shape (2,), got {a.shape}")
    return a


def _rot2(v: Vec2, angle_deg: float) -> Vec2:
    """Rotate a 2D vector by angle_deg (CCW, degrees)."""
    v = _as_v2(v)
    th = float(np.deg2rad(float(angle_deg)))
    c = float(np.cos(th))
    s = float(np.sin(th))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]], dtype=np.float64)


# ----------------------------
# Editable defaults (fallback)
# ----------------------------

# Default foot half-length (same units as DXF). Used only if DXF inference fails.
FOOT_HALF_LEN_DEFAULT: float = 25.0

FB_FROM_FLP_VEC_DEFAULT: Vec2 = np.array([-FOOT_HALF_LEN_DEFAULT, 0.0], dtype=np.float64)
FF_FROM_FLP_VEC_DEFAULT: Vec2 = np.array([+FOOT_HALF_LEN_DEFAULT, 0.0], dtype=np.float64)


@dataclass
class FootPoints:
    fb_from_flp_vec_local: Vec2
    ff_from_flp_vec_local: Vec2
    last_fb_xy: Optional[Vec2] = None
    last_ff_xy: Optional[Vec2] = None

    def solve(self, *, ulc_xy: Vec2, llc_xy: Vec2, flp_xy: Vec2) -> Tuple[Vec2, Vec2]:
        """
        Solve fb/ff as a rigid shape attached to the ulc->llc bar orientation.
        """
        flp_xy = _as_v2(flp_xy)
        ulc_xy = _as_v2(ulc_xy)
        llc_xy = _as_v2(llc_xy)
        axis = llc_xy - ulc_xy
        ang = float(np.rad2deg(np.arctan2(float(axis[1]), float(axis[0]))))
        fb = flp_xy + _rot2(self.fb_from_flp_vec_local, ang)
        ff = flp_xy + _rot2(self.ff_from_flp_vec_local, ang)
        self.last_fb_xy = fb
        self.last_ff_xy = ff
        return fb, ff


def try_infer_from_dxf(
    dxf_path: Path,
    *,
    llc_xy: Vec2,
    flp_xy: Vec2,
    tol: float = 1e-3,
) -> Tuple[Vec2, Vec2] | None:
    """
    Infer flp->fb and flp->ff vectors from a DXF reference pose.

    Heuristic:
    - collect all LINE entities touching flp
    - exclude the known llc<->flp segment
    - remaining (up to two) segments are flp<->(fb/ff)
    - classify fb vs ff by X coordinate (back = smaller X)
    """
    lines, _, _, _ = read_dxf_geometry_2d(Path(dxf_path))
    if not lines:
        return None

    llc_xy = _as_v2(llc_xy)
    flp_xy = _as_v2(flp_xy)
    tol = float(tol)

    def _close(a: Vec2, b: Vec2) -> bool:
        return float(np.linalg.norm(a - b)) <= tol

    def _other_endpoint(ln, p: Vec2) -> Vec2 | None:
        if _close(ln.p0, p):
            return ln.p1
        if _close(ln.p1, p):
            return ln.p0
        return None

    touching_flp = []
    for ln in lines:
        if _close(ln.p0, flp_xy) or _close(ln.p1, flp_xy):
            touching_flp.append(ln)

    if len(touching_flp) < 2:
        return None

    others: list[Vec2] = []
    for ln in touching_flp:
        other = _other_endpoint(ln, flp_xy)
        if other is None:
            continue
        if _close(other, llc_xy):
            continue
        others.append(other)

    # Need two distinct endpoints (fb and ff)
    uniq: list[Vec2] = []
    for p in others:
        if not any(_close(p, q) for q in uniq):
            uniq.append(p)
    if len(uniq) < 2:
        return None

    # Pick the two closest-by-geometry (in case CAD has extra construction lines)
    uniq = sorted(uniq, key=lambda p: float(np.linalg.norm(p - flp_xy)))[:2]

    p0, p1 = uniq[0], uniq[1]
    back, front = (p0, p1) if float(p0[0]) <= float(p1[0]) else (p1, p0)
    fb_vec = (back - flp_xy).astype(np.float64, copy=True)
    ff_vec = (front - flp_xy).astype(np.float64, copy=True)
    return fb_vec, ff_vec


def init_linkage(
    *,
    dxf_path: Optional[Path],
    ulc_xy: Vec2,
    llc_xy: Vec2,
    flp_xy: Vec2,
    fb_from_flp_vec_default: Vec2 = FB_FROM_FLP_VEC_DEFAULT,
    ff_from_flp_vec_default: Vec2 = FF_FROM_FLP_VEC_DEFAULT,
) -> FootPoints:
    fb_vec = _as_v2(fb_from_flp_vec_default)
    ff_vec = _as_v2(ff_from_flp_vec_default)

    if dxf_path is not None and Path(dxf_path).exists():
        inferred = try_infer_from_dxf(Path(dxf_path), llc_xy=_as_v2(llc_xy), flp_xy=_as_v2(flp_xy))
        if inferred is not None:
            fb_vec, ff_vec = inferred

    # Convert to bar-aligned local frame using the reference ulc->llc orientation.
    ulc_xy = _as_v2(ulc_xy)
    llc_xy = _as_v2(llc_xy)
    axis = llc_xy - ulc_xy
    ang = float(np.rad2deg(np.arctan2(float(axis[1]), float(axis[0]))))
    fb_local = _rot2(fb_vec, -ang)
    ff_local = _rot2(ff_vec, -ang)
    return FootPoints(fb_from_flp_vec_local=fb_local, ff_from_flp_vec_local=ff_local)
