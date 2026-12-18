"""
SLC + BA linkage helper.

Adds two new points:
- slc: small link connector (moving)
- ba: body anchor (fixed)

Connections:
- uhm -> slc (rigid bar, fixed length)
- ba  -> slc (rigid bar, fixed length, with ba anchored in world coordinates)

The moving point `slc` is solved as the intersection of two circles:
  |slc - uhm| = UHM_TO_SLC_LEN
  |slc - ba | = BA_TO_SLC_LEN

This file is intentionally standalone and editable. The GUI loads it by filename,
so the '+' in the filename is OK.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional, Tuple

import numpy as np
import numpy.typing as npt

from servo_horns import read_dxf_geometry_2d

Vec2 = npt.NDArray[np.float64]


def _v2(x: float, y: float) -> Vec2:
    return np.array([float(x), float(y)], dtype=np.float64)


def _as_v2(xy: Iterable[float]) -> Vec2:
    a = np.asarray(tuple(xy), dtype=np.float64)
    if a.shape != (2,):
        raise ValueError(f"Expected shape (2,), got {a.shape}")
    return a


# ----------------------------
# Editable defaults (fallback)
# ----------------------------

# Fixed body anchor position in world coordinates (fallback only).
# Set this to match your sketch if your DXF doesn't include the two new bars yet.
BA_XY_DEFAULT: Vec2 = _v2(0.0, 40.0)

# Rigid bar lengths (same units as your DXF).
UHM_TO_SLC_LEN_DEFAULT: float = 40.0
BA_TO_SLC_LEN_DEFAULT: float = 40.0

# Which circle intersection to use. Options: "up" or "down".
ELBOW_DEFAULT: str = "down"


# ----------------------------
# Solver + DXF inference
# ----------------------------

def _circle_circle_intersections(c0: Vec2, r0: float, c1: Vec2, r1: float) -> Tuple[Vec2, Vec2] | None:
    """
    Return the two intersection points of circles (c0,r0) and (c1,r1),
    or None if no (real) intersection exists.
    """
    c0 = _as_v2(c0)
    c1 = _as_v2(c1)
    r0 = float(r0)
    r1 = float(r1)

    d = float(np.linalg.norm(c1 - c0))
    if d <= 1e-12:
        return None
    if d > (r0 + r1) + 1e-12:
        return None
    if d < abs(r0 - r1) - 1e-12:
        return None

    # a = distance from c0 to the chord midpoint along the line c0->c1
    a = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d)
    h2 = r0 * r0 - a * a
    if h2 < 0.0:
        # numeric noise around tangency
        if h2 > -1e-10:
            h2 = 0.0
        else:
            return None
    h = float(np.sqrt(h2))

    u = (c1 - c0) / d
    p = c0 + a * u
    perp = np.array([-u[1], u[0]], dtype=np.float64)
    i0 = p + h * perp
    i1 = p - h * perp
    return i0, i1


@dataclass
class SlcBaLinkage:
    ba_xy: Vec2
    uhm_to_slc_len: float
    ba_to_slc_len: float
    elbow: str = ELBOW_DEFAULT
    last_slc_xy: Optional[Vec2] = None

    def solve_slc(self, uhm_xy: Vec2) -> Vec2:
        uhm_xy = _as_v2(uhm_xy)
        ba_xy = _as_v2(self.ba_xy)

        pts = _circle_circle_intersections(uhm_xy, self.uhm_to_slc_len, ba_xy, self.ba_to_slc_len)
        if pts is None:
            # If geometry is impossible, keep last solution if available, else a sane fallback.
            if self.last_slc_xy is not None:
                return self.last_slc_xy
            return 0.5 * (uhm_xy + ba_xy)

        p0, p1 = pts

        # Prefer continuity if we have a previous solution.
        if self.last_slc_xy is not None:
            if float(np.linalg.norm(p0 - self.last_slc_xy)) <= float(np.linalg.norm(p1 - self.last_slc_xy)):
                chosen = p0
            else:
                chosen = p1
        else:
            # Otherwise choose based on elbow convention relative to the uhm->ba line.
            if self.elbow.lower() not in {"up", "down"}:
                self.elbow = ELBOW_DEFAULT
            # "up" means the intersection with higher Y in world coordinates.
            chosen = p0 if (p0[1] >= p1[1]) else p1
            if self.elbow.lower() == "down":
                chosen = p0 if (p0[1] <= p1[1]) else p1

        self.last_slc_xy = chosen
        return chosen


def try_infer_from_dxf(
    dxf_path: Path,
    *,
    umm_xy: Vec2,
    uhm_xy: Vec2,
    tol: float = 1e-3,
) -> Tuple[Vec2, float, float] | None:
    """
    If the DXF contains the two added bars (uhm->slc and ba->slc) in the reference pose,
    infer:
    - ba_xy (fixed)
    - uhm_to_slc_len
    - ba_to_slc_len

    Heuristic:
    - Find the horn segment (uhm<->umm) and exclude it
    - Find the other segment that touches uhm => (uhm<->slc)
    - Find the segment that touches slc but is not (uhm<->slc) => (ba<->slc)
    """
    lines, _, _, _ = read_dxf_geometry_2d(Path(dxf_path))
    if not lines:
        return None

    umm_xy = _as_v2(umm_xy)
    uhm_xy = _as_v2(uhm_xy)
    tol = float(tol)

    def _close(a: Vec2, b: Vec2) -> bool:
        return float(np.linalg.norm(a - b)) <= tol

    # Collect all segments that touch uhm.
    touching_uhm = []
    for ln in lines:
        if _close(ln.p0, uhm_xy) or _close(ln.p1, uhm_xy):
            touching_uhm.append(ln)

    if len(touching_uhm) < 2:
        return None

    # Identify horn segment by "other endpoint is umm".
    horn_ln = None
    for ln in touching_uhm:
        other = ln.p1 if _close(ln.p0, uhm_xy) else ln.p0
        if _close(other, umm_xy):
            horn_ln = ln
            break

    if horn_ln is None:
        return None

    # The uhm->slc segment is the other segment touching uhm, not the horn.
    uhm_slc_ln = None
    for ln in touching_uhm:
        if ln is horn_ln:
            continue
        uhm_slc_ln = ln
        break
    if uhm_slc_ln is None:
        return None

    slc_xy = uhm_slc_ln.p1 if _close(uhm_slc_ln.p0, uhm_xy) else uhm_slc_ln.p0

    # Find segment(s) that touch slc (excluding uhm->slc).
    #
    # Note: later stages may add additional segments touching `slc` (e.g. slc->ulc).
    # To keep `ba` stable as the "main" body anchor, prefer the *longest* slc-connected
    # segment among the candidates.
    ba_slc_candidates = []
    for ln in lines:
        if ln is uhm_slc_ln:
            continue
        if _close(ln.p0, slc_xy) or _close(ln.p1, slc_xy):
            ba_slc_candidates.append(ln)

    ba_slc_ln = None
    if ba_slc_candidates:
        ba_slc_ln = max(ba_slc_candidates, key=lambda e: float(np.linalg.norm(e.p1 - e.p0)))
    if ba_slc_ln is None:
        return None

    ba_xy = ba_slc_ln.p1 if _close(ba_slc_ln.p0, slc_xy) else ba_slc_ln.p0

    uhm_to_slc = float(np.linalg.norm(slc_xy - uhm_xy))
    ba_to_slc = float(np.linalg.norm(slc_xy - ba_xy))
    return ba_xy, uhm_to_slc, ba_to_slc


def init_linkage(
    *,
    dxf_path: Optional[Path],
    umm_xy: Vec2,
    uhm_xy: Vec2,
    ba_xy_default: Vec2 = BA_XY_DEFAULT,
    uhm_to_slc_len_default: float = UHM_TO_SLC_LEN_DEFAULT,
    ba_to_slc_len_default: float = BA_TO_SLC_LEN_DEFAULT,
    elbow_default: str = ELBOW_DEFAULT,
) -> SlcBaLinkage:
    """
    Create a linkage instance. If `dxf_path` contains the slc/ba bars, infer geometry.
    Otherwise use the editable defaults above.
    """
    ba_xy = _as_v2(ba_xy_default)
    uhm_to_slc = float(uhm_to_slc_len_default)
    ba_to_slc = float(ba_to_slc_len_default)

    if dxf_path is not None and Path(dxf_path).exists():
        inferred = try_infer_from_dxf(Path(dxf_path), umm_xy=_as_v2(umm_xy), uhm_xy=_as_v2(uhm_xy))
        if inferred is not None:
            ba_xy, uhm_to_slc, ba_to_slc = inferred

    return SlcBaLinkage(
        ba_xy=ba_xy,
        uhm_to_slc_len=uhm_to_slc,
        ba_to_slc_len=ba_to_slc,
        elbow=str(elbow_default),
    )
