"""
Foot Link Point (FLP) helper.

Adds one new point:
- flp: foot link point (moving)

Connection / constraint:
- llc -> flp is rigid (fixed length). If present in the DXF reference pose,
  we infer the llc->flp vector and rotate it by the lower command angle for visualization.

This file is intentionally standalone and editable.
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


def _unit(v: Vec2) -> Vec2 | None:
    n = float(np.linalg.norm(v))
    if n <= 1e-12:
        return None
    return v / n


def _rot2(v: Vec2, angle_deg: float) -> Vec2:
    """Rotate a 2D vector by angle_deg (CCW, degrees)."""
    v = _as_v2(v)
    th = float(np.deg2rad(float(angle_deg)))
    c = float(np.cos(th))
    s = float(np.sin(th))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]], dtype=np.float64)


def _angle_deg(v: Vec2) -> float:
    v = _as_v2(v)
    return float(np.rad2deg(np.arctan2(float(v[1]), float(v[0]))))


# ----------------------------
# Editable defaults (fallback)
# ----------------------------

LLC_TO_FLP_LEN_DEFAULT: float = 35.0


@dataclass
class FlpLinkage:
    llc_to_flp_len: float
    llc_to_flp_vec_ref: Optional[Vec2] = None
    llc_to_flp_vec_local: Optional[Vec2] = None
    last_flp_xy: Optional[Vec2] = None

    def solve_flp(self, *, llc_xy: Vec2, ulc_xy: Optional[Vec2] = None, lower_cmd_deg: float = 0.0) -> Vec2:
        """
        Preferred: if ulc_xy is provided and we have a local reference vector, rotate the
        llc->flp vector with the current ulc->llc bar orientation (rigidly attached).

        Fallback: use DXF-inferred llc->flp vector rotated by lower_cmd_deg (legacy behavior).

        Fallback: extend along ulc->llc beyond llc (if ulc_xy provided),
        else extend along +X.
        """
        llc_xy = _as_v2(llc_xy)

        if ulc_xy is not None and self.llc_to_flp_vec_local is not None:
            ulc_xy = _as_v2(ulc_xy)
            u = _unit(llc_xy - ulc_xy)
            if u is not None:
                ang = _angle_deg(u)
                v = _rot2(self.llc_to_flp_vec_local, ang)
                flp = llc_xy + v
                self.last_flp_xy = flp
                return flp

        if self.llc_to_flp_vec_ref is not None:
            v = _rot2(self.llc_to_flp_vec_ref, float(lower_cmd_deg))
            flp = llc_xy + v
            self.last_flp_xy = flp
            return flp

        if ulc_xy is not None:
            ulc_xy = _as_v2(ulc_xy)
            u = _unit(llc_xy - ulc_xy)
            if u is not None:
                flp = llc_xy + u * float(self.llc_to_flp_len)
                self.last_flp_xy = flp
                return flp

        # Degenerate / last-resort
        if self.last_flp_xy is not None:
            return self.last_flp_xy
        flp = llc_xy + np.array([float(self.llc_to_flp_len), 0.0], dtype=np.float64)
        self.last_flp_xy = flp
        return flp


def try_infer_from_dxf(
    dxf_path: Path,
    *,
    lhm_xy: Vec2,
    llc_xy: Vec2,
    tol: float = 1e-3,
) -> Tuple[float, Optional[Vec2]] | None:
    """
    If the DXF contains the llc->flp segment in the reference pose, infer:
    - llc_to_flp_len
    - llc_to_flp_vec_ref (vector from llc to flp at reference pose)

    Heuristic:
    - Collect all segments touching llc.
    - Exclude the known lhm<->llc segment.
    - Use the remaining llc-touching segment as llc<->flp.
    """
    lines, _, _, _ = read_dxf_geometry_2d(Path(dxf_path))
    if not lines:
        return None

    lhm_xy = _as_v2(lhm_xy)
    llc_xy = _as_v2(llc_xy)
    tol = float(tol)

    def _close(a: Vec2, b: Vec2) -> bool:
        return float(np.linalg.norm(a - b)) <= tol

    def _other_endpoint(ln, p: Vec2) -> Vec2 | None:
        if _close(ln.p0, p):
            return ln.p1
        if _close(ln.p1, p):
            return ln.p0
        return None

    touching_llc = []
    for ln in lines:
        if _close(ln.p0, llc_xy) or _close(ln.p1, llc_xy):
            touching_llc.append(ln)

    if len(touching_llc) < 2:
        return None

    llc_flp_ln = None
    for ln in touching_llc:
        other = _other_endpoint(ln, llc_xy)
        if other is None:
            continue
        if _close(other, lhm_xy):
            continue
        llc_flp_ln = ln
        break

    if llc_flp_ln is None:
        return None

    other = _other_endpoint(llc_flp_ln, llc_xy)
    if other is None:
        return None

    vec = (other - llc_xy).astype(np.float64, copy=True)
    ln_len = float(np.linalg.norm(vec))
    return ln_len, vec


def init_linkage(
    *,
    dxf_path: Optional[Path],
    ulc_xy: Optional[Vec2] = None,
    lhm_xy: Vec2,
    llc_xy: Vec2,
    llc_to_flp_len_default: float = LLC_TO_FLP_LEN_DEFAULT,
) -> FlpLinkage:
    """
    Create an FLP linkage instance. If `dxf_path` contains the llc->flp segment,
    infer length and a reference vector; otherwise use editable defaults above.
    """
    llc_to_flp = float(llc_to_flp_len_default)
    llc_to_flp_vec_ref: Optional[Vec2] = None
    llc_to_flp_vec_local: Optional[Vec2] = None

    if dxf_path is not None and Path(dxf_path).exists():
        inferred = try_infer_from_dxf(Path(dxf_path), lhm_xy=_as_v2(lhm_xy), llc_xy=_as_v2(llc_xy))
        if inferred is not None:
            llc_to_flp, llc_to_flp_vec_ref = inferred

    # If we have ulc and a reference vector, convert to a bar-aligned local frame so
    # flp is rigidly attached to the ulc->llc bar orientation.
    if ulc_xy is not None and llc_to_flp_vec_ref is not None:
        ulc_xy2 = _as_v2(ulc_xy)
        llc_xy2 = _as_v2(llc_xy)
        u = _unit(llc_xy2 - ulc_xy2)
        if u is not None:
            ang = _angle_deg(u)
            llc_to_flp_vec_local = _rot2(llc_to_flp_vec_ref, -ang)

    # If we inferred only the length (or nothing), keep vecs unset and fall back
    # to ulc->llc extension in solve_flp for a sane visualization.
    return FlpLinkage(
        llc_to_flp_len=llc_to_flp,
        llc_to_flp_vec_ref=llc_to_flp_vec_ref,
        llc_to_flp_vec_local=llc_to_flp_vec_local,
    )
