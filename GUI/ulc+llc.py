"""
ULC + LLC linkage helper.

Adds two new points:
- ulc: upper leg connector (moving)
- llc: lower leg connector (moving)

Connections / constraints:
- slc -> ulc is rigid and MUST be colinear with the ba -> slc line
  (i.e. ulc lies on the extension of the ba→slc bar beyond slc).
- lhm -> llc is rigid and (by convention) lies on the extension of the lmm→lhm horn line
  beyond lhm. (This matches how `slc+ba.py` infers added segments from the DXF.)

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


# ----------------------------
# Editable defaults (fallback)
# ----------------------------

# Rigid bar lengths (same units as your DXF).
SLC_TO_ULC_LEN_DEFAULT: float = 25.0
LHM_TO_LLC_LEN_DEFAULT: float = 25.0


@dataclass
class UlcLlcLinkage:
    slc_to_ulc_len: float
    lhm_to_llc_len: float
    lhm_to_llc_vec_ref: Optional[Vec2] = None
    last_ulc_xy: Optional[Vec2] = None
    last_llc_xy: Optional[Vec2] = None

    def solve_ulc(self, *, ba_xy: Vec2, slc_xy: Vec2) -> Vec2:
        """
        ulc lies on the extension of ba->slc beyond slc (away from ba).
        ba remains the fixed anchor; ulc is just an extra point extending the bar.
        """
        ba_xy = _as_v2(ba_xy)
        slc_xy = _as_v2(slc_xy)
        u = _unit(slc_xy - ba_xy)
        if u is None:
            # Degenerate: ba == slc (or extremely close). Keep continuity if possible.
            if self.last_ulc_xy is not None:
                return self.last_ulc_xy
            self.last_ulc_xy = slc_xy.copy()
            return self.last_ulc_xy

        ulc = slc_xy + u * float(self.slc_to_ulc_len)
        self.last_ulc_xy = ulc
        return ulc

    def solve_llc(self, *, lmm_xy: Vec2, lhm_xy: Vec2, lower_cmd_deg: float = 0.0) -> Vec2:
        """
        Preferred: use the DXF-defined (lhm->llc) direction in the reference pose,
        then rotate that direction by the current lower command angle so it stays
        rigidly attached to the lower stage in the visualization.

        Fallback: extend along lmm->lhm beyond lhm.
        """
        lmm_xy = _as_v2(lmm_xy)
        lhm_xy = _as_v2(lhm_xy)
        if self.lhm_to_llc_vec_ref is not None:
            v = _rot2(self.lhm_to_llc_vec_ref, float(lower_cmd_deg))
            llc = lhm_xy + v
            self.last_llc_xy = llc
            return llc

        u = _unit(lhm_xy - lmm_xy)
        if u is None:
            if self.last_llc_xy is not None:
                return self.last_llc_xy
            self.last_llc_xy = lhm_xy.copy()
            return self.last_llc_xy

        llc = lhm_xy + u * float(self.lhm_to_llc_len)
        self.last_llc_xy = llc
        return llc


def try_infer_from_dxf(
    dxf_path: Path,
    *,
    ba_xy: Vec2,
    slc_xy: Vec2,
    uhm_xy: Vec2,
    lmm_xy: Vec2,
    lhm_xy: Vec2,
    tol: float = 1e-3,
) -> Tuple[float, float, Optional[Vec2]] | None:
    """
    If the DXF contains the two added segments in the reference pose, infer:
    - slc_to_ulc_len from the segment (slc<->ulc) excluding (slc<->ba) and (slc<->uhm)
    - lhm_to_llc_len from the segment (lhm<->llc) excluding (lhm<->lmm)
    """
    lines, _, _, _ = read_dxf_geometry_2d(Path(dxf_path))
    if not lines:
        return None

    ba_xy = _as_v2(ba_xy)
    slc_xy = _as_v2(slc_xy)
    uhm_xy = _as_v2(uhm_xy)
    lmm_xy = _as_v2(lmm_xy)
    lhm_xy = _as_v2(lhm_xy)
    tol = float(tol)

    def _close(a: Vec2, b: Vec2) -> bool:
        return float(np.linalg.norm(a - b)) <= tol

    def _other_endpoint(ln, p: Vec2) -> Vec2 | None:
        if _close(ln.p0, p):
            return ln.p1
        if _close(ln.p1, p):
            return ln.p0
        return None

    slc_ulc_len = None
    lhm_llc_len = None
    lhm_llc_vec_ref = None

    # --- Infer slc->ulc ---
    slc_touching = []
    for ln in lines:
        if _close(ln.p0, slc_xy) or _close(ln.p1, slc_xy):
            slc_touching.append(ln)

    # Need at least 3 segments touching slc to disambiguate:
    # (slc<->uhm), (slc<->ba), (slc<->ulc)
    if len(slc_touching) >= 3:
        slc_ulc_ln = None
        for ln in slc_touching:
            other = _other_endpoint(ln, slc_xy)
            if other is None:
                continue
            if _close(other, ba_xy):
                continue
            if _close(other, uhm_xy):
                continue
            slc_ulc_ln = ln
            break
        if slc_ulc_ln is not None:
            other = _other_endpoint(slc_ulc_ln, slc_xy)
            if other is not None:
                slc_ulc_len = float(np.linalg.norm(other - slc_xy))

    # --- Infer lhm->llc ---
    lhm_touching = []
    for ln in lines:
        if _close(ln.p0, lhm_xy) or _close(ln.p1, lhm_xy):
            lhm_touching.append(ln)

    # Need at least 2 segments touching lhm:
    # (lhm<->lmm) horn, (lhm<->llc) connector
    if len(lhm_touching) >= 2:
        lhm_llc_ln = None
        for ln in lhm_touching:
            other = _other_endpoint(ln, lhm_xy)
            if other is None:
                continue
            if _close(other, lmm_xy):
                continue
            lhm_llc_ln = ln
            break
        if lhm_llc_ln is not None:
            other = _other_endpoint(lhm_llc_ln, lhm_xy)
            if other is not None:
                lhm_llc_len = float(np.linalg.norm(other - lhm_xy))
                lhm_llc_vec_ref = (other - lhm_xy).astype(np.float64, copy=True)

    if slc_ulc_len is None and lhm_llc_len is None:
        return None

    return (
        float(slc_ulc_len) if slc_ulc_len is not None else float(SLC_TO_ULC_LEN_DEFAULT),
        float(lhm_llc_len) if lhm_llc_len is not None else float(LHM_TO_LLC_LEN_DEFAULT),
        lhm_llc_vec_ref,
    )


def init_linkage(
    *,
    dxf_path: Optional[Path],
    ba_xy: Vec2,
    slc_xy: Vec2,
    uhm_xy: Vec2,
    lmm_xy: Vec2,
    lhm_xy: Vec2,
    slc_to_ulc_len_default: float = SLC_TO_ULC_LEN_DEFAULT,
    lhm_to_llc_len_default: float = LHM_TO_LLC_LEN_DEFAULT,
) -> UlcLlcLinkage:
    """
    Create a linkage instance. If `dxf_path` contains the ulc/llc segments, infer lengths.
    Otherwise use the editable defaults above.
    """
    slc_to_ulc = float(slc_to_ulc_len_default)
    lhm_to_llc = float(lhm_to_llc_len_default)
    lhm_to_llc_vec_ref: Optional[Vec2] = None

    if dxf_path is not None and Path(dxf_path).exists():
        inferred = try_infer_from_dxf(
            Path(dxf_path),
            ba_xy=_as_v2(ba_xy),
            slc_xy=_as_v2(slc_xy),
            uhm_xy=_as_v2(uhm_xy),
            lmm_xy=_as_v2(lmm_xy),
            lhm_xy=_as_v2(lhm_xy),
        )
        if inferred is not None:
            slc_to_ulc, lhm_to_llc, lhm_to_llc_vec_ref = inferred

    # If we inferred only length (no vector), synthesize a reference vector that is
    # at least consistent with the fallback direction at the reference pose.
    if lhm_to_llc_vec_ref is None:
        u = _unit(_as_v2(lhm_xy) - _as_v2(lmm_xy))
        if u is not None:
            lhm_to_llc_vec_ref = u * float(lhm_to_llc)

    return UlcLlcLinkage(
        slc_to_ulc_len=slc_to_ulc,
        lhm_to_llc_len=lhm_to_llc,
        lhm_to_llc_vec_ref=lhm_to_llc_vec_ref,
    )
