from __future__ import annotations

from typing import Optional

import numpy as np
import numpy.typing as npt

from servo_horns import ServoHorn2D


Vec2 = npt.NDArray[np.float64]


def _v2(x: float, y: float) -> Vec2:
    return np.array([float(x), float(y)], dtype=np.float64)


def _rot2(v: Vec2, angle_deg: float) -> Vec2:
    """Rotate a 2D vector by angle_deg (CCW, degrees)."""
    v = np.asarray(v, dtype=np.float64)
    if v.shape != (2,):
        raise ValueError(f"Expected shape (2,), got {v.shape}")
    th = float(np.deg2rad(float(angle_deg)))
    c = float(np.cos(th))
    s = float(np.sin(th))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]], dtype=np.float64)


def _unit(v: Vec2) -> Vec2 | None:
    n = float(np.linalg.norm(v))
    if n <= 1e-12:
        return None
    return v / n


def _circle_circle_intersections(c0: Vec2, r0: float, c1: Vec2, r1: float) -> tuple[Vec2, Vec2] | None:
    """
    Return the two intersection points of circles (c0,r0) and (c1,r1),
    or None if no (real) intersection exists.
    """
    c0 = np.asarray(c0, dtype=np.float64)
    c1 = np.asarray(c1, dtype=np.float64)
    r0 = float(r0)
    r1 = float(r1)

    d = float(np.linalg.norm(c1 - c0))
    if d <= 1e-12:
        return None
    if d > (r0 + r1) + 1e-12:
        return None
    if d < abs(r0 - r1) - 1e-12:
        return None

    a = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d)
    h2 = r0 * r0 - a * a
    if h2 < 0.0:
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


def _solve_slc_pure(*, uhm_xy: Vec2, slc_ba: any) -> Vec2 | None:
    """
    Pure slc solver matching slc+ba logic without mutating state.
    Uses circle-circle intersections and chooses the point closest to slc_ba.last_slc_xy if present.
    """
    uhm_xy = np.asarray(uhm_xy, dtype=np.float64)
    ba_xy = np.asarray(slc_ba.ba_xy, dtype=np.float64)
    r0 = float(getattr(slc_ba, "uhm_to_slc_len", 0.0))
    r1 = float(getattr(slc_ba, "ba_to_slc_len", 0.0))
    pts = _circle_circle_intersections(uhm_xy, r0, ba_xy, r1)
    if pts is None:
        return None
    p0, p1 = pts
    last = getattr(slc_ba, "last_slc_xy", None)
    if last is not None:
        last = np.asarray(last, dtype=np.float64)
        return p0 if float(np.linalg.norm(p0 - last)) <= float(np.linalg.norm(p1 - last)) else p1

    elbow = str(getattr(slc_ba, "elbow", "down")).lower()
    if elbow not in {"up", "down"}:
        elbow = "down"
    chosen = p0 if float(p0[1]) >= float(p1[1]) else p1
    if elbow == "down":
        chosen = p0 if float(p0[1]) <= float(p1[1]) else p1
    return chosen


def _ulc_from_ba_slc(*, ba_xy: Vec2, slc_xy: Vec2, ulc_llc: any) -> Vec2:
    ba_xy = np.asarray(ba_xy, dtype=np.float64)
    slc_xy = np.asarray(slc_xy, dtype=np.float64)
    u = _unit(slc_xy - ba_xy)
    if u is None:
        return slc_xy.copy()
    length = float(getattr(ulc_llc, "slc_to_ulc_len", 0.0))
    return slc_xy + u * length


def _lhm_from_lower_cmd(*, lower: ServoHorn2D, lower_cmd_deg: float) -> Vec2:
    th = float(np.deg2rad(float(lower.start_angle_deg + float(lower_cmd_deg))))
    return np.asarray(lower.center_xy, dtype=np.float64) + np.array(
        [np.cos(th), np.sin(th)],
        dtype=np.float64,
    ) * float(lower.length)


def _flp_from_llc_ulc_lowercmd(*, llc_xy: Vec2, ulc_xy: Vec2, lower_cmd_deg: float, flp_link: any) -> Vec2:
    llc_xy = np.asarray(llc_xy, dtype=np.float64)
    ulc_xy = np.asarray(ulc_xy, dtype=np.float64)
    vec_local = getattr(flp_link, "llc_to_flp_vec_local", None)
    if vec_local is not None:
        axis = llc_xy - ulc_xy
        ang = float(np.rad2deg(np.arctan2(float(axis[1]), float(axis[0]))))
        return llc_xy + _rot2(np.asarray(vec_local, dtype=np.float64), ang)

    vec_ref = getattr(flp_link, "llc_to_flp_vec_ref", None)
    if vec_ref is not None:
        v = _rot2(np.asarray(vec_ref, dtype=np.float64), float(lower_cmd_deg))
        return llc_xy + v

    u = _unit(llc_xy - ulc_xy)
    length = float(getattr(flp_link, "llc_to_flp_len", 0.0))
    if u is None:
        return llc_xy + np.array([length, 0.0], dtype=np.float64)
    return llc_xy + u * length


def _foot_flat_error_y(foot: any, *, ulc_xy: Vec2, llc_xy: Vec2, flp_xy: Vec2) -> float:
    fb_xy, ff_xy = foot.solve(ulc_xy=ulc_xy, llc_xy=llc_xy, flp_xy=flp_xy)
    return float((ff_xy - fb_xy)[1])


def _lhm_llc_len_from_linkage(ulc_llc_linkage: any) -> float:
    v = getattr(ulc_llc_linkage, "lhm_to_llc_vec_ref", None)
    if v is not None:
        return float(np.linalg.norm(np.asarray(v, dtype=np.float64)))
    return float(getattr(ulc_llc_linkage, "lhm_to_llc_len", 0.0))


def _solve_llc_from_ulc_and_lhm(
    *,
    ulc_xy: Vec2,
    ulc_llc_len: float,
    lhm_xy: Vec2,
    lhm_llc_len: float,
    last_llc_xy: Optional[Vec2],
) -> Vec2 | None:
    """
    Solve llc as intersection of two rigid constraints:
    - |llc - ulc| = ulc_llc_len
    - |llc - lhm| = lhm_llc_len
    """
    ulc_xy = np.asarray(ulc_xy, dtype=np.float64)
    lhm_xy = np.asarray(lhm_xy, dtype=np.float64)
    pts = _circle_circle_intersections(ulc_xy, float(ulc_llc_len), lhm_xy, float(lhm_llc_len))
    if pts is None:
        return None

    p0, p1 = pts
    if last_llc_xy is not None:
        last_llc_xy = np.asarray(last_llc_xy, dtype=np.float64)
        return p0 if float(np.linalg.norm(p0 - last_llc_xy)) <= float(np.linalg.norm(p1 - last_llc_xy)) else p1

    # Deterministic fallback: choose the lower-Y solution (usually "knee down" in this sketch)
    return p0 if float(p0[1]) <= float(p1[1]) else p1


def _solve_cmds_for_flp_target(
    *,
    target_flp_xy: Vec2,
    upper: ServoHorn2D,
    lower: ServoHorn2D,
    slc_ba: any,
    ulc_llc: any,
    flp_link: any,
    foot: any,
    ulc_llc_len: float,
    cmd_min: float,
    cmd_max: float,
    prefer_upper: float,
    prefer_lower: float,
    require_flat: bool = False,
    flat_tol_y: float = 1e-3,
    allow_global: bool = True,
    profile: str = "accurate",
) -> tuple[float, float, float] | None:
    """
    Simple IK: search (upper_cmd, lower_cmd) so flp matches target (least-squares),
    while respecting rigid ulc<->llc and lhm<->llc lengths.
    """
    target = np.asarray(target_flp_xy, dtype=np.float64)
    ulc_llc_len = float(ulc_llc_len)
    lhm_llc_len = _lhm_llc_len_from_linkage(ulc_llc)

    def _score(u_cmd: float, l_cmd: float) -> tuple[float, float, float] | None:
        th_u = float(np.deg2rad(float(upper.start_angle_deg + u_cmd)))
        uhm_xy = np.asarray(upper.center_xy, dtype=np.float64) + np.array(
            [np.cos(th_u), np.sin(th_u)],
            dtype=np.float64,
        ) * float(upper.length)

        slc_xy = _solve_slc_pure(uhm_xy=uhm_xy, slc_ba=slc_ba)
        if slc_xy is None:
            return None
        ba_xy = np.asarray(slc_ba.ba_xy, dtype=np.float64)
        ulc_xy = _ulc_from_ba_slc(ba_xy=ba_xy, slc_xy=slc_xy, ulc_llc=ulc_llc)

        lhm_xy = _lhm_from_lower_cmd(lower=lower, lower_cmd_deg=l_cmd)
        llc_xy = _solve_llc_from_ulc_and_lhm(
            ulc_xy=ulc_xy,
            ulc_llc_len=ulc_llc_len,
            lhm_xy=lhm_xy,
            lhm_llc_len=lhm_llc_len,
            last_llc_xy=getattr(ulc_llc, "last_llc_xy", None),
        )
        if llc_xy is None:
            return None

        flp_xy = _flp_from_llc_ulc_lowercmd(
            llc_xy=llc_xy,
            ulc_xy=ulc_xy,
            lower_cmd_deg=l_cmd,
            flp_link=flp_link,
        )
        if require_flat and abs(_foot_flat_error_y(foot, ulc_xy=ulc_xy, llc_xy=llc_xy, flp_xy=flp_xy)) > float(flat_tol_y):
            return None
        err = float(np.linalg.norm(flp_xy - target))
        return err, float(u_cmd), float(l_cmd)

    def _clamp(v: float) -> float:
        return float(np.clip(v, float(cmd_min), float(cmd_max)))

    best: tuple[float, float, float] | None = None

    def _search(window: float, step: float) -> None:
        nonlocal best
        u0 = float(prefer_upper)
        l0 = float(prefer_lower)
        u_lo, u_hi = _clamp(u0 - window), _clamp(u0 + window)
        us = np.arange(u_lo, u_hi + 0.5 * step, step, dtype=np.float64)
        l_lo, l_hi = _clamp(l0 - window), _clamp(l0 + window)
        ls = np.arange(l_lo, l_hi + 0.5 * step, step, dtype=np.float64)
        for u_cmd in us:
            for l_cmd in ls:
                s = _score(float(u_cmd), float(l_cmd))
                if s is None:
                    continue
                if best is None or s[0] < best[0]:
                    best = s

    def _search_global(step: float) -> None:
        nonlocal best
        us = np.arange(float(cmd_min), float(cmd_max) + 0.5 * step, step, dtype=np.float64)
        ls = np.arange(float(cmd_min), float(cmd_max) + 0.5 * step, step, dtype=np.float64)
        for u_cmd in us:
            for l_cmd in ls:
                s = _score(float(u_cmd), float(l_cmd))
                if s is None:
                    continue
                if best is None or s[0] < best[0]:
                    best = s

    if profile not in {"fast", "accurate"}:
        profile = "accurate"

    if profile == "fast":
        _search(window=12.0, step=3.0)
        if best is None:
            _search(window=30.0, step=4.0)
        if best is None and require_flat and allow_global:
            _search_global(step=10.0)
    else:
        _search(window=25.0, step=2.0)
        if best is None:
            _search(window=80.0, step=4.0)
        if best is None and require_flat and allow_global:
            _search_global(step=6.0)
    if best is None:
        return None

    _, bu, bl = best
    prefer_upper = bu
    prefer_lower = bl
    best = None
    if profile == "fast":
        _search(window=6.0, step=1.0)
    else:
        _search(window=10.0, step=0.5)
    if best is None:
        return None

    err, u_sol, l_sol = best
    return float(u_sol), float(l_sol), float(err)


def _solve_nearest_flat_pose(
    *,
    upper: ServoHorn2D,
    lower: ServoHorn2D,
    slc_ba: any,
    ulc_llc: any,
    flp_link: any,
    foot: any,
    ulc_llc_len: float,
    cmd_min: float,
    cmd_max: float,
    u_des: float,
    l_des: float,
    flat_tol_y: float = 1e-3,
) -> tuple[float, float] | None:
    """
    Find (upper_cmd, lower_cmd) closest to (u_des, l_des) that satisfies:
    - rigid closure (ulc<->llc, lhm<->llc)
    - flat foot (fb<->ff horizontal within flat_tol_y)
    """
    ulc_llc_len = float(ulc_llc_len)
    lhm_llc_len = _lhm_llc_len_from_linkage(ulc_llc)

    def _clamp(v: float) -> float:
        return float(np.clip(v, float(cmd_min), float(cmd_max)))

    def _feasible(u_cmd: float, l_cmd: float) -> bool:
        th_u = float(np.deg2rad(float(upper.start_angle_deg + u_cmd)))
        uhm_xy = np.asarray(upper.center_xy, dtype=np.float64) + np.array(
            [np.cos(th_u), np.sin(th_u)],
            dtype=np.float64,
        ) * float(upper.length)

        slc_xy = _solve_slc_pure(uhm_xy=uhm_xy, slc_ba=slc_ba)
        if slc_xy is None:
            return False
        ba_xy = np.asarray(slc_ba.ba_xy, dtype=np.float64)
        ulc_xy = _ulc_from_ba_slc(ba_xy=ba_xy, slc_xy=slc_xy, ulc_llc=ulc_llc)

        lhm_xy = _lhm_from_lower_cmd(lower=lower, lower_cmd_deg=l_cmd)
        llc_xy = _solve_llc_from_ulc_and_lhm(
            ulc_xy=ulc_xy,
            ulc_llc_len=ulc_llc_len,
            lhm_xy=lhm_xy,
            lhm_llc_len=lhm_llc_len,
            last_llc_xy=getattr(ulc_llc, "last_llc_xy", None),
        )
        if llc_xy is None:
            return False

        flp_xy = _flp_from_llc_ulc_lowercmd(
            llc_xy=llc_xy,
            ulc_xy=ulc_xy,
            lower_cmd_deg=l_cmd,
            flp_link=flp_link,
        )
        return abs(_foot_flat_error_y(foot, ulc_xy=ulc_xy, llc_xy=llc_xy, flp_xy=flp_xy)) <= float(flat_tol_y)

    best: tuple[float, float, float] | None = None

    def _search(window: float, step: float) -> None:
        nonlocal best
        u0 = float(u_des)
        l0 = float(l_des)
        u_lo, u_hi = _clamp(u0 - window), _clamp(u0 + window)
        l_lo, l_hi = _clamp(l0 - window), _clamp(l0 + window)
        us = np.arange(u_lo, u_hi + 0.5 * step, step, dtype=np.float64)
        ls = np.arange(l_lo, l_hi + 0.5 * step, step, dtype=np.float64)
        for u_cmd in us:
            for l_cmd in ls:
                u = float(u_cmd)
                l = float(l_cmd)
                if not _feasible(u, l):
                    continue
                d2 = (u - u0) * (u - u0) + (l - l0) * (l - l0)
                if best is None or d2 < best[0]:
                    best = (float(d2), u, l)

    _search(window=12.0, step=1.0)
    if best is None:
        _search(window=30.0, step=2.0)
    if best is None:
        return None

    _, bu, bl = best
    best = None
    u_des = bu
    l_des = bl
    _search(window=4.0, step=0.5)
    if best is None:
        return float(bu), float(bl)
    _, bu2, bl2 = best
    return float(bu2), float(bl2)


def _flat_tol_from_percent(pct: float) -> float:
    """
    Map flatness percentage -> allowable vertical mismatch (|ff_y - fb_y|).
    100% = very strict, 0% = very tolerant.
    """
    pct = float(np.clip(float(pct), 0.0, 100.0))
    tol_min = 0.5
    tol_max = 25.0
    t = 1.0 - (pct / 100.0)
    return float(tol_min + t * (tol_max - tol_min))
