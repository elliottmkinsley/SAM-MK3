from __future__ import annotations

import numpy as np
import numpy.typing as npt
from matplotlib.axes import Axes

from kinematics_core import _unit


Vec2 = npt.NDArray[np.float64]


def _circle_from_3pts(p0: Vec2, p1: Vec2, p2: Vec2) -> tuple[Vec2, float] | None:
    """
    Return (center, radius) of circle through 3 points, or None if degenerate.
    """
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    p2 = np.asarray(p2, dtype=np.float64)

    x0, y0 = float(p0[0]), float(p0[1])
    x1, y1 = float(p1[0]), float(p1[1])
    x2, y2 = float(p2[0]), float(p2[1])

    d = 2.0 * (x0 * (y1 - y2) + x1 * (y2 - y0) + x2 * (y0 - y1))
    if abs(d) <= 1e-10:
        return None

    ux = (
        (x0 * x0 + y0 * y0) * (y1 - y2)
        + (x1 * x1 + y1 * y1) * (y2 - y0)
        + (x2 * x2 + y2 * y2) * (y0 - y1)
    ) / d
    uy = (
        (x0 * x0 + y0 * y0) * (x2 - x1)
        + (x1 * x1 + y1 * y1) * (x0 - x2)
        + (x2 * x2 + y2 * y2) * (x1 - x0)
    ) / d
    c = np.array([float(ux), float(uy)], dtype=np.float64)
    r = float(np.linalg.norm(c - p0))
    if not np.isfinite(r) or r <= 1e-9:
        return None
    return c, r


def _wrap_angle_positive(a: float) -> float:
    a = float(a)
    twopi = float(2.0 * np.pi)
    a = a % twopi
    return a + twopi if a < 0.0 else a


def _angle_between_ccw(a0: float, a: float, a1: float) -> bool:
    """
    True if angle 'a' lies on CCW sweep from a0 to a1 (inclusive), on unit circle.
    All inputs in radians.
    """
    a0 = _wrap_angle_positive(a0)
    a = _wrap_angle_positive(a)
    a1 = _wrap_angle_positive(a1)
    if a0 <= a1:
        return a0 - 1e-12 <= a <= a1 + 1e-12
    return a >= a0 - 1e-12 or a <= a1 + 1e-12


def _sample_line(p0: Vec2, p1: Vec2, spacing: float) -> list[Vec2]:
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    d = float(np.linalg.norm(p1 - p0))
    n = max(2, int(np.ceil(d / max(1e-6, float(spacing)))) + 1)
    ts = np.linspace(0.0, 1.0, n, dtype=np.float64)
    return [p0 * (1.0 - t) + p1 * t for t in ts]


def _sample_arc(p0: Vec2, p1: Vec2, *, height: float, spacing: float) -> list[Vec2]:
    """
    Circular arc defined by p0->p1 with a bulge 'height' at the chord midpoint
    along the left-hand normal of the chord. Negative height bulges the other way.
    Falls back to line if degenerate.
    """
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    chord = p1 - p0
    u = _unit(chord)
    if u is None:
        return [p0.copy(), p1.copy()]
    n = np.array([-u[1], u[0]], dtype=np.float64)
    pm = 0.5 * (p0 + p1)
    pc = pm + n * float(height)

    circ = _circle_from_3pts(p0, p1, pc)
    if circ is None:
        return _sample_line(p0, p1, spacing)
    c, r = circ

    a0 = float(np.arctan2(float(p0[1] - c[1]), float(p0[0] - c[0])))
    a1 = float(np.arctan2(float(p1[1] - c[1]), float(p1[0] - c[0])))
    ac = float(np.arctan2(float(pc[1] - c[1]), float(pc[0] - c[0])))

    ccw_ok = _angle_between_ccw(a0, ac, a1)
    if ccw_ok:
        start, end = a0, a1
        sweep = _wrap_angle_positive(end - start)
        thetas = start + np.linspace(
            0.0,
            sweep,
            max(2, int(np.ceil((r * sweep) / max(1e-6, float(spacing)))) + 1),
            dtype=np.float64,
        )
    else:
        start, end = a1, a0
        sweep = _wrap_angle_positive(end - start)
        thetas = start + np.linspace(
            0.0,
            sweep,
            max(2, int(np.ceil((r * sweep) / max(1e-6, float(spacing)))) + 1),
            dtype=np.float64,
        )
        thetas = thetas[::-1]

    pts = [c + np.array([np.cos(t), np.sin(t)], dtype=np.float64) * float(r) for t in thetas]
    pts[0] = p0.copy()
    pts[-1] = p1.copy()
    return pts


def _arc_height_from_signed_amount(
    *,
    p0: Vec2,
    p1: Vec2,
    signed_amount: float,
    max_ratio: float = 0.9,
    expo: float = 1.35,
) -> float:
    """
    Map a signed "arc amount" in [-1, +1] into an absolute bulge height.
    The height scales with chord length so the control feels consistent at different sizes.
    """
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    chord_len = float(np.linalg.norm(p1 - p0))
    if chord_len <= 1e-9:
        return 0.0
    a = float(np.clip(float(signed_amount), -1.0, 1.0))
    s = 1.0 if a >= 0.0 else -1.0
    t = abs(a)
    return float(s * (t**float(expo)) * float(max_ratio) * chord_len)


def _snap_to_existing_vertex(*, ax: Axes, p: Vec2, vertices: list[Vec2], tol_px: float = 10.0) -> Vec2:
    """
    If point p is within tol_px (screen pixels) of an existing vertex, return the exact vertex.
    Otherwise return p unchanged.
    """
    if len(vertices) == 0:
        return np.asarray(p, dtype=np.float64)
    p = np.asarray(p, dtype=np.float64)
    px = np.asarray(ax.transData.transform(p), dtype=np.float64)
    best_i: int | None = None
    best_d2 = float(tol_px) * float(tol_px)
    for i, v in enumerate(vertices):
        v = np.asarray(v, dtype=np.float64)
        vx = np.asarray(ax.transData.transform(v), dtype=np.float64)
        d2 = float(np.sum((vx - px) ** 2))
        if d2 <= best_d2:
            best_d2 = d2
            best_i = i
    if best_i is None:
        return p
    return np.asarray(vertices[best_i], dtype=np.float64).copy()


def _preview_segment_points(
    *,
    p0: Vec2,
    p1: Vec2,
    kind: str,
    arc_height: float,
) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
    """
    Fast preview polyline for the next segment (used on mouse-move).
    Returns (xs, ys).
    """
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    kind = str(kind).lower()
    if kind != "arc":
        return (
            np.array([float(p0[0]), float(p1[0])], dtype=np.float64),
            np.array([float(p0[1]), float(p1[1])], dtype=np.float64),
        )

    chord = p1 - p0
    u = _unit(chord)
    if u is None:
        return (
            np.array([float(p0[0]), float(p1[0])], dtype=np.float64),
            np.array([float(p0[1]), float(p1[1])], dtype=np.float64),
        )
    n = np.array([-u[1], u[0]], dtype=np.float64)
    pm = 0.5 * (p0 + p1)
    pc = pm + n * float(arc_height)
    circ = _circle_from_3pts(p0, p1, pc)
    if circ is None:
        return (
            np.array([float(p0[0]), float(p1[0])], dtype=np.float64),
            np.array([float(p0[1]), float(p1[1])], dtype=np.float64),
        )
    c, r = circ

    a0 = float(np.arctan2(float(p0[1] - c[1]), float(p0[0] - c[0])))
    a1 = float(np.arctan2(float(p1[1] - c[1]), float(p1[0] - c[0])))
    ac = float(np.arctan2(float(pc[1] - c[1]), float(pc[0] - c[0])))
    ccw_ok = _angle_between_ccw(a0, ac, a1)

    npts = 30
    if ccw_ok:
        start, end = a0, a1
        sweep = _wrap_angle_positive(end - start)
        thetas = start + np.linspace(0.0, sweep, npts, dtype=np.float64)
    else:
        start, end = a1, a0
        sweep = _wrap_angle_positive(end - start)
        thetas = (start + np.linspace(0.0, sweep, npts, dtype=np.float64))[::-1]

    xs = c[0] + np.cos(thetas) * float(r)
    ys = c[1] + np.sin(thetas) * float(r)
    xs[0], ys[0] = float(p0[0]), float(p0[1])
    xs[-1], ys[-1] = float(p1[0]), float(p1[1])
    return xs.astype(np.float64), ys.astype(np.float64)
