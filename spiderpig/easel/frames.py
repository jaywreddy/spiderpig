"""Planar frame transforms and statics. Millimetres, newtons, N mm. Angles in radians
except bottle tilt. The origin is on the table directly below the fixed lip.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from functools import cache
from typing import Any

import numpy as np
from shapely import Point, box, unary_union
from shapely.affinity import affine_transform, rotate, translate

from spiderpig import cradle_budget_clearance as bc
from spiderpig import fork_mounts as fm

P = np.array([0.0, 550.0])
TILTS = np.arange(-50, 31)
G = 9.81
BOTTLES = {b.key: b for b in bc.BOTTLES}


def world(u: float, v: float, tilt: float) -> np.ndarray:
    t = math.radians(tilt)
    return P + np.array([u * math.cos(t) - v * math.sin(t), u * math.sin(t) + v * math.cos(t)])


@cache
def bottle_load(key: str, tilt: float, i: int) -> tuple[float, float, float]:
    """(weight N, u, v) of glass + wine at fill index i (0..20) after spilling at this tilt."""
    if key == "none":
        return 0.0, 0.0, 0.0
    gl = fm._glass(key)
    L, u, v = fm._wine(key, int(tilt))[1][i]
    m = L * fm.RHO_WINE * 1e6
    M = gl["kg"] + m
    return M * G, (gl["kg"] * gl["com_u"] + m * u) / M, m * v / M


def cc(a: np.ndarray, ra: float, b: np.ndarray, rb: float, side: int) -> np.ndarray:
    """Circle-circle intersection; side=+1 left of a->b, -1 right. Raises ValueError if none."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    L = np.hypot(*d)
    x = (L * L + ra * ra - rb * rb) / (2 * L)
    h2 = ra * ra - x * x
    if h2 < 0:
        raise ValueError(f"no intersection (h2={h2:.1f})")
    e = d / L
    return a + x * e + side * math.sqrt(h2) * np.array([-e[1], e[0]])


def statics(
    bodies: list[str],
    pins: list[tuple],
    forces: Sequence[tuple] = (),
    moments: Sequence[tuple] = (),
    torques: Sequence[tuple] = (),
    lines: Sequence[tuple] = (),
) -> tuple[dict[str, tuple[float, float]], dict[str, float], float, int]:
    """Solve for planar pin reactions, couples and line forces by least squares.

    Each body has two force rows and one moment row. A pin pushes on the first
    body and pulls on the second. A positive line force pulls both ends together.
    Ground contributes no equations. The last outputs are the maximum scaled
    residual and number of redundant unknowns.
    """
    idx = {b: 3 * i for i, b in enumerate(bodies)}
    n = 2 * len(pins) + len(torques) + len(lines)
    A = np.zeros((3 * len(bodies), n))
    r = np.zeros(3 * len(bodies))
    S = 100.0  # length scale

    def add(b, xy, col_fx, col_fy, sgn):
        if b == "ground":
            return
        k = idx[b]
        A[k, col_fx] += sgn
        A[k + 1, col_fy] += sgn
        A[k + 2, col_fx] += -sgn * xy[1] / S
        A[k + 2, col_fy] += sgn * xy[0] / S

    for j, (_, a, b, xy) in enumerate(pins):
        add(a, xy, 2 * j, 2 * j + 1, 1)
        add(b, xy, 2 * j, 2 * j + 1, -1)
    o = 2 * len(pins)
    for j, (_, a, b) in enumerate(torques):
        if a != "ground":
            A[idx[a] + 2, o + j] += 1 / S
        if b != "ground":
            A[idx[b] + 2, o + j] -= 1 / S
    o += len(torques)
    for j, (_, a, pa, b, pb) in enumerate(lines):
        e = np.subtract(pb, pa)
        e = e / np.hypot(*e)
        for body, p, s in ((a, pa, 1), (b, pb, -1)):
            if body == "ground":
                continue
            k = idx[body]
            f = s * e
            A[k : k + 2, o + j] += f
            A[k + 2, o + j] += (p[0] * f[1] - p[1] * f[0]) / S
    for b, p, f in forces:
        if b == "ground":
            continue
        k = idx[b]
        r[k : k + 2] += f
        r[k + 2] += (p[0] * f[1] - p[1] * f[0]) / S
    for b, m in moments:
        r[idx[b] + 2] += m / S
    x, _, rank, _ = np.linalg.lstsq(A, -r, rcond=None)
    res = float(np.abs(A @ x + r).max())
    pf = {p[0]: (float(x[2 * j]), float(x[2 * j + 1])) for j, p in enumerate(pins)}
    names = [t[0] for t in torques] + [ln[0] for ln in lines]
    return pf, {nm: float(x[2 * len(pins) + j]) for j, nm in enumerate(names)}, res, n - int(rank)


def receiver(d: float = 240.0, h: Any = 300.0, x: float = 0.0, base: float = 0.0) -> np.ndarray:
    return np.array(
        [(x - d / 2, base), (x + d / 2, base), (x + d / 2, base + h), (x - d / 2, base + h)]
    )


SLEEVE_BORE = 12.9  # dress .507 tube to 12.70 before assembly
T = 6.2  # every piece is one 6.2 mm birch sheet
SLAB = math.radians(-50)


def S(u: float, v: float) -> np.ndarray:
    return world(u, v, -50.0)


def Sinv(p: Any) -> tuple[float, float]:
    d = np.asarray(p, float) - P
    c, s = math.cos(SLAB), math.sin(SLAB)
    return d[0] * c + d[1] * s, -d[0] * s + d[1] * c


def pol(r: float, a: float) -> np.ndarray:
    return np.array([r * math.cos(a), r * math.sin(a)])


def place(g: Any, x: float, y: float, ang: float) -> Any:
    c, s = math.cos(ang), math.sin(ang)
    return affine_transform(g, [c, -s, s, c, x, y])


def tray(g: Any, tilt: float) -> Any:
    return place(g, P[0], P[1], math.radians(tilt))


def slab(g: Any) -> Any:
    return tray(g, -50)


def disc(p: Any, r: float) -> Any:
    return Point(tuple(p)).buffer(r, 48)


def cap(p: Any, r: float, q: Any, s: float) -> Any:
    return unary_union([disc(p, r), disc(q, s)]).convex_hull


# fill inside corners
def fillet(g: Any, r: float) -> Any:
    return g.buffer(r, 32).buffer(-r, 32)


# round outside corners
def round_(g: Any, r: float) -> Any:
    return g.buffer(-r, 32).buffer(r, 32)


def holes(g: Any, hs: list) -> Any:
    return g.difference(unary_union([Point(tuple(p)).buffer(d / 2, 48) for p, d in hs]))


def big(g: Any) -> Any:
    return max(getattr(g, "geoms", [g]), key=lambda q: q.area)


def strand(pts: list, rs: list) -> Any:
    return unary_union(
        [cap(a, ra, b, rb) for a, b, ra, rb in zip(pts, pts[1:], rs, rs[1:], strict=False)]
    )


def square(p: Any, w: float, a: float = 0.0) -> Any:
    return translate(rotate(box(-w / 2, -w / 2, w / 2, w / 2), math.degrees(a), origin=(0, 0)), *p)


Z = {
    "rib2": (101.0, 107.2),
    "rib": (107.2, 113.4),
    "plate2": (118.4, 124.6),
    "plate": (124.6, 130.8),
    "boss": (130.8, 137.0),
    "prop": (132.45, 138.65),
    "arch": (131.5, 157.0),
    "flange_in": (132.9, 139.1),
    "link": (135.0, 141.2),
    "wheel": (143.5, 149.7),
    "sickle": (149.7, 155.9),
    "flange_out": (157.7, 163.9),
}
DISC, CARBON, RACE = 0.125 * 25.4, 0.76, 15.0
RACE_FACE = (27.2, 31.0)
CRANK_FACE = (32.0, 42.0)
DISC_A = Z["flange_out"][1] + 0.025  # epoxy bed
CSK = DISC_A + DISC + CARBON
DISC_B = CSK + RACE + CARBON
CRANK_Z = DISC_B + DISC + CARBON
DISC_C = CRANK_Z + T + CARBON
Z["reaction"] = (CSK + (RACE - T) / 2, CSK + (RACE + T) / 2)
Z["crank"] = (CRANK_Z, CRANK_Z + T)
# side plate, inside and outside face
ZIN, ZOUT = Z["plate2"][0], Z["plate"][1]

for key, (lo, hi) in Z.items():
    if key != "arch":  # transverse board, not a ply slot
        assert math.isclose(hi - lo, T), key
