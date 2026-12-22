"""Gravitational loads and the spring-loaded friction pack.

Torques are in N mm. Rows in a stroke array follow TILTS. For each bottle,
index 20 starts full but may spill as the tray rises. Both the empty tray and
all 21 fill states contribute to the minimum and maximum at each angle.
"""

from __future__ import annotations

import math
from collections import defaultdict
from functools import cache
from typing import Any

import numpy as np
from shapely import Point

from spiderpig import fork_mounts as fm

from .frames import RACE_FACE, G, bottle_load
from .hardware import SPRING_LIMIT
from .plates import radii
from .records import Results, resolve

PLY_KG_MM3 = 680e-9
PUSH = 120.0  # N at the centre of the heel board
SHARE, SHARE_W, SHARE_P, SHARE_J, SHARE_S = 0.52, 0.51, 0.61, 0.57, 0.65
# Harder side's fractions for rest, weight under push, push, crank jam, rim stop.
EFFICIENCY = 0.80
TB, TC, STICTION, BAND = 5600.0, 7000.0, 1.15, 0.10
BEST_EFFICIENCY = 0.88
LINK_PEAK, POST_PEAK = 9000.0, 10000.0  # N mm at the rod
DIFFERENTIAL = 0.07
PITCH_MM = 25.4 / 16

Case = tuple[str, int]


def cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Signed out-of-plane component, broadcasting across load cases."""
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def mag(f: np.ndarray) -> np.ndarray:
    return np.hypot(f[..., 0], f[..., 1])


def face_radius(face: tuple[float, float]) -> float:
    """Mean friction radius under uniform pressure, given ID and OD."""
    a, b = face
    return (b**3 - a**3) / (3 * (b**2 - a**2))


def clamp(mu: float, tb: float = TB) -> float:
    return tb / (2 * mu * face_radius(RACE_FACE))


def ratio_bounds() -> tuple[float, float]:
    """Disc A bears evenly. Average its race radius with the flexing B face."""
    a = face_radius(RACE_FACE)
    ratios = []
    for ply in (500, 1100):
        for carbon in (1000, 10000):
            crank, b = radii(ply, carbon)
            ratios.append(2 * crank / (a + b))
    return min(ratios), max(ratios)


def settings(maximum: float, pushed: float, tb: float = TB, tc: float = TC) -> Results:
    rows = Results()
    kinetic = (1 - BAND) / STICTION
    low, high = ratio_bounds()
    rows.rule(
        "hold", min(tb, tc / high) * kinetic, ">=", 1.15 * maximum, "N mm", "weak kinetic brake"
    )
    rows.rule(
        "raise_clutch",
        tc * kinetic,
        ">=",
        1.1 * maximum / EFFICIENCY,
        "N mm",
        "weak kinetic clutch",
    )
    rows.rule(
        "lower",
        min(tc / tb, low) * (1 - DIFFERENTIAL),
        ">=",
        1.1,
        "x",
        "empty, no gravity assistance",
    )
    for label, ratio in (("minimum", low), ("maximum", high)):
        rows.rule(
            "ratio",
            abs(ratio / (tc / tb) - 1),
            "<=",
            DIFFERENTIAL,
            "fraction",
            f"{label} disc ratio {ratio:.4f} vs setting",
        )
    rows.rule("held_push", (tb + tc) * (1 - BAND), ">=", pushed, "N mm", "120 N at heel, knob held")
    for mu in (0.11, 0.30):
        force = clamp(mu, tb)
        rows.rule("spring_setting", force, "<", SPRING_LIMIT, "N", f"friction {mu:g}")
    return rows


def wood_mass(d: Any, key: str) -> float:
    return d.PART[key]["outline"].area * d.T * PLY_KG_MM3


def mass_points(d: Any) -> dict[str, list[tuple]]:
    """Centre each ply at mid-thickness. Split a purchase across its placements."""
    masses = defaultdict(list)
    for r in d.PLACED:
        c = d.PART[r["part"]]["outline"].centroid
        o = (
            np.array(r["origin"])
            + c.x * np.array(r["x"])
            + c.y * np.array(r["y"])
            + d.T / 2 * np.array(r["t"])
        )
        masses[r["frame"]].append((wood_mass(d, r["part"]), *o))
    for h in d.HARDWARE:
        if not h["qty"]:
            continue
        rows = [
            q
            for q in d.HARDWARE
            if q["key"] == h["key"] or (not q["qty"] and q["key"].rsplit("_", 1)[0] == h["key"])
        ]
        if h["key"] == "bolt_H":
            rows += [q for q in d.HARDWARE if q["key"] == "bolt_tail"]
        places = []
        for q in rows:
            z = (
                (min(s["z0"] for s in q["solids"]) + max(s["z1"] for s in q["solids"])) / 2
                if q["solids"]
                else 0
            )
            for side in q["sides"]:
                places.extend((q["frame"] or "stand", *p, z * (side or 1)) for p in q["position"])
        for frame, x, y, z in places:
            masses[frame].append((h["qty"] * h["kg"] / len(places), x, y, z))
    return masses


def frame_masses(d: Any) -> dict[str, tuple[float, np.ndarray]]:
    masses = mass_points(d)
    out = {}
    for frame, items in masses.items():
        m, x, y, _ = np.array(items).T
        out[frame] = float(m.sum()), np.array([m @ x, m @ y]) / m.sum()
    return out


@cache
def corked(key: str, tilt: int) -> tuple[float, float, float]:
    """Retain the full nominal mass, even beyond the open bottle's spill angle."""
    glass = fm._glass(key)
    u, v, vol = fm._interior(key)
    angle = math.radians(tilt)
    order = np.argsort(u * math.sin(angle) + v * math.cos(angle))
    wine = fm.WINE_L[key] * fm.RHO_WINE * 1e6
    mass = glass["kg"] + wine
    # The approximate magnum cavity is slightly undersized. Use the full
    # cavity centroid and still apply the catalogue fill weight.
    fills = vol[order]
    n = int(np.searchsorted(fills.cumsum(), fm.WINE_L[key] * 1e6)) + 1
    a, b = np.average([u[order[:n]], v[order[:n]]], axis=1, weights=fills[:n])
    return mass * G, (glass["kg"] * glass["com_u"] + wine * a) / mass, wine * b / mass


class Stroke:
    """World positions, mechanical advantage and force envelopes over the stroke."""

    def __init__(self, design: Any = None):
        d = self.d = resolve(design)
        self.frames = frame_masses(d)
        self.mass = sum(m for m, _ in self.frames.values())
        self.z_moment = G * sum(m * z for group in mass_points(d).values() for m, _, _, z in group)
        self.tray_mass, self.tray_uv = self.frames["tray"]
        self.k, self.c = np.array([d.solve(t) for t in d.TILTS]).transpose(1, 0, 2)
        self.angles = np.array([d.arm_angle(t) for t in d.TILTS])
        self.direction = (self.k - self.c) / d.LC
        self.tray_arm = cross(self.k - d.P, self.direction)
        self.wheel_arm = cross(self.c - d.A, self.direction)
        self.ratio = abs(self.wheel_arm / self.tray_arm)
        self.cos, self.sin = np.cos(np.radians(d.TILTS)), np.sin(np.radians(d.TILTS))
        self.cases: dict[Case, np.ndarray] = {("none", 0): np.zeros((len(d.TILTS), 3))}
        for key in d.BOTTLES:
            for i in range(21):
                self.cases[key, i] = np.array([bottle_load(key, int(t), i) for t in d.TILTS])
            self.cases[key, 21] = np.array([corked(key, int(t)) for t in d.TILTS])
        self.empty = self.tray_mass * G * self.x(*self.tray_uv)
        moments = np.array(
            [a[:, 0] * self.x(a[:, 1], a[:, 2]) + self.empty for a in self.cases.values()]
        )
        self.maximum, self.minimum = moments.max(0), moments.min(0)
        # The two loops come off with the bottle. Credit neither of them
        # against self-release on the lightest tray. Keep both at full load.
        straps = next(h for h in d.HARDWARE if h["key"] == "strap")
        removable = straps["kg"] * G * sum(self.x(*p) for p in straps["position"])
        self.minimum = np.minimum(self.minimum, self.empty - removable)
        keys = list(self.cases)
        self.worst = [keys[j] for j in moments.argmax(0)]
        m, (x, y) = self.frames["arm"]
        own = m * G * (x * np.cos(self.angles) - y * np.sin(self.angles))
        self.high = (self.maximum * self.ratio + own) / d.RED
        self.low = (self.minimum * self.ratio + own) / d.RED

    def x(self, u: Any, v: Any) -> np.ndarray:
        return u * self.cos - v * self.sin

    def centre(self, q: dict) -> np.ndarray:
        return (
            sum(
                (
                    m * np.array(self.d.place(Point(*c), *q[f]).coords[0])
                    for f, (m, c) in self.frames.items()
                ),
                np.zeros(2),
            )
            / self.mass
        )

    def linkage(self) -> Results:
        d = self.d
        rows = Results()
        angles = np.degrees(
            np.arcsin([abs(self.tray_arm) / mag(self.k - d.P), abs(self.wheel_arm) / d.RARM])
        )
        rows.rule("tilt", angles.min(), ">", 40, "deg", "minimum transmission angle at K or C")
        rows.rule("monotone", np.diff(self.angles).min(), ">", 0, "rad", "arm motion per step")
        return rows
