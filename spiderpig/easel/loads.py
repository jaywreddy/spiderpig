"""Gravitational loads and the load-clamped brake.

Torques are in N mm. Rows in a stroke array follow TILTS. For each bottle,
index 20 starts full but may spill as the tray rises. Both the empty tray and
all 21 fill states contribute to the minimum and maximum at each angle.
"""

from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass
from typing import Any

import numpy as np
from shapely import Point

from .frames import G, bottle_load
from .records import Results, resolve

PLY_KG_MM3 = 680e-9
PUSH = 120.0  # N at the centre of the heel board
SHARE, SHARE_W, SHARE_P, SHARE_J, SHARE_S = 0.52, 0.51, 0.61, 0.57, 0.65
# Harder side's fractions for rest, weight under push, push, crank jam, rim stop.
EFFICIENCY = 0.88
SLIP_NMM = 7000.0
WEAK, STRONG = 0.75, 1.25
SHAFT_RADIUS_MM = 4.25
PITCH_MM = 25.4 / 16
FACE_RADIUS_MM = 25.4
Case = tuple[str, int]


def cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Signed out-of-plane component, broadcasting across load cases."""
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def mag(f: np.ndarray) -> np.ndarray:
    return np.hypot(f[..., 0], f[..., 1])


@dataclass(frozen=True)
class Brake:
    """Uniform pressure on an annular brake and a 60 degree thread.

    Opposite signs of the lead angle apply on tightening and unscrewing.
    A face with less grip than the loosening lever cannot regulate descent.
    """

    bore_mm: float
    face: float = 0.25
    thread: float = 0.15

    @property
    def radius(self) -> float:
        ri, ro = self.bore_mm / 2, FACE_RADIUS_MM
        return 2 / 3 * (ro**3 - ri**3) / (ro**2 - ri**2)

    def lever(self, tighten: bool) -> float:
        lead = math.atan(PITCH_MM / (math.tau * SHAFT_RADIUS_MM))
        friction = math.atan(self.thread / math.cos(math.pi / 6))
        return SHAFT_RADIUS_MM * math.tan(friction + (lead if tighten else -lead))

    @property
    def hold_factor(self) -> float:
        return self.face * self.radius / self.lever(True)

    def lowering(self, shaft_nmm: float) -> float:
        arm = self.face * self.radius
        drag = self.lever(False)
        return shaft_nmm * (arm + drag) / (arm - drag) if arm > drag else math.inf

    def release(self, minimum_nmm: float, crank_weight_nmm: float) -> float:
        """Net torque still needed if the knob's weight aids release."""
        return self.lowering(minimum_nmm) - crank_weight_nmm


def brake_checks(
    bore_mm: float,
    maximum: float,
    minimum: float,
    crank_weight: float,
    slip: float = SLIP_NMM,
    face: float = 0.25,
    thread: float = 0.15,
) -> Results:
    rows = Results()
    brake = Brake(bore_mm, face, thread)
    dry = Brake(bore_mm, face, 0.20)
    glazed = Brake(bore_mm, 0.10, 0.20)
    weak = slip * WEAK
    rows.rule("hold", glazed.hold_factor, ">", 1.4, "x", "glazed faces and dry thread")
    rows.rule("hold_built", brake.hold_factor, ">", 1.4, "x", "as built")
    rows.rule("direction", minimum, ">", 0, "N mm", "minimum gravity torque")
    rows.rule("light", brake.release(minimum, crank_weight), ">", 0, "N mm", "empty tray")
    rows.rule("slip", weak * EFFICIENCY / maximum, ">", 1.08, "x", "weak slip raising")
    for key, model, target in (("lower", brake, 1.15), ("lower_dry", dry, 1.10)):
        need = model.lowering(maximum)
        rows.rule(
            key, weak / need, ">=", target, "x", f"weak slip lowering at {need / 1000:.3f} N m"
        )
    return rows


def wood_mass(d: Any, key: str) -> float:
    return d.PART[key]["outline"].area * d.T * PLY_KG_MM3


def frame_masses(d: Any) -> dict[str, tuple[float, np.ndarray]]:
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
        masses[r["frame"]].append((wood_mass(d, r["part"]), o[0], o[1]))
    for h in d.HARDWARE:
        if not h["qty"]:
            continue
        rows = [h]
        if h["key"] in {"nylock", "washer", "fender1", "ny58", "sp1", "sp34"}:
            rows += [q for q in d.HARDWARE if q["key"].startswith(h["key"] + "_")]
        places = [
            (q["frame"] or "stand", p) for q in rows for p in q["position"] for _ in q["sides"]
        ]
        for frame, p in places:
            masses[frame].append((h["qty"] * h["kg"] / len(places), *p))
    out = {}
    for frame, items in masses.items():
        m, x, y = np.array(items).T
        out[frame] = float(m.sum()), np.array([m @ x, m @ y]) / m.sum()
    return out


class Stroke:
    """World positions, mechanical advantage and force envelopes over the stroke."""

    def __init__(self, design: Any = None):
        d = self.d = resolve(design)
        self.frames = frame_masses(d)
        self.mass = sum(m for m, _ in self.frames.values())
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
        self.empty = self.tray_mass * G * self.x(*self.tray_uv)
        moments = np.array(
            [a[:, 0] * self.x(a[:, 1], a[:, 2]) + self.empty for a in self.cases.values()]
        )
        self.maximum, self.minimum = moments.max(0), moments.min(0)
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

    def crank_weight(self) -> float:
        d = self.d
        moment = sum(
            wood_mass(d, k) * (offset + d.PART[k]["outline"].centroid.x)
            for k, offset in (("hub", 0), ("crank", d.ELB))
        )
        moment += sum(
            h["qty"] * h["kg"] * h["position"][0][0] for h in d.HARDWARE if h["frame"] == "crank"
        )
        # Pair of outer fenders counted with the bulk purchase at K.
        return (moment + 0.018 * d.ELB) * G

    def linkage(self) -> Results:
        d = self.d
        rows = Results()
        angles = np.degrees(
            np.arcsin([abs(self.tray_arm) / mag(self.k - d.P), abs(self.wheel_arm) / d.RARM])
        )
        rows.rule("tilt", angles.min(), ">", 40, "deg", "minimum transmission angle at K or C")
        rows.rule("monotone", np.diff(self.angles).min(), ">", 0, "rad", "arm motion per step")
        return rows
