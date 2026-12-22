"""Space frame model of the glued stand. Coordinates in mm, loads in N."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from shapely import LineString

from spiderpig.fork_thin import E

GW = 620.0  # in-plane shear modulus, MPa


class Frame:
    """Six DOF per node. Beam axes use each sheet's normal and its centreline.

    Connectors constrain selected translations or rotations at a physical
    offset from the node. That offset transmits the bolt's bending couple.
    """

    def __init__(self) -> None:
        self.x, self.id, self.el, self.lk = ([], {}, [], [])

    def node(self, name: str, p: Any) -> None:
        self.id[name] = len(self.x)
        self.x.append(np.array(p, float))

    def bar(
        self,
        a: str,
        b: str,
        normal: Any,
        w: float,
        t: float,
        part: str,
        mod: float = 1.0,
        sec: tuple | None = None,
    ) -> None:
        self.el.append((self.id[a], self.id[b], np.array(normal, float), w, t, part, mod, sec))

    def link(self, a: str, b: str | None, p: Any, k: list) -> None:
        self.lk.append(
            (self.id[a], self.id[b] if b else None, np.array(p, float), np.array(k, float))
        )

    def build(self) -> Frame:
        size = 6 * len(self.x)
        K = np.zeros((size, size))
        self.ke = []
        for a, b, normal, w, t, part, mod, sec in self.el:
            d = self.x[b] - self.x[a]
            L = np.sqrt(d @ d)
            e = d / L
            nn = normal - normal @ e * e
            nn /= np.linalg.norm(nn)
            R = np.array([e, np.cross(nn, e), nn])
            Ar, In, Ic, J = sec or (
                w * t,
                t * w**3 / 12,
                w * t**3 / 12,
                w * t**3 / 3 * (1 - 0.63 * t / w),
            )
            k = np.zeros((12, 12))
            for i, v in ((0, E * mod * Ar / L), (3, GW * mod * J / L)):
                k[i, i] += v
                k[i + 6, i + 6] += v
                k[i, i + 6] -= v
                k[i + 6, i] -= v
            for y, th, inertia, sg in ((1, 5, In, 1), (2, 4, Ic, -1)):
                f = E * mod * inertia / L**3
                ix = [y, th, y + 6, th + 6]
                k[np.ix_(ix, ix)] += f * np.array(
                    [
                        [12, 6 * L * sg, -12, 6 * L * sg],
                        [6 * L * sg, 4 * L * L, -6 * L * sg, 2 * L * L],
                        [-12, -6 * L * sg, 12, -6 * L * sg],
                        [6 * L * sg, 2 * L * L, -6 * L * sg, 4 * L * L],
                    ]
                )
            Q = np.kron(np.eye(4), R)
            ix = np.r_[6 * a : 6 * a + 6, 6 * b : 6 * b + 6]
            K[np.ix_(ix, ix)] += Q.T @ k @ Q
            self.ke.append((ix, k @ Q, (Ar, In, Ic, J), w, t, part, sec is None))
        for a, b, p, kk in self.lk:

            def Bm(i: int, p: np.ndarray = p) -> np.ndarray:
                r = p - self.x[i]
                M = np.eye(6)
                M[:3, 3:] = -np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
                return M

            BB = np.zeros((6, size))
            BB[:, 6 * a : 6 * a + 6] = Bm(a)
            if b is not None:
                BB[:, 6 * b : 6 * b + 6] -= Bm(b)
            K += BB.T @ (kk[:, None] * BB)
        self.K = K
        return self

    def solve(self, F: Any) -> np.ndarray:
        return np.linalg.solve(self.K, F)

    def stress(self, u: np.ndarray) -> dict[str, list[float]]:
        out = {}
        for ix, kq, (Ar, In, Ic, J), w, t, part, rect in self.ke:
            q = kq @ u[ix]
            o = out.setdefault(part, [0, 0, 0])
            if rect:
                o[0] = max(o[0], max(abs(q[4]), abs(q[10])) * t / 2 / Ic)
                o[1] = max(o[1], max(abs(q[5]), abs(q[11])) * w / 2 / In + abs(q[0]) / Ar)
                o[2] = max(o[2], abs(q[3]) * t / J)
        return out


UF, UR = (286.0, 505.0)


def stand(design: Any, glued: bool = True, KR: float = 1e9) -> Frame:
    """Model the stand, panel and comb-jointed arch, allowing loose tabs and hinge."""
    middle = {k: (a + b) / 2 for k, (a, b) in design.Z.items()}
    plate_z = (design.ZIN + design.ZOUT) / 2
    tail = design.HW - design.TAIL * design.pol(1, design.ANG_OPEN)
    toe = np.array([design.TOE[0], 0.0])
    F = Frame()
    zb, zp, KK, ez = (plate_z, middle["prop"], 1000000.0, (0, 0, 1))

    def weak(w):
        return None if glued else (w * design.T, design.T * w**3 / 12, 1.0, 100.0)

    sl = {
        "P": (0, 0),
        "G": tuple(design.BRIDGE_C),
        "A": design.A_S,
        "B": design.B_S,
        "T1": design.N["T1"],
        "M1": (340, -30),
        "T2": design.N["T2"],
        "H": design.H,
        "PO": design.POST_S,
        "C0": (UF, -108),
        "L0": (330, -108),
        "C1": (388, -108),
        "L1": (420, -108),
        "C2": (453, -108),
        "C3": (UR, -108),
        "L2": (552, -106),
        "T3": (560, -26),
        "R": design.FOOT,
        "S": (
            design.H[0] + design.TAIL * math.cos(design.TAIL_OPEN),
            design.H[1] + design.TAIL * math.sin(design.TAIL_OPEN),
        ),
    }
    mem = [
        ("P", "A", 35),
        ("P", "G", 38),
        ("G", "B", 46),
        ("A", "B", 41),
        ("A", "T1", 30),
        ("B", "T1", 24),
        ("B", "PO", 34),
        ("PO", "C0", 28),
        ("C0", "L0", 26),
        ("L0", "C1", 26),
        ("C1", "L1", 26),
        ("L1", "C2", 26),
        ("C2", "C3", 26),
        ("C3", "L2", 26),
        ("T1", "M1", 31),
        ("M1", "S", 29),
        ("S", "T2", 26),
        ("S", "H", 60),
        ("H", "L1", 50),
        ("H", "T2", 21),
        ("L2", "T3", 18),
        ("T2", "T3", 25),
        ("L2", "R", 23),
        ("T3", "R", 22),
        ("H", "C1", 30),
    ]
    vn = [math.cos(math.radians(40)), math.sin(math.radians(40)), 0]
    for sd, sg in (("R", 1), ("L", -1)):
        for k, (u, v) in sl.items():
            F.node(k + sd, [*design.S(u, v), sg * zb])
        for a, b, w in mem:
            F.bar(
                a + sd,
                b + sd,
                ez,
                w,
                2 * design.T if max(sl[a][0], sl[b][0]) <= design.INNER_U + 16 else design.T,
                "side plate",
            )
        for k, u, nd, w in (
            ("F", UF, "C0", 40),
            ("M", 330.0, "L0", 26),
            ("N", 453.0, "C2", 26),
            ("E", UR, "C3", 40),
        ):
            F.node("w" + k + sd, [*design.S(u, -109), sg * 99.0])
            F.bar(nd + sd, "w" + k + sd, vn, w, design.T, "belly panel", 1.0, weak(w))
        for a, b in (("F", "M"), ("M", "N"), ("N", "E")):
            F.bar("w" + a + sd, "w" + b + sd, vn, 38, design.T, "belly panel")
    F.bar("wFR", "wFL", vn, 40, design.T, "belly panel")
    F.bar("wER", "wEL", vn, 50, design.T, "belly panel")
    F.bar(
        "GR",
        "GL",
        [math.cos(math.radians(10)), math.sin(math.radians(10)), 0],
        40,
        design.T,
        "bridge",
        1.0,
        weak(40),
    )

    def leg(s_):
        ln = LineString([(s_, -60), (s_, design.NP)]).intersection(design.prop_rib(True, False))
        iv = [(g.bounds[1], g.bounds[3]) for g in getattr(ln, "geoms", [ln]) if g.length > 0]
        w_ = design.LEGW if s_ > design.HEAD[1] + 20 else 45.0
        pcs = [
            (
                (b_ - a_) * design.T,
                (a_ + b_) / 2,
                zp,
                design.T * (b_ - a_) ** 3 / 12,
                (b_ - a_) * design.T**3 / 12,
            )
            for a_, b_ in iv
        ] + [
            (
                w_ * design.T,
                design.NP + design.T / 2,
                157 - w_ / 2,
                w_ * design.T**3 / 12,
                design.T * w_**3 / 12,
            )
        ]
        Ar = sum(p[0] for p in pcs)
        nc = sum(p[0] * p[1] for p in pcs) / Ar
        zc = sum(p[0] * p[2] for p in pcs) / Ar
        return (
            Ar,
            sum(p[3] + p[0] * (p[1] - nc) ** 2 for p in pcs),
            sum(p[4] + p[0] * (p[2] - zc) ** 2 for p in pcs),
            sum(((b_ - a_) * design.T**3 / 3 for a_, b_ in iv)) + w_ * design.T**3 / 3,
        )

    def pc_(s_, n_=20.0):
        return (
            design.HW
            + s_ * design.pol(1, design.ANG_OPEN)
            + n_ * np.array([math.sin(design.ANG_OPEN), -math.cos(design.ANG_OPEN)])
        )

    for sd, sg in (("R", 1), ("L", -1)):
        F.node("p0" + sd, [*design.HW, sg * zp])
        F.node("pt" + sd, [*tail, sg * zp])
        F.bar("p0" + sd, "pt" + sd, ez, 26, design.T, "prop rib")
        prev = "p0" + sd
        for i, s_ in enumerate((67, 120, 180, 240, design.TOE_S)):
            F.node(f"p{i + 1}{sd}", [*pc_(s_), sg * zp])
            F.bar(
                prev,
                f"p{i + 1}{sd}",
                ez,
                40,
                design.T,
                "prop leg",
                1.0,
                leg(min(s_, 285)) if i else leg(40),
            )
            prev = f"p{i + 1}{sd}"
        F.node("toe" + sd, [*toe, sg * zp])
        F.bar(prev, "toe" + sd, ez, 25, design.T, "prop leg", 5.0)
        F.link("H" + sd, "p0" + sd, [*design.HW, sg * 131.6], [KK, KK, KK, KR, KR, 0])
        F.link("S" + sd, "pt" + sd, [*tail, sg * 130], [KK, KK, 0, 0, 0, 0])
    F.bar(
        "p1R",
        "p1L",
        [math.sin(design.ANG_OPEN), -math.cos(design.ANG_OPEN), 0],
        design.HEAD[1] - design.HEAD[0],
        design.T,
        "prop header",
    )
    F.link("PR", "PL", [*design.P, 0], [0, 0, 100000.0, 0, 0, 0])
    for sd in "RL":
        F.link("toe" + sd, None, F.x[F.id["toe" + sd]], [10000.0, 1000000.0, 1000000.0, 0, 0, 0])
        F.link("R" + sd, None, F.x[F.id["R" + sd]], [1000000.0, 1000000.0, 1000000.0, 0, 0, 0])
    return F.build()


def push(F: Frame, name: str, f: Any, at: Any) -> np.ndarray:
    i = F.id[name]
    v = np.zeros(6 * len(F.x))
    v[6 * i : 6 * i + 3] = f
    v[6 * i + 3 : 6 * i + 6] = np.cross(np.array(at) - F.x[i], f)
    return v


def lateral(F: Frame) -> tuple[float, dict]:
    u = F.solve(sum(push(F, "P" + q, [0, 0, 25.0], F.x[F.id["P" + q]]) for q in "RL"))
    return (float(u[6 * F.id["PR"] + 2]), F.stress(u))
