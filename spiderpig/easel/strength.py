"""Bounded and sustained section checks on the actual profiles.

Use the stronger of a blocked crank and a 120 N push. Then check freeing
a crank jammed on the uncut rim separately. Each in-plane section sees
two rows of forces (jam and sustained), with loaded and empty strokes
concatenated. The space frame adds bending across the plies.
"""

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Any

import numpy as np
from shapely import LineString, Point, Polygon, box, line_merge, unary_union
from shapely.affinity import rotate
from shapely.geometry.base import BaseGeometry

from spiderpig.fork_thin import E, bore, cut_stress

from . import cut, straps, tray
from . import stand as slab
from .frames import CRANK_FACE, DISC, RACE_FACE, G, statics
from .hardware import DISC_YIELD, ELEVATOR_YIELD, LASER_TOL, POST_YIELD, ROD_YIELD, ROOT
from .loads import (
    BAND,
    LINK_PEAK,
    POST_PEAK,
    PUSH,
    SHARE,
    SHARE_J,
    SHARE_P,
    SHARE_S,
    SHARE_W,
    TB,
    TC,
    Stroke,
    clamp,
    cross,
    face_radius,
    mag,
)
from .records import Results
from .stiffness import Stress, lateral, push, rolling_ratio, stand, torsion


def dish(force: float, b: float, a: float, t: float) -> float:
    """Annular plate with zero slope at b and zero radial moment at ring load a."""
    nu = 0.3
    C, D = np.linalg.solve(
        [[1, 1 / b**2], [1 + nu, (nu - 1) / a**2]],
        [-2 * math.log(b) + 1, -2 * (1 + nu) * math.log(a) - (1 - nu)],
    )

    return abs(C - D / b**2 + 2 * math.log(b) + 1) * 6 * force / (8 * math.pi * t**2)


def mesh(design: Any, rows: Results) -> tuple[float, np.ndarray, float, np.ndarray]:
    """Find the first contact beyond each end and its moment arm at the pour stop."""
    sick = design.PART["sickle"]["outline"]

    def pins(phi):
        return [
            design.B
            - design.A
            + design.pol(design.RP, design.PIN_A0 - phi * design.RED + 2 * math.pi * i / design.Z1)
            for i in range(design.Z1)
        ]

    ov, carry = (0, [])
    for a in np.linspace(0, design.STROKE, 161):
        w_ = rotate(sick, a, origin=(0, 0), use_radians=True)
        q = [Point(tuple(p)).buffer(design.PIND / 2, 32) for p in pins(a)]
        ov = max(ov, sum(w_.intersection(x).area for x in q))
        w_ = rotate(sick, a - 0.15 / design.RW * 1.02, origin=(0, 0), use_radians=True)
        carry.append(sum(w_.distance(x) < 0.03 for x in q))

    def hits(a):
        w_ = rotate(sick, a, origin=(0, 0), use_radians=True)
        return max(
            w_.intersection(Point(tuple(p)).buffer(design.PIND / 2, 32)).area for p in pins(a)
        )

    def stop_at(s0, d):
        x = 0.0
        while hits(s0 + d * x) < 0.02 and x < 0.2:
            x += 0.0005
        return x

    overtravel = [stop_at(design.STROKE, 1), stop_at(0, -1)]
    stop_angle = design.STROKE + overtravel[0]
    w_ = rotate(sick, stop_angle + 0.0006, origin=(0, 0), use_radians=True)
    contact = max(
        pins(stop_angle + 0.0006),
        key=lambda p: w_.intersection(Point(tuple(p)).buffer(design.PIND / 2, 32)).area,
    )
    normal = contact / np.hypot(*contact)
    lever = abs(cross(contact - (design.B - design.A), normal))
    wa = (math.atan2(contact[1], contact[0]) - stop_angle) % (2 * math.pi)
    a0w = design.A0 % (2 * math.pi)
    land = math.degrees((wa - a0w) % (2 * math.pi)) * design.RTIP * math.pi / 180
    rows.rule("mesh", ov, "<", 0.02, "mm²", "tooth interference over 161 arm positions")
    rows.rule("carrying", min(carry), ">=", 1, "pins", "after closing backlash")
    rows.rule("stops", overtravel[0], ">", 0.004, "rad", "pour end")
    rows.rule("travel", overtravel[0], "<", 0.04, "rad", "pour end")
    rows.rule("rest_stop", overtravel[1], ">", 0.004, "rad", "rest end")
    pad_order(design, rows, overtravel[1])
    rows.rule("land", land, ">", 3.0, "mm", "uncut rim beyond contact")
    return stop_angle, contact, float(lever), normal


def pad_order(d: Any, rows: Results, rim: float) -> None:
    """Positive angles below rest. Check even the latest permitted pad contact."""
    from scipy.optimize import brentq

    pad = next(h for h in d.HARDWARE if h["key"] == "pads")
    u, v = pad["position"][0]
    shape = pad["solids"][0]
    pad_top = v + shape["h"] / 2

    def touch(top, left, right):
        def gap(angle):
            g = rotate(d.PART["rib"]["outline"], -angle, origin=(0, 0))
            return g.intersection(box(left, -200, right, 100)).bounds[1] - top

        root = brentq(gap, -1.0, 2.0)
        assert not isinstance(root, tuple)
        return root

    h = shape["w"] / 2
    nominal = touch(pad_top, u - h, u + h)
    panel = touch(d.PAN[1], *d.PANEL_U)
    stop = brentq(lambda a: d.arm_angle(-50 - a) + rim, 0, 3)
    assert not isinstance(stop, tuple)
    rows.rule("pad_rest", abs(nominal), "<=", 0.15, "deg", "pad top to rib at rest")
    rows.rule("pad_panel", panel, ">", nominal + 0.15, "deg", "rib to panel after latest pads")
    rows.rule("pad_rim", stop, ">", panel, "deg", "rim after rib to panel")


def two(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.stack([a, b])


def one(f: np.ndarray) -> np.ndarray:
    return two(np.tile(f, (1, 1)), np.zeros((1, 2)))


def add_cut(
    rows: Results,
    part: str,
    poly: Any,
    loads: list,
    t: float,
    step: float = 9.0,
    thick: Any = None,
    what: str = "in-plane bending",
    case: str = "jam",
) -> float:
    f_ = sum(load.force for load in loads)
    m_ = sum(
        cross(np.broadcast_to(np.array(load.at, float), load.force.shape), load.force)
        for load in loads
    )
    if np.abs(f_).max() >= 0.5 or np.abs(m_).max() >= 700:
        raise ValueError(f"Unbalanced section loads on {part}")
    assert all(poly.contains(Point(tuple(load.at))) for load in loads), (
        part,
        case,
        [load.at for load in loads if not poly.contains(Point(tuple(load.at)))],
    )
    # A tangent clipping the very edge of a chin can cover one 0.5 mm
    # sample and enclose every applied load. That free body is unloaded
    # (zero moment over zero inertia). Require a finite governing cut.
    with np.errstate(invalid="ignore"):
        sig, cut = cut_stress(poly, loads, t, step=step, dang=15.0, thick=thick)
    if cut is None or not np.isfinite(sig).all():
        raise ValueError(f"Invalid section on {part}")
    rows.stress(part, what, sig[0].max(), "bend", case)
    if sig[1].max() > 0.05:
        rows.stress(part, what, sig[1].max(), "bend", "sustained")
    return sig[0].max()


def twist(rows: Results, part: str, stress: Stress, case: str = "jam") -> None:
    """Check both surfaces. Rolling shear is weaker across the face grain."""
    rows.stress(part, "twist", stress.face, "shear", case)
    capacity = (1.85 if case == "jam" else 1.25) * rolling_ratio(stress.grain)
    rows.factor(part, "rolling shear", stress.edge, capacity, f"{case}, grain {stress.grain:.2f}°")


def strip(width: float, t: float, moment: float, grain: float) -> Stress:
    stress = Stress()
    stress.twist(width, t, moment, grain)
    return stress


def rib_twist(
    rib: BaseGeometry, start: float, end: float, t: float, moment: float, grain: float
) -> Stress:
    """From K to the glued tab. Across a window the remaining strips
    twist together, so they share torque in proportion to their own J.
    """
    stress = Stress()
    _, low, _, high = rib.bounds
    for u in np.linspace(start, end, math.ceil((end - start) / 0.1) + 1):
        section = line_merge(LineString([(u, low), (u, high)]).intersection(rib))
        strips = [g.length for g in getattr(section, "geoms", [section]) if g.length]
        assert strips, ("tray rib", "twist at", u)
        constants = [torsion(w, t)[0] for w in strips]
        total = sum(constants)
        for w, j in zip(strips, constants, strict=True):
            stress.twist(w, t, moment * j / total, grain)
    return stress


def _crank_width(design: Any) -> float:
    crank = design.PART["crank"]["outline"]
    x = design.CRANK
    return LineString([(x, -100), (x, 100)]).intersection(Polygon(crank.exterior)).length


def crank_deflection(design: Any, ply: float) -> float:
    """Deflection at the post under a 40 N axial knob push, along-grain E = 9 GPa."""
    # The crank is clamped to the outer edge of its lining.
    a = math.dist(design.POST, design.B) - CRANK_FACE[1] / 2
    length = design.CRANK - CRANK_FACE[1] / 2
    return 40 * a * a * (3 * length - a) / (6 * 9000 * _crank_width(design) * ply**3 / 12)


class _Strength:
    """One load envelope and its associated free bodies, shared by the section checks."""

    def __init__(self, stroke: Stroke, grain: cut.Grain) -> None:
        self.stroke = stroke
        self.design = design = stroke.d
        self.rows = rows = Results()
        self.grain = grain
        self.stop_angle, self.contact, lever, self.normal = mesh(design, rows)
        self.middle = {k: (a + b) / 2 for k, (a, b) in design.Z.items()}
        self.plate_z = (design.ZIN + design.ZOUT) / 2
        self.rib_z = (design.Z["rib2"][0] + design.Z["rib"][1]) / 2
        self.wheel_z = (design.Z["wheel"][0] + design.Z["sickle"][1]) / 2
        self.knob_z = design.ZE + 1.6 + design.KNOB / 2
        self.push_torque = max(
            (stroke.maximum + PUSH * stroke.x(577, -86)) * stroke.ratio / design.RED
        )
        self.stop_torque = LINK_PEAK * SHARE_S
        self.stop_force = self.stop_torque / lever
        x, y = design.POST - design.B
        self.post_lever = math.hypot(x, y)
        self.post_direction = np.array([-y, x]) / self.post_lever
        self.post_force = POST_PEAK / self.post_lever * self.post_direction
        self.reactions()
        self.stand_sections()
        self.tray_sections()
        self.wheel_sections()
        self.pins()
        self.drive()
        self.lateral()

    def reactions(self) -> None:
        """Solve a blocked tray or a heel push and verify peak forces by statics."""
        design, rows = self.design, self.rows
        stroke = self.stroke
        Lw = np.array([stroke.cases[stroke.worst[j]][j] for j in range(len(design.TILTS))])
        self.bottles = np.concatenate([Lw, np.zeros((len(design.TILTS), 3))])
        tilts = np.concatenate([design.TILTS, design.TILTS])
        cs2, sn2 = (np.cos(np.radians(tilts)), np.sin(np.radians(tilts)))
        self.count = len(tilts)
        self.ax, self.nx = (np.stack([cs2, sn2], 1), np.stack([-sn2, cs2], 1))

        def wp(u, v):
            return np.stack([design.P[0] + u * cs2 - v * sn2, design.P[1] + u * sn2 + v * cs2], 1)

        tray_pin, link_pin, tray_arm, wheel_arm, direction, self.angles = [
            np.concatenate([q, q])
            for q in (
                stroke.k,
                stroke.c,
                stroke.tray_arm,
                stroke.wheel_arm,
                stroke.direction,
                stroke.angles,
            )
        ]
        lc = (design.A - design.B) / np.hypot(*design.A - design.B)
        tdir = np.array([-lc[1], lc[0]])
        self.con = design.A - lc * design.RW

        def state(jam: bool) -> SimpleNamespace:
            """Envelope the crank jam and heel push, or solve the resting case."""
            sw = SHARE_W if jam else SHARE
            Wb, Wt = (self.bottles[:, 0] * sw, np.full(self.count, stroke.tray_mass * G * sw))
            pb, pt, pp = (
                wp(self.bottles[:, 1], self.bottles[:, 2]),
                wp(*stroke.tray_uv),
                wp(577, -86),
            )
            M0 = Wb * pb[:, 0] + Wt * pt[:, 0]
            Mb = (
                np.maximum(
                    LINK_PEAK * SHARE_J * design.RED * np.abs(tray_arm / wheel_arm),
                    M0 + PUSH * SHARE_P * pp[:, 0],
                )
                if jam
                else M0
            )
            Fh = (Mb - M0) / pp[:, 0]
            g = np.array([0, -1.0])
            Fb, Ft, Fh = (Wb[:, None] * g, Wt[:, None] * g, Fh[:, None] * g)
            Fk = (Mb / np.abs(tray_arm) * np.sign(tray_arm))[:, None] * direction
            Fp = -(Fb + Ft + Fh + Fk)
            Fd = -Fk
            Tw = cross(link_pin - design.A, Fd)
            ft = -Tw / cross(
                np.tile(self.con - design.A, (self.count, 1)), np.tile(tdir, (self.count, 1))
            )

            def tooth(pa):
                return ft[:, None] * tdir + np.abs(ft)[:, None] * math.tan(math.radians(pa)) * lc

            F0, F22 = (tooth(0), tooth(22))
            Fa = np.where((mag(Fd + F0) > mag(Fd + F22))[:, None], -(Fd + F0), -(Fd + F22))
            return SimpleNamespace(
                Fb=Fb,
                Ft=Ft,
                Fh=Fh,
                Fk=Fk,
                Fp=Fp,
                Fd=Fd,
                Fa=Fa,
                Fz=-(Fd + Fa),
                pb=pb,
                pt=pt,
                pp=pp,
                T=np.abs(ft) * design.RP,
                ft=ft,
            )

        self.jam, self.rest = (state(True), state(False))
        j = int(np.argmax(mag(self.jam.Fk)))
        s = self.jam
        pf, _tq, res, _ = statics(
            ["tray", "link", "wheel"],
            [
                ("P", "tray", "ground", design.P),
                ("K", "tray", "link", tray_pin[j]),
                ("C", "link", "wheel", link_pin[j]),
                ("A", "wheel", "ground", design.A),
            ],
            forces=[
                ("tray", s.pb[j], s.Fb[j]),
                ("tray", s.pt[j], s.Ft[j]),
                ("tray", s.pp[j], s.Fh[j]),
            ],
            torques=[("T", "wheel", "ground")],
        )
        for key, reaction in (("K", s.Fk), ("P", s.Fp)):
            delta = abs(np.hypot(*pf[key]) - mag(reaction)[j])
            rows.rule(
                "reaction_" + key,
                delta,
                "<",
                0.1,
                "N",
                "independent equilibrium at peak link force",
            )
        rows.rule("equilibrium", res, "<", 1e-6, "N", "scaled statics residual")
        self.link_force, self.axle_force, self.tooth_jam, self.tooth_rest = (
            mag(self.jam.Fk).max(),
            mag(self.jam.Fa).max(),
            np.abs(self.jam.ft).max(),
            np.abs(self.rest.ft).max(),
        )

    def stand_sections(self) -> None:
        """Apply the reaction arm load to the right plate only, then resolve a jam at the rim."""
        design, rows = self.design, self.rows
        stroke = self.stroke
        hinge = design.HW
        tail = hinge - design.TAIL * design.pol(1, design.ANG_OPEN)
        rear = design.S(*design.FOOT)
        toe = np.array([design.TOE[0], 0.0])
        stand_centre = design.S(330, -105)
        stand_mass = stroke.mass - stroke.tray_mass

        def beam_loads(s: SimpleNamespace, rodT: np.ndarray | None) -> tuple:
            f = {"P": -s.Fp, "A": -s.Fa}
            pts = {
                "P": design.P,
                "A": design.A,
                "B": design.B,
                "POST": design.POST,
                "W": stand_centre,
            }
            if rodT is not None:
                force = np.broadcast_to(rodT / self.post_lever, (self.count,))
                f["POST"] = force[:, None] * self.post_direction
                f["B"] = -s.Fz - f["POST"]
            else:
                f["B"] = -s.Fz
            f["W"] = np.tile([0, -stand_mass * G / 2], (self.count, 1))
            mom = sum(cross(np.tile(pts[k] - rear, (self.count, 1)), f[k]) for k in f)
            V = -mom / (toe - rear)[0]
            Ry = -sum(f[k][:, 1] for k in f) - V
            Rx = -sum(f[k][:, 0] for k in f)
            ft = np.stack([0 * V, V], 1)
            dS = (tail - hinge) / design.TAIL
            nS = np.array([-dS[1], dS[0]])
            Fs = -cross(np.tile(toe - hinge, (self.count, 1)), ft) / design.TAIL
            FsV = Fs[:, None] * nS
            FhV = -(ft + FsV)
            f["H"], f["S"], f["R"] = (-FhV, -FsV, np.stack([Rx, Ry], 1))
            pts.update(H=hinge, S=tail, R=rear)
            return (f, pts, {"toe": ft, "H": FhV, "S": FsV})

        beamW = design.slab(design.beam_poly(False))
        plate_section = unary_union([beamW, design.disc(tail, 7)])
        doubled = plate_section.intersection(design.slab(box(-100, -200, design.INNER_U, 200)))

        self.forces_jam, pts, self.prop_jam = beam_loads(self.jam, np.array(POST_PEAK))
        self.forces_rest, _, self.prop_rest = beam_loads(self.rest, self.rest.T / SHARE)
        self.tail_force, self.hinge_force = (
            mag(self.prop_jam["S"]).max(),
            mag(self.prop_jam["H"]).max(),
        )
        self.plate_stress = 0.0
        left_jam, _, _ = beam_loads(self.jam, None)
        left_rest, _, _ = beam_loads(self.rest, None)
        for side, fj, fs in (("R", self.forces_jam, self.forces_rest), ("L", left_jam, left_rest)):
            self.plate_stress = max(
                self.plate_stress,
                add_cut(
                    rows,
                    "side plate " + side,
                    plate_section,
                    [SimpleNamespace(at=pts[k], force=two(fj[k], fs[k])) for k in fj],
                    design.T,
                    12.0,
                    doubled,
                ),
            )
        # Resolve the residual rim stop moment as a couple into the belly panel.
        self.rim_force = self.stop_force * self.normal
        qa, qb = (design.S(284, -99), design.S(509, -99))
        mleft = -(
            cross(design.A - design.B, -self.rim_force)
            + cross(design.POST - design.B, self.post_force)
        )
        d_ = qb - qa
        fc = mleft * np.array([-d_[1], d_[0]]) / (d_ @ d_)
        self.release_stress = add_cut(
            rows,
            "side plate R",
            plate_section,
            [
                SimpleNamespace(at=design.A, force=one(-self.rim_force)),
                SimpleNamespace(at=design.B, force=one(self.rim_force - self.post_force)),
                SimpleNamespace(at=design.POST, force=one(self.post_force)),
                SimpleNamespace(at=qa, force=one(-fc)),
                SimpleNamespace(at=qb, force=one(fc)),
            ],
            design.T,
            12.0,
            doubled,
            "freeing a crank jammed at the +30 stop",
        )
        prop_section = design.prop_sn(design.prop_rib(False, False), design.ANG_OPEN)
        add_cut(
            rows,
            "prop rib",
            prop_section,
            [
                SimpleNamespace(
                    at=toe + np.array([0, 5]),
                    force=two(self.prop_jam["toe"], self.prop_rest["toe"]),
                ),
                SimpleNamespace(at=hinge, force=two(self.prop_jam["H"], self.prop_rest["H"])),
                SimpleNamespace(at=tail, force=two(self.prop_jam["S"], self.prop_rest["S"])),
            ],
            design.T,
            what="in-plane bending, no help from the arch",
        )

    def tray_sections(self) -> None:
        """Resolve weight between the V seats and the stop on the heel board."""
        design, rows = self.design, self.rows
        stroke = self.stroke

        def toT(f):
            return np.stack([(f * self.ax).sum(1), (f * self.nx).sum(1)], 1)

        FMU = (stroke.tray_uv[0] - 300) / 230

        def rib_loads(s):
            fb = toT(s.Fb)
            u, v = (self.bottles[:, 1], self.bottles[:, 2])
            fx = fb[:, 0]
            n_r = -(fb[:, 1] * (u - 61) - fx * (v + 40)) / (400 - 61)
            n_f = -fb[:, 1] - n_r
            z = 0 * fx
            hl = fx > 0
            return [
                ((0, 0), toT(s.Fp)),
                (design.KT, toT(s.Fk)),
                ((74, -39), np.stack([np.where(hl, z, fx), -n_f], 1)),
                ((400, -95), np.stack([z, -n_r], 1)),
                ((577, -86), np.stack([np.where(hl, fx, z), np.where(hl, -1.19 * fx, z)], 1)),
                ((540, -86), np.stack([z, np.where(hl, 1.19 * fx, z)], 1)),
                ((300, -86), toT(s.Ft) * (1 - FMU)),
                ((530, -86), toT(s.Ft) * FMU),
                ((577, -87), toT(s.Fh)),
            ]

        self.rib_stress = add_cut(
            rows,
            "tray rib",
            design.rib_poly(False),
            [
                SimpleNamespace(at=a[0], force=two(a[1], b[1]))
                for a, b in zip(rib_loads(self.jam), rib_loads(self.rest), strict=False)
            ],
            design.T,
            12.0,
            design.rib_inner(False),
        )

    def wheel_sections(self) -> None:
        """Move the tooth load around the glued wheel, then check one tooth."""
        design, rows = self.design, self.rows
        core = design.wheel_poly(False, False).intersection(
            unary_union([design.disc((0, 0), design.RROOT), design.blade(1)])
        )
        front = design.sickle_poly(False, False)

        def rot(f, a):
            return np.array(
                [f[0] * math.cos(a) - f[1] * math.sin(a), f[0] * math.sin(a) + f[1] * math.cos(a)]
            )

        bw = [0, 0]
        for j in (0, 13, 26, 40, 53, 66, 80):
            a = -self.angles[j]
            q = rot(self.con - design.A, a)
            k_ = np.hypot(*q) / (design.RROOT - 2)
            q = q / k_

            def mk(f, g, j=j, a=a):
                return np.stack([rot(f[j], a)[None], rot(g[j], a)[None]])

            # As in add_cut, reject an invalid governing section.
            with np.errstate(invalid="ignore"):
                sg, cut = cut_stress(
                    core,
                    [
                        SimpleNamespace(
                            at=(0, 0),
                            force=mk(
                                -self.jam.Fd - self.jam.Fz * k_, -self.rest.Fd - self.rest.Fz * k_
                            ),
                        ),
                        SimpleNamespace(at=tuple(design.CR), force=mk(self.jam.Fd, self.rest.Fd)),
                        SimpleNamespace(at=tuple(q), force=mk(self.jam.Fz * k_, self.rest.Fz * k_)),
                    ],
                    design.T,
                    step=9.0,
                    dang=15.0,
                    thick=front,
                )
            assert cut is not None, ("wheel and sickle", tuple(q))
            assert np.isfinite(sg).all(), ("wheel and sickle", tuple(q))
            bw = [max(bw[0], sg[0].max()), max(bw[1], sg[1].max())]
        rows.stress("wheel and sickle", "in-plane bending", bw[0], "bend")
        rows.stress("wheel and sickle", "in-plane bending", bw[1], "bend", "sustained")
        qs = rot(self.contact, -self.stop_angle)
        qs = qs / np.hypot(*qs) * (design.RROOT - 3)
        add_cut(
            rows,
            "wheel and sickle",
            core,
            [
                SimpleNamespace(
                    at=tuple(qs), force=one(-self.stop_force * rot(self.normal, -self.stop_angle))
                ),
                SimpleNamespace(
                    at=(0, 0), force=one(self.stop_force * rot(self.normal, -self.stop_angle))
                ),
            ],
            design.T,
            thick=front,
            what="pin against the uncut rim",
        )
        rows.stress(
            "wheel and sickle",
            "stop pin on the rim's edge",
            self.stop_force / (2 * math.sqrt(design.PIND * 0.5) * 2 * design.T),
            "bear",
        )

        def width(r):
            c = LineString(
                [
                    design.pol(r, a)
                    for a in np.linspace(
                        design.BETA - design.STROKE * 0.6, design.BETA - design.STROKE * 0.35, 2400
                    )
                ]
            ).intersection(design.PART["sickle"]["outline"])
            q = sorted(g.length for g in getattr(c, "geoms", [c]))
            return q[len(q) // 2]

        thickness = 2 * design.T
        rr = np.arange(125.8, 132.0, 0.7)
        wd = {r: width(r) for r in rr}
        tb = max((6 * (rc - r) / (thickness * wd[r] ** 2), 0) for rc in rr for r in rr if r < rc)[0]
        ts = 1 / (thickness * min(wd.values()))
        for force, case in ((self.tooth_jam, "jam"), (self.tooth_rest, "sustained")):
            rows.stress(
                "sector tooth",
                "shear under the outermost contact, one tooth",
                force * ts,
                "shear",
                case,
            )
            rows.stress("sector tooth", "bending", force * tb, "bend", case)
            rows.stress(
                "sector tooth", "pin bearing", force / (design.PIND * 0.7 * thickness), "bear", case
            )

    def pins(self) -> None:
        """Pin bearing, ligament shear, bolt bending and link stability."""
        design, rows = self.design, self.rows
        beam, rib, prop, wheel, linkP = (
            design.PART[k]["outline"] for k in ("plate", "rib", "prop", "wheel", "link")
        )

        def bores(part, poly, c, a, b, t, d):
            b_, sh, lig = bore(poly, c, a, t, t, d)
            rows.stress(part, f"pin bearing d{d:g}", b_.max(), "bear")
            rows.stress(part, f"shear-out, {lig:.0f} mm edge", sh.max(), "shear")
            b_, _, _ = bore(poly, c, b, t, t, d)
            rows.stress(part, "pin bearing", b_.max(), "bear", "sustained")

        pin_diameter = next(h["solids"][1]["od"] for h in design.HARDWARE if h["key"] == "pin_C")
        # Bearing, shear-out, eccentric pin pressure and Euler buckling.
        FAS = np.tile([max(self.axle_force, self.stop_force), 0], (self.count, 1))
        FPO = np.tile(self.post_force, (self.count, 1))
        FBS = np.tile(self.rim_force - self.post_force, (self.count, 1))
        FBw = np.where((mag(self.forces_jam["B"]) > mag(FBS))[:, None], self.forces_jam["B"], FBS)
        bores("tray rib at P, one ply", rib, (0, 0), self.jam.Fp, self.rest.Fp, design.T, 12.7)
        bores("tray rib at K", rib, design.KT, self.jam.Fk, self.rest.Fk, 2 * design.T, design.D38)
        bores("link at K", linkP, (design.LC, 0), self.jam.Fk, self.rest.Fk, design.T, 12.7)
        bores("link at C", linkP, (0, 0), self.jam.Fk, self.rest.Fk, design.T, pin_diameter)
        bores("wheel and sickle at A", wheel, (0, 0), FAS, self.rest.Fa, 2 * design.T, 12.7)
        bores(
            "wheel and sickle at C",
            wheel,
            tuple(design.CR),
            self.jam.Fk,
            self.rest.Fk,
            2 * design.T,
            pin_diameter,
        )
        bores("side plate at A", beam, design.A_S, FAS, self.rest.Fa, 2 * design.T, design.D38)
        bores("side plate at P", beam, (0, 0), self.jam.Fp, self.rest.Fp, 2 * design.T, design.D38)
        bores("side plate at B", beam, design.B_S, FBw, self.forces_rest["B"], 2 * design.T, 12.7)
        bores(
            "side plate at H, one ply",
            beam,
            design.H,
            self.prop_jam["H"],
            self.prop_rest["H"],
            design.T,
            design.D38,
        )
        bores(
            "side plate at the reaction post",
            beam,
            design.POST_S,
            FPO,
            self.forces_rest["POST"],
            2 * design.T,
            design.D38,
        )
        bores(
            "prop rib at H",
            prop,
            (0, 0),
            self.prop_jam["H"],
            self.prop_rest["H"],
            design.T,
            design.D38,
        )
        bores(
            "prop rib tail",
            prop,
            (-design.TAIL, 0),
            self.prop_jam["S"],
            self.prop_rest["S"],
            design.T,
            design.D38,
        )
        rows.stress(
            "side plate",
            "prop slot's end, bearing",
            self.tail_force / (design.D38 * design.T),
            "bear",
        )
        off = self.wheel_z - self.middle["link"]
        rows.stress(
            "wheel and sickle at C",
            "pin's couple in the bore",
            self.link_force / (pin_diameter * 2 * design.T)
            + 6 * self.link_force * off / (pin_diameter * (2 * design.T) ** 2),
            "bear",
        )

        def clamp(part, F, arm_, r_):
            rows.stress(
                part,
                f"pressure under the {2 * r_:.0f} mm washer or head from the overhang",
                4 * F * arm_ / (math.pi * r_**3),
                "bear",
            )

        # Washer pressure uses the moment to the ply centre. Bolt bending
        # starts at the outer support face, on the thread root even if plain.
        root_modulus = math.pi * ROOT**3 / 32
        for key, part, load, z, base, mid, r in (
            (
                "axle A",
                "side plate at A",
                max(self.axle_force, self.stop_force),
                self.wheel_z,
                design.ZOUT + design.T,
                self.plate_z,
                10.2,
            ),
            (
                "pin K",
                "tray rib at K",
                self.link_force,
                self.middle["link"],
                design.Z["rib"][1],
                self.rib_z,
                15.9,
            ),
            (
                "hinge H",
                "side plate at H",
                self.hinge_force,
                self.middle["prop"],
                design.ZOUT,
                self.middle["plate"],
                10.2,
            ),
            (
                "prop tail",
                "prop rib tail",
                self.tail_force,
                self.middle["prop"],
                design.ZOUT,
                self.middle["plate"],
                10.2,
            ),
        ):
            clamp(part, load, z - mid, r)
            rows.factor(
                "steel",
                key + " low-carbon, assumed yield",
                load * (z - base) / root_modulus,
                ELEVATOR_YIELD,
            )
        z = self.middle["reaction"]
        for force, case in (
            (POST_PEAK / self.post_lever, "jam"),
            (self.stroke.high.max() / self.post_lever, "sustained"),
        ):
            rows.stress(
                "side plate at the reaction post",
                "washer pressure",
                4 * force * (z - self.plate_z) / (math.pi * 15.9**3),
                "bear",
                case,
            )
            rows.factor(
                "steel",
                "reaction post root",
                force * (z - design.ZOUT) / root_modulus,
                POST_YIELD,
                case,
            )
        dowel = max(self.tooth_jam / math.cos(math.radians(22)), self.stop_force)
        span = design.Z["flange_out"][0] - design.Z["flange_in"][1]
        rows.factor(
            "steel", "hardened dowel", dowel * span / 4 / (math.pi * design.PIND**3 / 32), 390
        )
        rows.factor("steel", "pin C", self.link_force * off / (math.pi * pin_diameter**3 / 32), 248)
        # 3/8-16 tensile stress area 0.0775 in². Bound torsion by the entire
        # 20 N m at the root even though nut bearing takes a share.
        for case, torque, sigma in (
            ("linkage", max(self.push_torque, LINK_PEAK), 0.0),
            ("tightening", 20000, 20000 / (0.15 * design.D38) / (0.0775 * 25.4**2)),
        ):
            tau = torque / (2 * root_modulus)
            rows.factor(
                "steel", "B7 rod, von Mises", math.hypot(sigma, math.sqrt(3) * tau), ROD_YIELD, case
            )
        Pcr = math.pi**2 * E * (20 * design.T**3 / 12) / design.LC**2
        rows.factor("link", "buckling, thin way, N", self.link_force, Pcr)
        rows.stress(
            "link",
            "net section and 1.5 mm offset",
            self.link_force / ((32 - 15.9) * design.T)
            + self.link_force * 1.5 / (20 * design.T**2 / 6),
            "bend",
        )
        # Gross strip between A and C. The pin bores are checked separately.
        axis = design.CR / design.RARM
        normal = np.array([-axis[1], axis[0]])
        wmin = min(
            LineString([axis * u + normal * v for v in (-100, 100)])
            .intersection(design.blade())
            .length
            for u in np.linspace(0, design.RARM, 90)
        )
        # Chord-normal cuts overstate the thickness at the curved tip.
        # Bound the strip by the concentric round that actually fits at C.
        wmin = min(wmin, 2 * Point(design.CR).distance(design.blade().exterior))
        grain = self.grain.angle(math.degrees(math.atan2(*axis[::-1])), "wheel", "sickle")
        twist(
            rows, "sickle and wheel's arm", strip(wmin, 2 * design.T, self.link_force * off, grain)
        )
        rows.stress(
            "sickle and wheel's arm",
            "across the sheet",
            self.link_force * off / (wmin * (2 * design.T) ** 2 / 6),
            "bend",
        )

    def drive(self) -> None:
        """The brake and clutch share the spring force. Check mean pressure.
        Before bedding, the race edge sees about 12–27 MPa at friction 0.11.
        """
        design, rows = self.design, self.rows
        t = design.T
        metal = {h["key"]: h["solids"] for h in design.HARDWARE}
        x = design.CRANK
        width = _crank_width(design)
        force = LINK_PEAK / x
        twist(
            rows,
            "crank arm",
            strip(
                width, t, force * (self.knob_z - self.middle["crank"]), self.grain.angle(0, "crank")
            ),
        )
        rows.stress("crank arm", "in-plane bending", 6 * LINK_PEAK / (t * width**2), "bend")
        rows.stress(
            "crank hub", "net section at bush", 6 * LINK_PEAK * 56 / (t * (56**3 - 25.1**3)), "bend"
        )
        rows.stress("crank hub", "bush bearing", force / (metal["bush"][1]["od"] * t), "bear")
        # Three leading flats, 2 mm contact each. The rounded nut corner
        # limits the lever against a maximum-width laser cut.
        hole = metal["disc_BC"][0]["hex_id"] + LASER_TOL
        lever = math.sqrt((0.620 * 25.4 / 2) ** 2 - (hole / 2) ** 2)
        for name, torque, depth in (
            ("B", (TB + TC) * (1 + BAND) / 2, DISC),
            ("C", TC * (1 + BAND) / 2, metal["spline"][0]["z1"] - metal["disc_BC"][1]["z0"]),
        ):
            rows.factor("disc " + name, "hex bearing", torque / (3 * 2 * lever * depth), DISC_YIELD)
        # Dry jam alone, 0.20 nut factor, 0.48 mm thread and 0.89 mm face levers.
        preload = 20000 / (0.20 * design.D38)
        rows.factor("spline", "coupling lock", LINK_PEAK, preload * (0.48 + 0.89))
        # Credit one sleeve face at the same dry friction as the jam face.
        mu = 0.89 / face_radius((design.D38, metal["jam"][0]["af"]))
        sleeve = metal["sp54"][0]
        radius = face_radius((sleeve["id"], sleeve["od"]))
        rows.factor("pinion", "pinion clamp", SHARE_J * LINK_PEAK, preload * mu * radius)
        pressure = clamp(0.11)
        for name, face in (("race", RACE_FACE), ("crank", CRANK_FACE)):
            area = math.pi * (face[1] ** 2 - face[0] ** 2) / 4
            # Required coupon proof pressure. Carbontex has no published allowable.
            rows.factor(
                name + " carbon", "bench proof pressure, MPa", pressure / area, 15.0, "sustained"
            )
            if name == "crank":
                rows.stress("crank hub", "washer pressure", pressure / area, "bear", "sustained")
                rows.stress(
                    "crank hub",
                    "washer bond",
                    TC * (1 + BAND) / (2 * area * face_radius(face)),
                    "shear",
                )
        r1, r2 = face_radius(RACE_FACE), face_radius(CRANK_FACE)
        for name, b, a in (
            ("A", design.RP + design.PIND / 2, r1),
            ("B", r1, r2),
            ("C", metal["washer_pack"][0]["od"] / 2, r2),
        ):
            rows.factor(
                "disc " + name, "304 dish", dish(pressure, b, a, DISC), DISC_YIELD, "sustained"
            )
        for torque, case in ((POST_PEAK, "jam"), (self.stroke.high.max(), "sustained")):
            load = torque / self.post_lever
            rows.stress(
                "reaction arm", "outer race bond", torque / (26 * math.pi * 52 * t), "shear", case
            )
            rows.stress(
                "reaction arm",
                "root bending",
                6 * load * (self.post_lever - 34.85) / (t * 18**2),
                "bend",
                case,
            )
            rows.stress("reaction arm", "eye shear-out", load / (2 * t * 6), "shear", case)
            rows.stress("reaction arm", "slot bearing", load / (t * design.S12), "bear", case)
        FP_ = (
            max(self.tooth_jam / math.cos(math.radians(22)), self.stop_force)
            * (self.wheel_z - self.middle["flange_in"])
            / (self.middle["flange_out"] - self.middle["flange_in"])
        )
        rows.stress("pinion flange", "dowel bearing", FP_ / (design.PIND * design.T), "bear")
        rows.stress(
            "pinion flange",
            "dowel to the rim, shear-out",
            FP_ / (2 * (design.FLANGE_R - design.RP - design.PIND / 2) * design.T),
            "shear",
        )
        rows.stress(
            "pinion flange",
            "dowel to the hub, shear-out",
            FP_ / (2 * (design.RP - design.PIND / 2 - 6.4) * design.T),
            "shear",
        )
        rows.stress(
            "pinion flange",
            "epoxy on the steel hub",
            max(self.stop_torque, self.tooth_jam * design.RP)
            / (math.pi * 12.7 * 2 * design.T * 6.35),
            "shear",
        )

    def lateral(self) -> None:
        """Superpose in-plane and eccentric stresses and check lip deflection."""
        design, rows = self.design, self.rows
        FG = stand(design, self.grain)
        LAT, sL = lateral(FG)
        LATQ, _ = lateral(stand(design, self.grain, False, 0))
        for part, o in sL.items():
            rows.stress(part, "50 N sideways", o.across + o.along, "bend")
        jam: dict[str, Stress] = {}

        for shr in ((1, 0.75), (0.75, 1)):
            for j in range(0, self.count, 8):
                v = np.zeros(6 * len(FG.x))
                for sd, sg, q in (("R", 1, shr[0]), ("L", -1, shr[1])):
                    for node, f, z, at in (
                        ("P", -self.jam.Fp[j], self.middle["rib"], design.P),
                        ("A", -self.jam.Fa[j], self.wheel_z, design.A),
                        ("B", -self.jam.Fz[j], self.plate_z + 2, design.B),
                    ):
                        v = v + push(FG, node + sd, [*f * q, 0], [*at, sg * z])
                    if sd == "R":
                        fp = self.forces_jam["POST"][j]
                        v = (
                            v
                            + push(FG, "POR", [*fp, 0], [*design.POST, self.middle["reaction"]])
                            + push(FG, "BR", [*-fp, 0], [*design.B, self.plate_z])
                        )
                FG.stress(FG.solve(v), jam)
        v = np.zeros(6 * len(FG.x))
        for sd, sg in (("R", 1), ("L", -1)):
            v = (
                v
                + push(FG, "A" + sd, [*-self.rim_force, 0], [*design.A, sg * self.wheel_z])
                + push(FG, "B" + sd, [*self.rim_force, 0], [*design.B, sg * (self.plate_z + 2)])
            )
        jam_across = jam["side plate"].across
        freeing: dict[str, Stress] = {}
        release = (
            v
            + push(FG, "POR", [*self.post_force, 0], [*design.POST, self.middle["reaction"]])
            + push(FG, "BR", [*-self.post_force, 0], [*design.B, self.plate_z])
        )
        displacement = FG.solve(release)
        FG.stress(displacement, freeing)
        FG.stress(displacement, jam)
        rows.stress(
            "side plate R",
            "in-plane plus across the sheet, freeing a jammed crank",
            self.release_stress + freeing["side plate"].across,
            "bend",
        )
        rows.stress(
            "side plate R",
            "in-plane plus across the sheet, hard crank or push",
            self.plate_stress + jam_across,
            "bend",
        )
        twist(rows, "side plate R", jam["side plate"])
        for k in ("bridge", "belly panel", "prop header", "apron"):
            rows.stress(k, "bending", jam[k].across + jam[k].along, "bend")
            twist(rows, k, jam[k])
        offset_moment, fV = (self.link_force * (self.middle["link"] - self.rib_z), 0.82)
        rows.stress(
            "tray rib",
            "K's offset across the sheet, plus in-plane",
            offset_moment / (90 * (2 * design.T) ** 2 / 6) + self.rib_stress,
            "bend",
        )
        web = rib_twist(
            design.PART["rib2"]["outline"],
            design.KT[0],
            tray.SIX_SLOT.bounds[0],
            2 * design.T,
            offset_moment * fV,
            self.grain.angle(0, "rib", "rib2"),
        )
        twist(rows, "tray rib", web)
        rows.stress(
            "6 L V",
            "K's couple under its point",
            offset_moment * fV / (design.T * 25**2 / 6),
            "bend",
        )
        rows.stress(
            "6 L V",
            "K's couple in its tab",
            6 * offset_moment * fV / (design.T * tray.SIX_EAR**2),
            "bear",
        )
        rows.rule("lateral", LATQ, "<", 5, "mm", "50 N, loose hinge and pinned tabs")
        rows.rule("glued", LAT, "<", 5, "mm", "50 N, glued")


def strength(stroke: Stroke, grain: cut.Grain | None = None) -> Results:
    """Evaluate every section against the peak linkage torque, in N mm."""
    rows = _Strength(stroke, grain or cut.Grain(cut.nest(stroke.d))).rows
    seats(stroke, rows)
    landing(stroke, rows)
    return rows


def seats(stroke: Stroke, rows: Results) -> None:
    """Bottle weight and the pair of tensions that contain a downhill slide."""
    design = stroke.d
    W6 = stroke.cases["methuselah", 20][0, 0]
    hw_ = design.HB[1] - design.HB[0]
    ZH = hw_ * design.T**2 / 6
    PB = W6 * math.sin(math.radians(50))
    rows.stress(
        "heel board", "the whole 6 L pull at its middle", PB * 204 / 4 / ZH, "bend", "sustained"
    )
    rows.stress(
        "tray rib, inner ply",
        "heel board's ear in its notch",
        PB / 2 / (8 * design.T),
        "bear",
        "sustained",
    )

    for key in design.BOTTLES:
        rows.extend(
            straps.restraints(design, key, stroke.cases[key, 21][-1, 0], straps.routes(key))
        )
    JW = stroke.cases["jeroboam", 20][:, 0].max()
    rows.stress(
        "lift-out V",
        "bending at its point, full 3 L and strap",
        (JW * 0.8 + 2 * straps.BODY_TENSION) / 2 * (107 - 24) / (design.T * 20**2 / 6),
        "bend",
        "sustained",
    )
    rows.stress(
        "6 L V",
        "bending at its point, full 6 L and strap",
        (W6 * 0.8 + 2 * straps.BODY_TENSION) / 2 * (107 - 37) / (design.T * 25**2 / 6),
        "bend",
        "sustained",
    )
    rows.stress(
        "6 L V",
        "across the sheet, half the slide of a 6 L",
        W6 * 0.5 / 2 * 200 / 8 / (25 * design.T**2 / 6),
        "bend",
        "sustained",
    )


# Rounded up from the 6 L sweep. The slow test guards this force envelope.
PAD_PAIR = 676.0  # N
TOP_LINK = 8.03  # N m at the rod


def landing(stroke: Stroke, rows: Results, pair: float = PAD_PAIR) -> None:
    """Momentary landing. No credit for rotational fixity in glued slots."""
    d = stroke.d
    t = d.T
    pad = next(h for h in d.HARDWARE if h["key"] == "pads")
    u = pad["position"][0][0]
    force = pair * SHARE
    shape = pad["solids"][0]
    area = shape["w"] * min(2 * t, shape["z1"] - shape["z0"])
    rows.stress("tray rib", "pad landing pressure", force / area, "bear")
    # Nearest clear span between panel tabs. The strip runs outside the window.
    a, b = slab.PTABS[1][1], slab.PTABS[2][0]
    strip_width = d.Z["plate"][0] - 80
    moment = force * (u - a) * (b - u) / (b - a)
    rows.stress(
        "belly panel", "pad landing between tabs", moment / (strip_width * t**2 / 6), "bend"
    )
    for left, right in slab.PTABS[1:3]:
        reaction = force * ((b - u) if right == a else (u - a)) / (b - a)
        rows.stress(
            "belly panel", "landing tab shear", 1.5 * reaction / ((right - left) * t), "shear"
        )
        rows.stress("side plate", "landing tab bearing", reaction / ((right - left) * t), "bear")
    # Resolve the landing impulse about P. Bound the bottle moment by the
    # whole pad moment, including the tray share, with the rear seat at 400.
    rear = front = 0.0
    for key in d.SIX:
        weight, x, y = stroke.cases[key, 21][0]
        gyration = 76 * (weight / G) ** 0.32
        normal = pair * u * x / (x * x + y * y + gyration**2)
        reaction = (pair * u - normal * 61) / (d.RV_U[key] - 61)
        rear = max(rear, reaction)
        front = max(front, abs(normal - reaction))
    rows.stress(
        "tray rib",
        "landing between rear V and pad",
        force * (u - 400) / (2 * t * 36**2 / 6),
        "bend",
    )
    for name, load, depth, contact, ear, plies in (
        ("6 L V", rear + 2 * straps.BODY_TENSION, 25, 37, tray.SIX_EAR, 2),
        ("neck V", front + 2 * straps.BODY_TENSION, 38, 10, 12, 1),
    ):
        rows.stress(
            name,
            "landing bending at point",
            load / 2 * (107 - contact) / (plies * t * depth**2 / 6),
            "bend",
        )
        rows.stress(name, "landing tab shear", 1.5 * load / 2 / (t * ear), "shear")
        rows.stress("tray rib", name + " landing tab bearing", load / 2 / (2 * t * t), "bear")

    # Check the single ply at both ends of the lower taper.
    seat = d.PART["sixv"]["outline"]
    end = d.PART["doubler"]["outline"].bounds[2]
    support = rear / 2 + straps.BODY_TENSION
    for z, section in ((end, "doubler end"), (84, "taper end")):
        depth = seat.intersection(LineString([(z, -50), (z, 50)])).length
        rows.stress(
            "6 L V",
            f"landing bending at {section}",
            support * (107 - z) / (t * depth**2 / 6),
            "bend",
        )

    # Transfer half the reaction and its moment through each glue patch.
    # Count only the bonded face beyond the alignment hole. Sum triangle
    # moments about its centroid for the polar second moment of area.
    patch = d.PART["doubler"]["outline"].intersection(box(26, -50, end, 50))
    assert isinstance(patch, Polygon), "6 L V glue patch"
    assert not patch.interiors, "6 L V glue patch"
    points = np.asarray(patch.exterior.coords) - patch.centroid.coords[0]
    p, q = points[:-1], points[1:]
    polar = abs(cross(p, q) @ np.sum(p * p + p * q + q * q, axis=1)) / 12
    shear = support / 2 * (1 / patch.area + (107 - patch.centroid.x) * mag(points).max() / polar)
    rows.factor("6 L V", "landing doubler glue shear", shear, 1.85)
