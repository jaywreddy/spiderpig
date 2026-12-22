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
from shapely import LineString, Point, box, unary_union
from shapely.affinity import rotate

from spiderpig.fork_thin import E, bore, cut_stress

from .frames import G, statics
from .loads import (
    PUSH,
    SHARE,
    SHARE_J,
    SHARE_P,
    SHARE_S,
    SHARE_W,
    SLIP_NMM,
    STRONG,
    Brake,
    Stroke,
    cross,
    mag,
)
from .records import Results
from .stiffness import lateral, push, stand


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
    rows.rule("land", land, ">", 3.0, "mm", "uncut rim beyond contact")
    return stop_angle, contact, float(lever), normal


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
        [load.at for load in loads if not poly.contains(Point(tuple(load.at)))],
    )
    # A tangent clipping the very edge of a chin can cover one 0.5 mm
    # sample and enclose every applied load. That free body is unloaded
    # (zero moment over zero inertia). Require a finite governing cut.
    with np.errstate(invalid="ignore"):
        sig, cut = cut_stress(poly, loads, t, step=step, dang=15.0, thick=thick)
    if cut is None or not np.isfinite(sig).all():
        raise ValueError(f"Invalid section on {part}")
    rows.stress(part, what, sig[0].max(), "bend")
    if sig[1].max() > 0.05:
        rows.stress(part, what, sig[1].max(), "bend", "sustained")
    return sig[0].max()


class _Strength:
    """One load envelope and its associated free bodies, shared by the section checks."""

    def __init__(self, stroke: Stroke, slip: float) -> None:
        self.stroke = stroke
        self.design = design = stroke.d
        self.rows = rows = Results()
        self.stop_angle, self.contact, lever, self.normal = mesh(design, rows)
        self.strong = slip * STRONG
        brake = Brake(design.D_RATCHET)
        self.inner_radius, face_radius = brake.bore_mm / 2, brake.radius
        self.middle = {k: (a + b) / 2 for k, (a, b) in design.Z.items()}
        self.plate_z = (design.ZIN + design.ZOUT) / 2
        self.rib_z = (design.Z["rib2"][0] + design.Z["rib"][1]) / 2
        self.wheel_z = (design.Z["wheel"][0] + design.Z["sickle"][1]) / 2
        self.knob_z = design.ZE + 1.6 + design.KNOB / 2
        self.push_torque = max(
            (stroke.maximum + PUSH * stroke.x(577, -86)) * stroke.ratio / design.RED
        )
        # At a jam the pawl can see the stored torque plus a second crank pull.
        release_torque = 2 * self.strong
        self.stop_torque = self.strong * SHARE_S
        self.stop_force = self.stop_torque / lever
        self.release_force = release_torque / design.PAWL_R
        clamp_load = max(self.push_torque, self.strong) / (brake.face * face_radius)
        rows.stress(
            "ratchet",
            "brake pressure on its faces",
            clamp_load / (math.pi * (25.4**2 - self.inner_radius**2)),
            "bear",
        )
        face = next(h["solids"][0] for h in design.HARDWARE if h["key"] == "brake_face")
        # Nominal model rounds 1/8 inch up to the nearest tenth.
        stress = dish(clamp_load, design.S12 / 2, face_radius, min(3.175, face["z1"] - face["z0"]))
        rows.factor("steel", "inner brake face without flange support", stress, 390.0)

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
            return np.stack([u * cs2 - v * sn2, design.P[1] + u * sn2 + v * cs2], 1)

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
                    self.strong * SHARE_J * design.RED * np.abs(tray_arm / wheel_arm),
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
        """Apply the pawl load to the right plate only, then resolve a jam at the rim."""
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
                pawl = np.broadcast_to(rodT / design.PAWL_R, (self.count,))
                f["POST"] = pawl[:, None] * design.PE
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

        TROD = (
            np.concatenate(
                [
                    (stroke.maximum + PUSH * stroke.x(577, -86)) * stroke.ratio,
                    (stroke.empty + PUSH * stroke.x(577, -86)) * stroke.ratio,
                ]
            )
            / design.RED
        )
        self.forces_jam, pts, self.prop_jam = beam_loads(self.jam, np.maximum(TROD, self.strong))
        self.forces_rest, _, self.prop_rest = beam_loads(self.rest, self.rest.T / SHARE)
        self.tail_force, self.hinge_force = (
            mag(self.prop_jam["S"]).max(),
            mag(self.prop_jam["H"]).max(),
        )
        self.pawl_rest = self.rest.T.max() / (SHARE * design.PAWL_R)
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
        self.pawl_force = self.release_force * design.PE
        qa, qb = (design.S(284, -99), design.S(509, -99))
        mleft = -(
            cross(design.A - design.B, -self.rim_force)
            + cross(design.POST - design.B, self.pawl_force)
        )
        d_ = qb - qa
        fc = mleft * np.array([-d_[1], d_[0]]) / (d_ @ d_)
        self.release_stress = add_cut(
            rows,
            "side plate R",
            plate_section,
            [
                SimpleNamespace(at=design.A, force=one(-self.rim_force)),
                SimpleNamespace(at=design.B, force=one(self.rim_force - self.pawl_force)),
                SimpleNamespace(at=design.POST, force=one(self.pawl_force)),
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

            sg, _ = cut_stress(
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
        FPO = np.tile(self.pawl_force, (self.count, 1))
        FBS = np.tile(self.rim_force - self.pawl_force, (self.count, 1))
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
            "side plate at the pawl post",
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
            return F * arm_ / (math.pi * design.D38**3 / 32)

        steel = {
            "axle_A": clamp(
                "side plate at A",
                max(self.axle_force, self.stop_force),
                self.wheel_z - self.plate_z,
                11.1,
            ),
            "pin_K": clamp(
                "tray rib at K", self.link_force, self.middle["link"] - self.rib_z, 15.9
            ),
            "pawl_post": clamp(
                "side plate at the pawl post",
                self.release_force,
                self.middle["pawl"] - self.plate_z,
                15.9,
            ),
            "hinge_H": clamp(
                "side plate at H, one ply",
                self.hinge_force,
                self.middle["prop"] - self.middle["plate"],
                11.1,
            ),
            "prop_tail": self.tail_force
            * (self.middle["prop"] - self.middle["plate"])
            / (math.pi * design.D38**3 / 32),
        }
        steel.update(
            dowel=max(self.tooth_jam / math.cos(math.radians(22)), self.stop_force)
            * (
                (design.Z["flange_out"][0] - design.Z["flange_in"][1] + design.T) / 4
                - 2 * design.T / 8
            )
            / (math.pi * design.PIND**3 / 32),
            pin_C=self.link_force * off / (math.pi * pin_diameter**3 / 32),
            elbow_bolt_at_the_dog=self.strong
            / design.ELB
            * (self.middle["finger"] - design.Z["crank"][1] + 3)
            / (math.pi * design.D38**3 / 32),
            rod_shear=max(self.push_torque, self.strong) * 0.72 / (math.pi * 7.5**3 / 16),
        )
        for k, v in steel.items():
            rows.factor("steel", k.replace("_", " "), v, 390.0)
        Pcr = math.pi**2 * E * (20 * design.T**3 / 12) / design.LC**2
        rows.factor("link", "buckling, thin way, N", self.link_force, Pcr)
        rows.stress(
            "link",
            "net section and 1.5 mm offset",
            self.link_force / ((32 - 15.9) * design.T)
            + self.link_force * 1.5 / (20 * design.T**2 / 6),
            "bend",
        )
        wmin = 21.6
        rows.stress(
            "sickle and wheel's arm",
            "twist from the link's offset",
            self.link_force * off / (0.24 * wmin * (2 * design.T) ** 2),
            "shear",
        )
        rows.stress(
            "sickle and wheel's arm",
            "across the sheet",
            self.link_force * off / (wmin * (2 * design.T) ** 2 / 6),
            "bend",
        )

    def drive(self) -> None:
        """Check the crank, dog and pawl against the strongest elbow setting."""
        design, rows = self.design, self.rows

        def sq_I(w, d):
            return (w**3 - d**3) * design.T / 12 / (w / 2)

        FC = self.strong / design.CRANK
        rows.stress(
            "crank arm",
            "in-plane bending beside the elbow",
            FC * (design.CRANK - design.ELB) / sq_I(52, 9.7),
            "bend",
        )
        rows.stress(
            "crank hub", "in-plane bending at the square nut", self.strong / sq_I(60, 16), "bend"
        )
        rows.stress(
            "crank hub",
            "square nut's flats",
            self.strong / (4 * 0.5 * 7.75 * design.T * 2 / 3 * 7.75),
            "bear",
        )
        rows.stress(
            "crank arm",
            "twist from the knob's offset",
            FC * (self.knob_z - self.middle["crank"]) / (0.29 * 24 * design.T**2),
            "shear",
        )
        FD = self.strong / design.ELB
        rows.stress("dog finger", "bending at the square nut", self.strong / sq_I(34, 16), "bend")
        rows.stress(
            "dog finger",
            "bending near its tip",
            FD * (design.ELB - 17) / (18**2 * design.T / 6),
            "bend",
        )
        rows.stress(
            "dog finger",
            "square nut's flats",
            self.strong / (4 * 0.5 * 7.75 * design.T * 2 / 3 * 7.75),
            "bear",
        )
        rows.stress(
            "dog finger", "on the elbow's spacer", FD / (0.6 * design.S12 * design.T), "bear"
        )
        tp = 2 * math.pi * (design.R_RATCHET - design.TOOTH_D + 1) / design.N_RATCHET * 0.85
        pw = design.pawl_poly()

        def strut():
            L = np.hypot(*design.POST - design.PAWL_TIP)
            m = 0
            for a in np.arange(1.5, L - 6.5, 1.0):
                c = LineString(
                    [
                        tuple(design.PAWL_TIP + a * design.PE + b * design.PQ - design.POST)
                        for b in (-40, 40)
                    ]
                ).intersection(pw)
                q = sorted(
                    (np.array(p) + design.POST - design.PAWL_TIP) @ design.PQ
                    for g in getattr(c, "geoms", [c])
                    for p in g.coords
                )
                w, e = (q[-1] - q[0], (q[0] + q[-1]) / 2)
                m = max(m, 1 / (w * design.T) * (1 + 6 * abs(e) / w))
            return m

        kp = strut()
        for force, case in ((self.release_force, "jam"), (self.pawl_rest, "sustained")):
            rows.stress("ratchet tooth", "shear", force / (tp * design.T), "shear", case)
            rows.stress(
                "ratchet tooth",
                "face bearing",
                force / (0.8 * design.TOOTH_D * design.T),
                "bear",
                case,
            )
            rows.stress(
                "ratchet tooth",
                "bending",
                force * design.TOOTH_D / 2 * 6 / (design.T * tp**2),
                "bend",
                case,
            )
            rows.stress("pawl", "strut, worst section", force * kp, "bend", case)
            rows.stress("pawl", "nose bearing", force / (4.4 * design.T), "bear", case)
        rows.stress(
            "ratchet",
            "bore on its one 5/8 washer, 1.9 thick at the least",
            self.release_force / (33.3 * 1.9),
            "bear",
        )
        rows.stress(
            "ratchet",
            "bore on its one 5/8 washer, 1.9 thick at the least",
            self.pawl_rest / (33.3 * 1.9),
            "bear",
            "sustained",
        )
        rows.stress(
            "ratchet",
            "ring under a tooth",
            self.release_force
            / ((design.R_RATCHET - design.TOOTH_D - self.inner_radius) * design.T),
            "shear",
        )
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
        FG = stand(design)
        LAT, sL = lateral(FG)
        LATQ, _ = lateral(stand(design, False, 0))
        for part, o in sL.items():
            rows.stress(part, "50 N sideways", o[0] + o[1], "bend")
        oop = {}

        def gather(v):
            for k, o in FG.stress(FG.solve(v)).items():
                oop[k] = [max(x, y) for x, y in zip(oop.get(k, [0] * 3), o, strict=False)]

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
                            + push(FG, "POR", [*fp, 0], [*design.POST, self.middle["pawl"]])
                            + push(FG, "BR", [*-fp, 0], [*design.B, self.plate_z])
                        )
                gather(v)
        v = np.zeros(6 * len(FG.x))
        for sd, sg in (("R", 1), ("L", -1)):
            v = (
                v
                + push(FG, "A" + sd, [*-self.rim_force, 0], [*design.A, sg * self.wheel_z])
                + push(FG, "B" + sd, [*self.rim_force, 0], [*design.B, sg * (self.plate_z + 2)])
            )
        oop_jm, oop = (oop["side plate"], {**oop, "side plate": [0] * 3})
        gather(
            v
            + push(FG, "POR", [*self.pawl_force, 0], [*design.POST, self.middle["pawl"]])
            + push(FG, "BR", [*-self.pawl_force, 0], [*design.B, self.plate_z])
        )
        rows.stress(
            "side plate R",
            "in-plane plus across the sheet, freeing a jammed crank",
            self.release_stress + oop["side plate"][0],
            "bend",
        )
        rows.stress(
            "side plate R",
            "in-plane plus across the sheet, hard crank or push",
            self.plate_stress + oop_jm[0],
            "bend",
        )
        rows.stress("side plate R", "twist", max(oop_jm[2], oop["side plate"][2]), "shear")
        for k in ("bridge", "belly panel", "prop header"):
            rows.stress(k, "bending", oop[k][0] + oop[k][1], "bend")
            rows.stress(k, "twist", oop[k][2], "shear")
        offset_moment, fV = (self.link_force * (self.middle["link"] - self.rib_z), 0.82)
        rows.stress(
            "tray rib",
            "K's offset across the sheet, plus in-plane",
            offset_moment / (50 * (2 * design.T) ** 2 / 6) + self.rib_stress,
            "bend",
        )
        rows.stress(
            "tray rib",
            "twist between K and the 6 L V",
            offset_moment * fV / (0.27 * 36 * (2 * design.T) ** 2),
            "shear",
        )
        rows.stress(
            "6 L V",
            "K's couple under its point",
            offset_moment * fV / (design.T * 25**2 / 6),
            "bend",
        )
        rows.stress(
            "6 L V", "K's couple in its tab", 6 * offset_moment * fV / (design.T * 17.8**2), "bear"
        )
        rows.rule("lateral", LATQ, "<", 5, "mm", "50 N, loose hinge and pinned tabs")
        rows.rule("glued", LAT, "<", 5, "mm", "50 N, glued")


def strength(stroke: Stroke, slip: float = SLIP_NMM) -> Results:
    """Evaluate every section against the specified crank slip torque, in N mm."""
    rows = _Strength(stroke, slip).rows
    seats(stroke, rows)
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

    def strap(k, sf=1.5, mu=0.4):
        f = design.F6 if k in design.SIX else design.FL
        return max(
            (
                sf * stroke.cases[k, 20][50 + t, 0] * math.sin(math.radians(t))
                - mu * stroke.cases[k, 20][50 + t, 0] * math.cos(math.radians(t)) / math.cos(f)
            )
            / (2 * (mu / math.cos(f) + 0.25))
            for t in range(1, 31)
        )

    tension = {k: max(0, strap(k)) for k in design.BOTTLES}
    JW = stroke.cases["jeroboam", 20][:, 0].max()
    rows.stress(
        "lift-out V",
        "bending at its point, full 3 L and strap",
        (JW * 0.8 + 2 * tension["jeroboam"]) / 2 * (107 - 24) / (design.T * 20**2 / 6),
        "bend",
        "sustained",
    )
    rows.stress(
        "6 L V",
        "bending at its point, full 6 L and strap",
        (W6 * 0.8 + 2 * tension["methuselah"]) / 2 * (107 - 37) / (design.T * 25**2 / 6),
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
    rows.stress(
        "neck V",
        "bending at its point, 6 L",
        W6 * 0.35 * 110 / 4 / (design.T * 15.3**2 / 6),
        "bend",
        "sustained",
    )
