"""Fork Travel in thin birch: the T12 (1/2 in, routed) and T6 (1/4 in, laser) variants.

The mechanism, every pivot position and the five bottle settings are those of
`fork_travel.build`; only how the wood is made changes. `python -m spiderpig.fork_thin`
checks every wood part at 18 mm (as drawn today), T12 and T6 and writes
build/fork/thin/{T12,T6}/: one DXF per distinct part (outlines and through-holes, mm),
parts.csv and checks.json.

Load cases (all assumptions, `ASSUMPTIONS`):

- **work** (sustained, plywood 15 MPa, bore 26.7): the screw at the 496 N screen at every
  tilt, either sense; the tray's reaction where the full methuselah's weight sits.
- **jam** (momentary, 30 MPa, bore 40): the screw at the 2.0 kN slip ceiling at every
  tilt, either sense, the tray blocked at its heel end (u = 582) or the bottle at its base.

In-plane stresses come from a sweep of straight cuts across each profile: the free body on
one side of a cut (its pins' loads, statically complete) gives N and M on the cut's
material, the segments of a windowed cut acting as one section (plane sections: the
windows' Vierendeel bending is not counted). Pin bores get bearing and shear-out; the
out-of-plane cases (tower sway, runner span, heel load, link buckling, the screw's
eccentric couple) are hand formulas below.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path

import numpy as np
import shapely
from shapely import LineString, Point, Polygon, box
from shapely.affinity import rotate, translate
from shapely.ops import split, unary_union

from spiderpig import cradle_forms as f

OUT = Path("build/fork/thin")

E = 6800.0                  # MPa, birch ply across the face grain (weaker direction)
ALLOW = {"jam": {"bend": 30.0, "bear": 40.0, "shear": 7.0},
         "work": {"bend": 15.0, "bear": 26.7, "shear": 4.7}}
F_CASE = {"work": 496.0, "jam": 2000.0}   # N axial in the screw
U_LOAD = {"work": 406.5, "jam": 582.0}    # mm from the lip: bottle CoM / heel block
LATERAL = 50.0              # N sideways at the lip on one tower (bump, hand on the tray)
D_BOLT = 12.7               # 1/2 in pivot bolts
SCREW_Z = 293.0             # screw plane (fork_travel / cradle_forms.screw, LOW)
WEIGHT = 0.5 * (108.6 + 76.5 + 60.0)   # N on one runner: bottle, tray, frames and steel
SHEET = {"18": 18.0, "T12": 12.0, "T6": 6.2}   # Ponoko 6.2 (SendCutSend 6.3)

ASSUMPTIONS = [
    "Plywood rated as sheet_catalog.PLASTIC_RATING: 30 MPa momentary, 15 sustained, 40 in "
    "a pin bore (26.7 sustained, scaled as the bending figures), E 6.8 GPa (across grain).",
    "In-plane shear-out of a bore against 7 MPa momentary / 4.7 sustained (birch panel "
    "shear ~9.5 MPa characteristic, recalled, unverified).",
    "Screw force 496 N working at every tilt (the 60 N m screen), 2.0 kN at the slip "
    "clutch's ceiling in a jam, both senses (cranking up and down).",
    "Jam reaction perpendicular to the tray at its heel key (u 582) for the ribs, at the "
    "bottle base (u 573) for the saddles; a block within ~150 mm of the mouth multiplies "
    "the force and is excluded (receiver and funnel are loose).",
    "The drive rib carries the X force and the whole tray reaction (envelope); the idle "
    "tower half of the tray reaction; identical ribs, so the drive rib governs both.",
    "Glued laminations act as one section; a staggered split (Ponoko) leaves one ply "
    "across the split line, checked as such.",
    "Boxed drive (T12, T6): the screw force at z 293 splits between the two plates of the "
    "bell and of the frame by the lever rule, so no out-of-plane couple remains.",
    "Tower sway: 50 N sideways at the lip on one tower, cantilever from the foot.",
    "Runner: on an uneven table one runner spans end to sole with half the loaded weight.",
    "Link buckling pinned-pinned out of plane (Euler, no imperfection allowance): "
    "report it with the factor, not against the 30 MPa figure.",
]


# ---- mechanism and statics ---------------------------------------------------------------

def rot(v, deg):
    """Rotate vectors (..., 2) by deg (scalar or array broadcast on the leading axes)."""
    t = np.radians(deg)
    c, s = np.cos(t), np.sin(t)
    v = np.asarray(v, float)
    return np.stack([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]], -1)


def cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


@cache
def mech():
    rows = f.motion.motion("rcm")
    tilt = np.array([r["tilt"] for r in rows])
    o2 = np.array(rows[0]["points"]["O2"])
    lip = np.array(f.LIP, float)
    k_loc = np.array(f.polar(174, 8))
    g = {"tilt": tilt, "O2": o2, "LIP": lip, "A": o2 + np.array([240.0, -120.0]),
         "N_loc": np.array([25.0, -159.0]), "K_loc": k_loc,
         "N": o2 + rot(np.array([25.0, -159.0]), tilt),
         "K": o2 + rot(k_loc, tilt), "X": lip + rot(k_loc, tilt)}
    xs = np.array([r["points"]["X"] for r in rows])
    if np.abs(xs - g["X"]).max() > 0.5:
        raise ValueError("fork_thin: the parallelogram no longer matches the motion")
    return g


def statics(case):
    """World forces (2, n_tilt, 2) for screw tension +F and -F: on the bell at N, K, O2;
    on the frame at A; on the tray at X; the tray reaction and the lip reactions."""
    g = mech()
    F = np.array([1.0, -1.0])[:, None, None] * F_CASE[case]
    n_t = len(g["tilt"])
    fN = F * unit(g["A"] - g["N"])[None]
    uxk = unit(g["X"] - g["K"])
    q = -cross(g["N"] - g["O2"], fN) / cross(g["K"] - g["O2"], uxk)[None]
    fK = q[..., None] * uxk[None]
    fO2 = -(fN + fK)
    fX = -fK
    torque = cross(g["X"] - g["LIP"], fX)                 # about the lip, on the tray
    nrm = rot(np.array([0.0, 1.0]), g["tilt"])              # tray v axis, world
    p = -torque / U_LOAD[case]
    pv = p[..., None] * nrm[None]
    return {"fN": fN, "fK": fK, "fO2": fO2, "fA": -fN, "fX": fX, "Q": q, "P": pv,
            "lip_drive": -(fX + pv / 2), "lip_idle": -pv / 2, "lip_all": -(fX + pv),
            "torque": torque, "lever": np.abs(cross(g["N"] - g["O2"],
                                                    unit(g["A"] - g["N"]))),
            "tilt": np.broadcast_to(g["tilt"], (2, n_t))}


def to_local(v, deg):
    """World vectors (2, n, 2) into a body frame turned by deg (n,)."""
    return rot(v, -np.asarray(deg)[None, :])


# ---- cut sweep ---------------------------------------------------------------------------

@dataclass
class Load:
    at: tuple                   # local point (a pin centre)
    force: np.ndarray           # (2, n_tilt, 2) local N


@dataclass
class Cut:
    loads: tuple                # indices into the part's loads
    origin: np.ndarray
    e: np.ndarray               # along the cut
    segs: tuple                 # (s0, s1) along e from origin


@cache
def _cuts(poly_wkb, pts, support_wkb, step, dang):
    """Every straight cut's free bodies that hold loads and not the support."""
    poly = shapely.from_wkb(poly_wkb).simplify(0.3)
    support = shapely.from_wkb(support_wkb) if support_wkb else None
    px, py = np.array(pts, float).reshape(-1, 2).T
    out = []
    x0, y0, x1, y1 = poly.bounds
    centre = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
    radius = math.hypot(x1 - x0, y1 - y0) / 2
    big = 6 * radius
    offsets = np.arange(-radius + step / 2, radius, step)
    for ang in np.arange(0, 180, dang):
        e = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
        n = np.array([-e[1], e[0]])
        origins = centre + offsets[:, None] * n
        ends = np.stack([origins - big * e, origins + big * e], 1)
        inters = shapely.intersection(poly, shapely.linestrings(ends))
        for side in (1, -1):
            far = origins + side * big * n
            rings = np.stack([origins - big * e, origins + big * e, far + big * e,
                              far - big * e], 1)
            halves = shapely.intersection(poly, shapely.polygons(rings))
            for o, inter, half in zip(origins, inters, halves, strict=True):
                if inter.is_empty or half.is_empty:
                    continue
                lines = [g for g in shapely.get_parts(inter) if g.length > 0.5]
                if not lines:
                    continue
                c = np.array([[g.coords[0], g.coords[-1]] for g in lines]) - o
                segs = np.sort(c @ e, axis=1)
                mid = o + e * segs.mean(1)[:, None] + side * n * 0.05
                for comp in shapely.get_parts(half):
                    if comp.geom_type != "Polygon" or comp.area < 1:
                        continue
                    if support is not None and comp.intersects(support):
                        continue
                    inside = shapely.contains_xy(Polygon(comp.exterior), px, py)
                    if not inside.any():
                        continue
                    mine = shapely.contains_xy(comp, mid[:, 0], mid[:, 1])
                    if mine.any():
                        out.append(Cut(tuple(np.flatnonzero(inside)), o, e,
                                       tuple(map(tuple, segs[mine]))))
    return tuple(out)


def cut_stress(poly, loads, t, support=None, step=9.0, dang=15.0):
    """Peak |N|/A + |M| c / I over every cut and tilt (2, n_tilt), with the worst cut."""
    pts = tuple((float(p.at[0]), float(p.at[1])) for p in loads)
    cuts = _cuts(poly.wkb, pts, support.wkb if support is not None else b"",
                 step, dang)
    best = (np.zeros(loads[0].force.shape[:2]), None)
    worst = -1.0
    for c in cuts:
        s = np.array(c.segs)
        length = s[:, 1] - s[:, 0]
        a = length.sum()
        sc = (length * s.mean(1)).sum() / a
        inertia = (length**3 / 12 + length * (s.mean(1) - sc) ** 2).sum()
        reach = max(abs(s.min() - sc), abs(s.max() - sc))
        pc = c.origin + c.e * sc
        nrm = np.array([-c.e[1], c.e[0]])
        R = sum(loads[i].force for i in c.loads)
        M = sum(cross(np.array(loads[i].at) - pc, loads[i].force) for i in c.loads)
        sig = np.abs(R @ nrm) / (a * t) + np.abs(M) * reach / (inertia * t)
        if sig.max() > worst:
            worst, best = sig.max(), (sig, c)
    return best


def bore(poly, centre, force, t_bear, t_plate, d=D_BOLT):
    """Bearing (MPa) and shear-out (MPa) at a pin bore, (2, n_tilt) each."""
    c = Point(centre)
    rings = [poly.exterior, *poly.interiors]
    inside = [i for i, ring in enumerate(rings) if i and Polygon(ring).contains(c)]
    hole = min(inside, key=lambda i: Polygon(rings[i]).area) if inside else None
    r = math.sqrt(Polygon(rings[hole]).area / math.pi) if hole is not None else d / 2
    lig = min(ring.distance(c) for i, ring in enumerate(rings) if i != hole) - r
    mag = np.linalg.norm(force, axis=-1)
    return mag / (d * t_bear), mag / (2 * max(lig, 1.0) * t_plate), lig


# ---- the drawn model's profiles ----------------------------------------------------------

@cache
def drawn():
    """Finished Fork Travel panels by name, drive side first where a name repeats."""
    from spiderpig import fork_travel as ft
    out: dict[str, list] = {}
    for p in sorted(ft.build().panels, key=lambda p: -p.hi):
        out.setdefault(p.name, []).append(p)
    return out


def poly_of(name, i=0):
    return drawn()[name][i].poly


def hexagon(af, centre=(0.0, 0.0)):
    r = af / math.sqrt(3)
    return Polygon([(centre[0] + r * math.cos(math.radians(30 + 60 * k)),
                     centre[1] + r * math.sin(math.radians(30 + 60 * k))) for k in range(6)])


def xk_link(width, eye):
    g = mech()
    length = float(np.linalg.norm(g["X"][0] - g["K"][0]))
    bar = f.join(f.capsule((0, 0), (length, 0), width / 2), f.disc((0, 0), eye),
                 f.disc((length, 0), eye), fillet=11)
    return f.holes(bar, (0, 0), (length, 0))


def outer_bell():
    """The outer nut cheek grown into a second bell arm to O2 (no K lobe)."""
    cheek = poly_of("Nut cheek")
    arm = f.join(Polygon(cheek.exterior), f.capsule((0, 0), (25, -159), 27),
                 f.disc((0, 0), 35), fillet=18)
    return f.holes(arm, (0, 0), (25, -159))


def drive_plate():
    """Outer frame plate on the thrust cap's face, carrying the O2 axle's outer end."""
    g = mech()
    (ox, oy), (ax, ay) = g["O2"], g["A"]
    hull = unary_union([f.disc((ox, oy), 34), f.disc((ax, ay), 35),
                        box(ax - 16, ay, ax + 16, ay + 49)]).convex_hull
    hull = hull.buffer(-8).buffer(8)
    hull = f.holes(hull, (ox, oy), (ax, ay))
    return f.holes(hull, (ax - 27, ay - 22), (ax + 27, ay - 22), (ox + 60, oy - 40), r=2.2)


def extend_down(poly, dy):
    """Grow a frame's foot down by dy so its pivots keep their height on a thinner runner."""
    if dy <= 0:
        return poly
    x0, _, x1, _ = poly.intersection(box(-1e4, 17.9, 1e4, 19.0)).bounds
    return f.orient_polygons(unary_union([poly, box(x0, 18 - dy, x1, 19)]))


def deepen(poly, dv):
    v0 = poly.bounds[1]
    return unary_union([poly, box(poly.bounds[0], v0 - dv, poly.bounds[2], v0 + 1)])


def block(hole):
    return box(-23, -20, 23, 20).buffer(3).difference(hole)


def split_ply(poly, y):
    """A tower ply cut straight across at y (Ponoko's 795 x 395 bed)."""
    parts = split(poly, LineString([(-1e4, y), (1e4, y)])).geoms
    lo = unary_union([p for p in parts if p.centroid.y < y])
    hi = unary_union([p for p in parts if p.centroid.y >= y])
    return lo, hi


def fits_bed(poly, bed=(795.0, 395.0)):
    x0, y0, x1, y1 = poly.bounds
    w, h = sorted((x1 - x0, y1 - y0))
    return w <= min(bed) and h <= max(bed)


# ---- variants ----------------------------------------------------------------------------

@dataclass
class Profile:
    key: str
    part: str
    poly: Polygon
    qty: int
    note: str = ""


@dataclass
class Variant:
    name: str
    t: float                     # one sheet
    plies: dict                  # member -> plies of `t`
    z: dict                      # plate mid-planes for the lever rule
    xk: tuple                    # link width, eye radius
    rear_deepen: float
    frame_drop: float
    boxed: bool
    splits: tuple = ()           # Ponoko: (y ply A, y ply B) on the towers
    profiles: list = field(default_factory=list)
    extra: list = field(default_factory=list)   # bought parts (what, USD)
    steps: list = field(default_factory=list)   # assembly steps added (+) / removed (-)

    def th(self, member):
        return self.plies[member] * self.t

    def tower_t(self, member, y=0.0):
        """A tower's wood thickness at height y (one ply fewer across a Ponoko split)."""
        return 18.0 if self.name == "18" else self.th(member)

    def share(self, pair):
        """Lever-rule share of the screw force on the inner plate of a pair."""
        if not self.boxed:
            return 1.0
        zi, zo = self.z[pair]
        return (zo - SCREW_Z) / (zo - zi)


BASE_PLIES = {"runner": 1, "bridge": 1, "rib": 1, "land": 1, "key": 1, "rear_v": 2,
              "heel": 1, "blade": 1, "ear": 1, "frame": 1, "tower": 1, "lip_bearing": 1,
              "sole": 1, "haunch": 1, "xk": 1, "bell": 1, "outer_bell": 0, "cheek": 1,
              "fork_bridge": 1, "swivel": 3, "thrust_case": 3, "mount": 2, "cap": 1,
              "thrust_bridge": 1, "plate": 0, "wheel": 1, "cleat": 1}


def variant(name):
    if name == "18":
        return Variant("18", 18.0, dict(BASE_PLIES), {"bell": (237, 0), "swivel": (255, 331),
                                                      "frame": (215, 0)},
                       (28.0, 24.0), 0.0, 0.0, False)
    if name == "T12":
        plies = dict(BASE_PLIES, bridge=2, rear_v=2, heel=2, frame=2, tower=2,
                     outer_bell=1, swivel=4,
                     thrust_case=4, mount=3, plate=1, cleat=0)
        v = Variant("T12", 12.0, plies, {"bell": (240, 328), "swivel": (252, 328),
                                         "frame": (218, 344)},
                    (48.0, 30.0), 12.0, 6.0, True)
    elif name == "T6":
        plies = dict(BASE_PLIES, runner=3, bridge=3, rib=2, land=2, rear_v=4, heel=4,
                     blade=2, ear=2, frame=3, tower=3, lip_bearing=2, sole=2, haunch=2,
                     xk=3, bell=2, outer_bell=2, cheek=2, fork_bridge=3, swivel=8,
                     thrust_case=8, mount=6, cap=2, thrust_bridge=3, plate=2, wheel=2,
                     cleat=0)
        v = Variant("T6", SHEET["T6"], plies, {"bell": (239.8, 328.2),
                                               "swivel": (252.2, 328.2),
                                               "frame": (217.8, 344.6)},
                    (28.0, 24.0), 12.0, 0.0, True, splits=(300.0, 350.0, 400.0))
    else:
        raise ValueError(name)
    v.profiles = profiles(v)
    v.extra, v.steps = hardware(v)
    return v


def land(radius):
    return next(p.poly for p in drawn()["Bearing land"]
                if abs(p.poly.bounds[2] - p.poly.bounds[0] - 2 * radius) < 1)


def haunch(legs, height):
    return Polygon([(0, 0), (legs, 0), (0, height)])


def profiles(v):
    """One entry per distinct cut profile: neutral key, part, outline, pieces."""
    p, q = v.plies, []
    g = mech()

    def add(key, part, poly, qty, note=""):
        if qty:
            q.append(Profile(key, part, f.orient_polygons(poly), qty, note))

    add("runner-a", "Plain-side runner", poly_of("Idle runner"), p["runner"])
    add("runner-b", "Drive-side runner", poly_of("Drive runner"), p["runner"])
    add("bridge-a", "Landing bridge", poly_of("Landing bridge"), p["bridge"])
    add("bridge-b", "Stretcher bridge", poly_of("Stretcher bridge"), p["bridge"])
    rib = poly_of("Tray rib")
    if p["rib"] == 1:
        add("rib", "Tray rib, through key mortises (both sides)", rib, 2)
    else:
        add("rib-inner", "Tray rib inner ply, key mortises (both sides)", rib, 2)
        add("rib-outer", "Tray rib outer ply, screw holes (both sides)",
            poly_of("Rib backing"), 2)
    add("boss-lip", "Lip boss on each rib", land(31), 2 * p["land"])
    add("boss-x", "Driven-pin boss on the drive rib", land(26), p["land"])
    add("key", "Seat key", drawn()["front key"][0].poly, 6 * p["key"])
    add("saddle-rear", "Rear saddle (V), 12 mm deeper below the apex",
        deepen(poly_of("Rear V"), v.rear_deepen), p["rear_v"])
    add("heel-rest", "Heel rest with webbing slots", poly_of("Heel rest"), p["heel"])
    add("saddle-neck", "Neck blade", poly_of("Neck blade"), p["blade"])
    add("neck-ear", "Neck ear (one each end)", box(0, 0, 42, 37), 2 * p["ear"])
    frame = extend_down(poly_of("Bow frame"), v.frame_drop)
    if v.boxed:
        frame = f.holes(frame, tuple(g["A"]))     # the inner thrust stub through-bolts
    tower = extend_down(poly_of("Hinge tower"), v.frame_drop)
    for key, part, poly in (("frame-b", "Drive-side frame", frame),
                            ("frame-a", "Plain-side tower", tower)):
        if v.splits:
            for ply, y in enumerate(v.splits, start=1):
                lo, hi = split_ply(poly, y)
                add(f"{key}-ply{ply}-low", f"{part}, ply {ply} below y {y:g}", lo, 1,
                    "staggered split; the other ply laps the joint")
                add(f"{key}-ply{ply}-high", f"{part}, ply {ply} above y {y:g}", hi, 1,
                    "staggered split; the other ply laps the joint")
        else:
            add(key, part, poly, p["frame" if key == "frame-b" else "tower"])
    add("lip-bearing", "Lip bearing boss on the plain tower", poly_of("Lip bearing"),
        p["lip_bearing"])
    rise = 36 - (p["runner"] + p["sole"]) * v.t if v.boxed else 0
    add("sole-b", "Drive-side sole", box(0, 0, 380, 47), p["sole"])
    add("sole-a", "Plain-side sole", box(0, 0, 286, 47), p["sole"])
    add("haunch-b", "Drive-side haunch", haunch(42, 40 + rise), p["haunch"])
    add("haunch-a", "Plain-side haunch", haunch(42, 65 + rise), 2 * p["haunch"])
    add("haunch-c", "Inner haunch", haunch(25, 84 + v.frame_drop), p["haunch"])
    add("link", "X-K link", xk_link(*v.xk), p["xk"])
    add("bell", "Lower bell (inner plate)", poly_of("Lower bell"), p["bell"])
    add("bell-outer", "Outer bell plate: outer nut cheek grown to O2", outer_bell(),
        p["outer_bell"])
    add("cheek", "Nut cheek", poly_of("Nut cheek"),
        p["cheek"] * (1 if v.boxed else 2))
    add("fork-bridge", "Nut fork bridge", box(0, 0, 40, 58), p["fork_bridge"])
    ends = p["swivel"] // 2 if v.boxed else p["swivel"]
    add("swivel-end", "Swivel nut block, end layer", block(f.disc((0, 0), 7)), ends)
    add("swivel-hex", "Swivel nut block, hex-pocket layer",
        block(hexagon(19.45)), p["swivel"] - ends)
    add("thrust-layer", "Thrust case layer", block(f.disc((0, 0), 7.94)), p["thrust_case"])
    mount = poly_of("Thrust mount")
    if v.boxed:
        mount = f.holes(mount, tuple(g["A"]))
    add("thrust-mount", "Thrust mount layer", mount, p["mount"])
    add("thrust-cap", "Thrust cap", poly_of("Thrust cap"), p["cap"])
    add("thrust-bridge", "Thrust bridge", box(0, 0, 32, 66), p["thrust_bridge"])
    add("drive-plate", "Outer drive plate on the thrust cap (O2 outer bearing)",
        drive_plate(), p["plate"])
    add("wheel-small", "Handwheel 72 mm", poly_of("Handwheel", 0)
        if poly_of("Handwheel", 0).bounds[2] < 40 else poly_of("Handwheel", 1), p["wheel"])
    add("wheel-large", "Handwheel 92 mm", poly_of("Handwheel", 1)
        if poly_of("Handwheel", 0).bounds[2] < 40 else poly_of("Handwheel", 0), p["wheel"])
    add("cleat", "Cover cleat", box(0, 0, 24, 22), 2 * p["cleat"])
    return q


def hardware(v):
    """Bought parts added over fork-basket.csv (USD, estimates) and assembly steps."""
    extra = [
        ("O2 axle: 1/2-13 x 7 in hex bolt in place of the 3 in (one more plate each side)",
         1.90),
        ("O2 spacer between the bell plates: 1/2 in EMT offcut, ~76 mm", 3.00),
        ("Thrust stubs through-bolted: 1/2 x 5 in (frame-mount-case) and 1/2 x 3 in "
         "(plate-cap-case) in place of two 2-1/2 in stubs", 2.50),
        ("Guard on the drive plate: four 5/8 in nylon spacers, #8 x 1-1/4 in screws; "
         "cleat screws dropped", 3.00),
        ("1/2 in washers taking up the thinner layers on the pivot bolts",
         3.00 if v.name == "T12" else 1.50),
    ]
    steps = ["+ fit the outer bell plate and the O2 spacer (one bolt)",
             "+ bond the drive plate to the thrust cap; through-bolt both thrust stubs",
             "- cover cleats", "- chisel the swivel's hex pocket (cut in the layers)"]
    if v.name == "T12":
        extra.append(("Six 1/4 in fender washers under the seat screws (through mortises)",
                      1.50))
        extra.append(("Upstate-style routed parts: no change to the basket's glue", 0.0))
        steps += ["- laminate the two rib plies (single 12 mm rib, through mortises)",
                  "+ laminate bridges, rear saddle, heel rest in pairs"]
    else:
        extra.append(("Titebond II 8 oz in place of 4 oz (every member laminated)", 4.00))
        steps += ["+ laminate every member from 6.2 mm plies (bonds counted below)",
                  "+ glue the staggered tower splits (each joint lapped by the other ply)"]
    return [e for e in extra if e[1] or "glue" not in e[0]], steps


# ---- checks ------------------------------------------------------------------------------

@dataclass
class Check:
    part: str
    check: str
    case: str
    demand: float               # MPa, or N for buckling
    allow: float

    @property
    def sf(self):
        return self.allow / self.demand if self.demand > 1e-9 else 99.0


def _peak(a):
    return float(np.max(np.abs(a)))


def _sections(poly, along, at):
    """Material segments of a straight cut: lengths and positions along it."""
    if along == "x":                 # a vertical line x = at, positions in y
        line = LineString([(at, -1e4), (at, 1e4)])
        k = 1
    else:
        line = LineString([(-1e4, at), (1e4, at)])
        k = 0
    inter = poly.intersection(line)
    segs = [sorted((g.coords[0][k], g.coords[-1][k]))
            for g in getattr(inter, "geoms", [inter]) if g.length > 0.5]
    return np.array(segs) if segs else np.zeros((0, 2))


def _inertia(segs):
    """Area-per-thickness, centroid and inertia-per-thickness of a cut's segments."""
    length = segs[:, 1] - segs[:, 0]
    a = length.sum()
    c = (length * segs.mean(1)).sum() / a
    i = (length**3 / 12 + length * (segs.mean(1) - c) ** 2).sum()
    return a, c, i, max(abs(segs.min() - c), abs(segs.max() - c))


def checks(v):
    """Every check of variant v (Variant or '18')."""
    out: list[Check] = []
    g = mech()
    s = {c: statics(c) for c in ("work", "jam")}

    def add(part, check, case, demand, kind):
        out.append(Check(part, check, case, float(demand), ALLOW[case][kind]))

    tilt = g["tilt"]
    boxed = v.boxed
    for case, st in s.items():
        F = F_CASE[case]
        # Tray rib (the drive rib carries the whole tray reaction; both ribs identical).
        rib = poly_of("Tray rib")
        t_rib = v.th("rib") if v.name != "18" else 18.0
        loc = to_local
        fx = loc(st["fX"], tilt)
        pv = loc(st["P"], tilt)
        if case == "work":
            rear = (406.5 - 52) / (440 - 52)
            pts = [((52.0, -22.0), pv * (1 - rear)), ((440.0, -88.8), pv * rear)]
        else:
            pts = [((582.0, -15.0), pv)]
        k_loc = tuple(g["K_loc"])
        loads = [Load((0.0, 0.0), -(fx + pv)), Load(k_loc, fx)] + [Load(a, b) for a, b in pts]
        sig, _ = cut_stress(rib, loads, t_rib)
        add("Tray rib", "in-plane cut sweep", case, _peak(sig), "bend")
        t_land = t_rib + v.th("land")
        for name, at, force in (("lip bore", (0.0, 0.0), -(fx + pv)), ("X bore", k_loc, fx)):
            b, sh, _ = bore(rib, at, force, t_land, t_rib)
            add("Tray rib", name + " bearing (rib + boss)", case, _peak(b), "bear")
            add("Tray rib", name + " shear-out (rib + glued boss)", case,
                _peak(sh) * t_rib / t_land, "shear")
        # X-K link: axial Q.
        w, eye = v.xk
        tl = v.th("xk") if v.name != "18" else 18.0
        q = _peak(st["Q"])
        add("X-K link", "shank axial", case, q / (w * tl), "bend")
        add("X-K link", "eye bearing", case, q / (D_BOLT * tl), "bear")
        add("X-K link", "eye shear-out", case, q / (2 * (eye - 6.5) * tl), "shear")
        if case == "jam":
            length = float(np.linalg.norm(g["X"][0] - g["K"][0]))
            pcr = math.pi**2 * E * (w * tl**3 / 12) / length**2
            out.append(Check("X-K link", "Euler buckling out of plane (N)", case, q, pcr))
        # Lower bell: full loads on the inner plate (conservative), truss buckling.
        bell = poly_of("Lower bell")
        tb = v.th("bell") if v.name != "18" else 18.0
        fN, fK, fO2 = (loc(st[k], tilt) for k in ("fN", "fK", "fO2"))
        n_loc = tuple(g["N_loc"])
        sig, _ = cut_stress(bell, [Load((0.0, 0.0), fO2), Load(k_loc, fK),
                                   Load(n_loc, fN)], tb)
        add("Lower bell", "in-plane cut sweep (inner plate alone)", case, _peak(sig), "bend")
        b, sh, _ = bore(bell, (0.0, 0.0), fO2 * v.share("bell"), tb, tb)
        add("Lower bell", "O2 bore bearing", case, _peak(b), "bear")
        b, sh, _ = bore(bell, k_loc, fK, tb, tb)
        add("Lower bell", "K bore bearing", case, _peak(b), "bear")
        add("Lower bell", "K bore shear-out", case, _peak(sh), "shear")
        if case == "jam":
            nodes = {"O": np.zeros(2), "N": np.array(n_loc), "K": np.array(k_loc)}
            widths = {"ON": 54.0, "OK": 38.0, "NK": 32.0}
            u = {m: unit(nodes[m[1]] - nodes[m[0]]) for m in widths}
            forces = {m: np.zeros(fN.shape[:2]) for m in widths}
            for i in range(2):
                for j in range(len(tilt)):
                    # joint N: fN + T_ON*u(N->O) + T_NK*u(N->K) = 0, then joint K.
                    a = np.array([-u["ON"], u["NK"]]).T
                    t_on, t_nk = np.linalg.solve(a, -fN[i, j])
                    forces["ON"][i, j], forces["NK"][i, j] = t_on, t_nk
                    # joint K: fK + T_OK*u(K->O) + T_NK*u(K->N) = 0 (least squares:
                    # the bell's own equilibrium closes it)
                    sol = np.linalg.lstsq(np.array([-u["OK"]]).T,
                                          -(fK[i, j] - t_nk * u["NK"]), rcond=None)[0]
                    forces["OK"][i, j] = sol[0]
            for m, wd in widths.items():
                comp = max(0.0, -float(forces[m].min()))
                length = float(np.linalg.norm(nodes[m[1]] - nodes[m[0]]))
                t_m = tb + (v.th("outer_bell") if (boxed and m == "ON") else 0.0)
                pcr = math.pi**2 * E * wd * t_m**3 / 12 / length**2
                if comp > 0:
                    out.append(Check("Lower bell", f"arm {m} buckling out of plane (N)",
                                     case, comp, pcr))
        # The screw plane's offset: one plate (18 mm) must carry F x e out of plane.
        if not boxed:
            e = SCREW_Z - v.z["bell"][0]
            m_e = F * e
            add("Lower bell", f"screw offset {e:g} mm: O2-N arm weak-axis bending", case,
                m_e / (54 * tb**2 / 6), "bend")
            add("Lower bell", "screw offset: O2 bore edge bearing under the couple", case,
                6 * m_e / (D_BOLT * tb**2), "bear")
            ef = SCREW_Z - v.z["frame"][0]
            lobe = _sections(poly_of("Bow frame"), "x", 200.0)
            lobe = lobe[(lobe[:, 0] < 180) & (lobe[:, 1] > 60)]
            width = float((lobe[:, 1] - lobe[:, 0]).sum())
            add("Drive frame", f"thrust offset {ef:g} mm: A lobe weak-axis bending", case,
                F * ef / (width * 18.0**2 / 6), "bend")
        else:
            sh_out = 1 - v.share("bell")
            ob = outer_bell()
            to = v.th("outer_bell")
            u_on = unit(np.array(n_loc))
            axial = np.abs(fN @ u_on) * sh_out
            add("Outer bell plate", "O2-N arm axial (54 mm)", case, _peak(axial) / (54 * to),
                "bend")
            sw_out = 1 - v.share("swivel")
            b, sh, _ = bore(ob, n_loc, fN * sw_out, to, to)
            add("Outer bell plate", "N stub bore bearing", case, _peak(b), "bear")
            add("Outer bell plate", "N stub bore shear-out", case, _peak(sh), "shear")
            b, sh, _ = bore(ob, (0.0, 0.0), fO2 * sh_out, to, to)
            add("Outer bell plate", "O2 bore bearing", case, _peak(b), "bear")
        # Nut cheek, fork bridge, swivel and thrust blocks.
        sw_in = v.share("swivel") if boxed else 0.5
        tc = v.th("cheek") if v.name != "18" else 18.0
        b, sh, _ = bore(poly_of("Nut cheek"), n_loc, fN * sw_in, tc, tc)
        add("Nut cheek", "N stub bore bearing", case, _peak(b), "bear")
        add("Nut cheek", "N stub bore shear-out", case, _peak(sh), "shear")
        tfb = v.th("fork_bridge") if v.name != "18" else 18.0
        vb = fN * (1 - sw_in)
        if boxed:
            perp = np.array([-u_on[1], u_on[0]])
            vb = (fN @ perp)[..., None] * perp * (1 - sw_in)
        mom = 58.0 / 2
        sig = mom * (np.abs(vb[..., 0]) / (tfb * 40**2 / 6) + np.abs(vb[..., 1])
                     / (40 * tfb**2 / 6))
        add("Nut fork bridge", "fixed-fixed bending, 58 mm span", case, _peak(sig), "bend")
        wall = 16.0 if v.name == "18" else (12.0 if v.name == "T12" else 2 * v.t)
        add("Swivel nut", "end wall punching (38 mm washer)", case,
            F / (math.pi * 38 * wall), "shear")
        add("Swivel nut", "nut face bearing, 38 mm washer (5 MPa face)", case,
            F / (math.pi / 4 * (38**2 - 14**2)) * ALLOW[case]["bend"] / 5, "bend")
        add("Thrust case", "thrust face bearing, 1.25 in spread (5 MPa face)", case,
            F / (math.pi / 4 * (31.75**2 - 15.9**2)) * ALLOW[case]["bend"] / 5, "bend")
        add("Swivel nut", "trunnion stub bearing, 16 mm engagement", case,
            F / 2 / (D_BOLT * 16), "bear")
        tcap = v.th("cap") if v.name != "18" else 18.0
        tmount = v.th("mount") if v.name != "18" else 36.0
        add("Thrust cap", "outer stub bore bearing", case, F / 2 / (D_BOLT * tcap), "bear")
        add("Thrust mount", "inner stub bore bearing", case, F / 2 / (D_BOLT * tmount), "bear")
        ttb = v.th("thrust_bridge") if v.name != "18" else 18.0
        add("Thrust bridge", "carries the cap's half, fixed-fixed 66 mm", case,
            F / 2 * 33 / (ttb * 32**2 / 6), "bend")
        # Frames.
        tf = v.th("frame") if v.name != "18" else 18.0
        sin_ = v.share("frame")
        frame = extend_down(poly_of("Bow frame"), v.frame_drop)
        o2, lip, a_pt = (tuple(map(float, g[k])) for k in ("O2", "LIP", "A"))
        loads = [Load(lip, -st["lip_drive"]), Load(o2, -st["fO2"] * sin_),
                 Load(a_pt, st["fA"] * sin_)]
        support = box(-400, -10, 800, 57)
        sig, _ = cut_stress(frame, loads, tf, support)
        add("Drive frame", "in-plane cut sweep", case, _peak(sig), "bend")
        t_lipb = v.tower_t("frame")
        b, sh, _ = bore(frame, lip, -st["lip_drive"], t_lipb, tf)
        add("Drive frame", "lip bore bearing", case, _peak(b), "bear")
        add("Drive frame", "lip bore shear-out", case, _peak(sh), "shear")
        b, sh, _ = bore(frame, o2, st["fO2"] * sin_, tf, tf)
        add("Drive frame", "O2 bore bearing", case, _peak(b), "bear")
        add("Drive frame", "O2 bore shear-out", case, _peak(sh), "shear")
        if v.splits:
            for y in v.splits:
                segs = _sections(frame, "y", y)
                a_, c_, i_, r_ = _inertia(segs)
                fy_ = sum(ld.force for ld in loads if ld.at[1] > y)[..., 1]
                mom_ = sum(cross(np.array(ld.at) - (c_, y), ld.force)
                           for ld in loads if ld.at[1] > y)
                t_s = tf - v.t
                sig_s = np.abs(fy_) / (a_ * t_s) + np.abs(mom_) * r_ / (i_ * t_s)
                add("Drive frame", f"ply split at y {y:g}: the other plies across", case,
                    _peak(sig_s), "bend")
        tower = extend_down(poly_of("Hinge tower"), v.frame_drop)
        tt = v.th("tower") if v.name != "18" else 18.0
        sig, _ = cut_stress(tower, [Load(lip, -st["lip_idle"])], tt, support)
        add("Plain tower", "in-plane cut sweep", case, _peak(sig), "bend")
        b, sh, _ = bore(tower, lip, -st["lip_idle"], tt + (18.0 if v.name == "18"
                                                           else v.th("lip_bearing")), tt)
        add("Plain tower", "lip bore bearing (tower + boss)", case, _peak(b), "bear")
        if boxed:
            plate = drive_plate()
            tp = v.th("plate")
            sig, _ = cut_stress(plate, [Load(o2, -st["fO2"] * (1 - sin_))], tp,
                                box(202, 88, 272, 172))
            add("Drive plate", "in-plane cut sweep from the O2 axle to the cap", case,
                _peak(sig), "bend")
            b, sh, _ = bore(plate, o2, st["fO2"] * (1 - sin_), tp, tp)
            add("Drive plate", "O2 bore bearing", case, _peak(b), "bear")
            add("Drive plate", "O2 bore shear-out", case, _peak(sh), "shear")
        # Saddles: the bottle base blocked (jam) or the methuselah's own weight (work).
        p_bottle = _peak(st["torque"]) / 573.0 if case == "jam" else 0.0
        r_rear = 93.4 + p_bottle * (573 - 61) / (440 - 61)
        t_v = v.th("rear_v") if v.name != "18" else 36.0
        depth = 18.0 + v.rear_deepen
        add("Rear saddle", f"mid-span bending, {depth:g} mm under the apex", case,
            r_rear / 2 * (131 - 50) / (t_v * depth**2 / 6), "bend")
        th_ = v.th("heel") if v.name != "18" else 18.0
        if case == "work":
            add("Heel rest", "heel thrust 83 N out of plane", case,
                83.2 / 2 * (131 - 44.5) / (100 * th_**2 / 6), "bend")
        else:
            add("Heel rest", "heel-end block in plane, 262 mm span", case,
                p_bottle * 262 / 4 / (th_ * 100**2 / 6), "bend")
        tbl = v.th("blade") if v.name != "18" else 18.0
        add("Neck blade", "front reaction (x3 handling momentary), 9 mm under the drain",
            case, (15.7 if case == "work" else 3 * 15.7) / 2 * 110 / (tbl * 9**2 / 6), "bend")
        t_key = {"18": 8.0, "T12": 11.0, "T6": v.t}[v.name]
        add("Seat key", "key bearing on the rib mortise edge", case,
            r_rear / 2 / (14 * t_key), "bear")
        # Base and lateral cases.
        if case == "work":
            for nm, pnm, a_over in (("Plain-side runner", "Idle runner", 274.0),
                                    ("Drive-side runner", "Drive runner", 207.0)):
                tr = v.th("runner") if v.name != "18" else 18.0
                r_ = poly_of(pnm)
                x0 = r_.bounds[0]
                wmin = min(float(np.diff(_sections(r_, "x", x)).sum())
                           for x in np.arange(x0 + 20, x0 + a_over, 10))
                add(nm, f"spans {a_over:g} mm end to sole, half the weight", case,
                    WEIGHT / 2 * a_over / (wmin * tr**2 / 6), "bend")
            tbr = v.th("bridge") if v.name != "18" else 18.0
            add("Landing bridge", "80 N receiver at mid-span 226 mm", case,
                80 * 226 / 4 / (200 * tbr**2 / 6), "bend")
        else:
            tbr = v.th("bridge") if v.name != "18" else 18.0
            for nm in ("Landing bridge", "Stretcher bridge"):
                add(nm, "half the tower roll moment at the runner", case,
                    LATERAL * 550 / 4 / (57 * tbr**2 / 6), "bend")
            th_h = v.th("haunch") if v.name != "18" else 18.0
            add("Haunches", "tower sway moment as a gusset couple", case,
                LATERAL * 550 / 42 / 2 / (25 * th_h), "bend")
            for nm, poly, mem in (("Drive frame", frame, "frame"),
                                  ("Plain tower", tower, "tower")):
                worst = 0.0
                for y in np.arange(70, 520, 10):
                    segs = _sections(poly, "y", y)
                    if len(segs):
                        width = float((segs[:, 1] - segs[:, 0]).sum())
                        tt_ = v.tower_t(mem, y)
                        worst = max(worst, LATERAL * (550 - y) / (width * tt_**2 / 6))
                add(nm, "sway: 50 N sideways at the lip, weak axis", case, worst, "bend")
    return out


def deflections(v):
    """Deflections (mm) under the working loads and the sway load."""
    g = mech()
    st = statics("work")
    t_rib = v.th("rib") if v.name != "18" else 18.0
    rib = poly_of("Tray rib")
    p = _peak(st["P"])
    tip = 0.0
    for u in np.arange(180, 440, 5.0):
        segs = _sections(rib, "x", u)
        _, _, i, _ = _inertia(segs)
        tip += p * (440 - u) ** 2 * 5.0 / (E * i * t_rib)
    out = {"rib_rear_saddle_mm": tip}
    for nm, src in (("drive_frame", "Bow frame"), ("plain_tower", "Hinge tower")):
        mem = "frame" if nm == "drive_frame" else "tower"
        poly = extend_down(poly_of(src), v.frame_drop)
        d = 0.0
        for y in np.arange(60, 545, 5.0):
            segs = _sections(poly, "y", y)
            if len(segs):
                width = float((segs[:, 1] - segs[:, 0]).sum())
                d += LATERAL * (550 - y) ** 2 * 5.0 / (E * width * v.tower_t(mem, y)**3 / 12)
        out[nm + "_sway_mm"] = d
    tr = v.th("runner") if v.name != "18" else 18.0
    out["runner_end_mm"] = WEIGHT / 2 * 274.0**3 / (3 * E * 129 * tr**3 / 12)
    th_ = v.th("heel") if v.name != "18" else 18.0
    out["heel_rest_mm"] = 83.2 * 262**3 / (48 * E * 100 * th_**3 / 12)
    tbr = v.th("bridge") if v.name != "18" else 18.0
    out["landing_bridge_mm"] = 80 * 226**3 / (48 * E * 200 * tbr**3 / 12)
    w, _ = v.xk
    tl = v.th("xk") if v.name != "18" else 18.0
    length = float(np.linalg.norm(g["X"][0] - g["K"][0]))
    out["xk_stretch_jam_mm"] = _peak(statics("jam")["Q"]) * length / (E * w * tl)
    return {k: round(val, 2) for k, val in out.items()}


# ---- report ------------------------------------------------------------------------------

CHANGES = {
    "Tray rib": "T12 one 12 mm ply, through key mortises, washers under the seat screws; "
                "T6 inner (mortises) + outer (screw holes) plies; identical left/right; "
                "12 mm bosses at the lip and X bores",
    "X-K link": "T12 widened 28 -> 48 mm, eyes r 30 (out-of-plane buckling); T6 three "
                "plies, 18.6 mm, as drawn",
    "Lower bell": "boxed drive: an outer bell plate on the O2 axle takes the screw's 56 mm "
                  "offset couple out (fails at 18 mm as drawn)",
    "Outer bell plate": "new: the outer nut cheek grown to O2",
    "Nut cheek": "inner cheek only (the outer is the outer bell plate)",
    "Nut fork bridge": "simply thinner (now only the cross-arm shear passes through it)",
    "Swivel nut": "layers 4 x 12 / 8 x 6.2 with the hex pocket cut in the middle layers",
    "Thrust case": "layers 4 x 12 / 8 x 6.2; face bearing is thickness-independent",
    "Thrust cap": "bonded to the new drive plate; outer stub through-bolted",
    "Thrust mount": "3 x 12 / 6 x 6.2 laminated; inner stub through-bolted via the frame",
    "Thrust bridge": "simply thinner",
    "Drive frame": "two plies (T12 24 mm) / three (T6 18.6, Ponoko splits staggered); "
                   "foot grown 6 mm on the 12 mm runner (T12); bore at A for the stub bolt",
    "Plain tower": "two plies / three plies (sway stiffness, not strength)",
    "Drive plate": "new: outer frame plate from the thrust cap to the O2 axle's outer end; "
                   "carries the guard (cover cleats dropped)",
    "Rear saddle": "12 mm deeper below the V apex, 2 x 12 / 4 x 6.2 laminated",
    "Heel rest": "2 x 12 / 4 x 6.2 laminated (24 mm ends for the barrel nuts)",
    "Neck blade": "simply thinner; ears laminate the ends to 24 mm for the barrel nuts",
    "Seat key": "12 mm (T12, through mortise) / 6.2 mm in a 6.2 pocket (T6)",
    "Plain-side runner": "simply thinner (T12) / three plies (T6, keeps the pivot heights)",
    "Drive-side runner": "simply thinner (T12) / three plies (T6)",
    "Landing bridge": "2 x 12 / 3 x 6.2: keeps the receiver at its height",
    "Stretcher bridge": "2 x 12 / 3 x 6.2 (same screws as the landing bridge)",
    "Haunches": "simply thinner, 12 / 5 mm taller to reach the sole",
}


def summary(results):
    """Per part: min safety factor (jam, work) and the governing check per variant."""
    parts = list(dict.fromkeys(c.part for cs in results.values() for c in cs))
    rows = []
    for part in parts:
        row = {"part": part, "change": CHANGES.get(part, "")}
        for name, cs in results.items():
            mine = [c for c in cs if c.part == part]
            for case in ("jam", "work"):
                sel = [c for c in mine if c.case == case]
                if sel:
                    w = min(sel, key=lambda c: c.sf)
                    row[f"{name}_{case}"] = round(w.sf, 2)
                    row[f"{name}_{case}_check"] = w.check
        rows.append(row)
    return rows


def clearances(v):
    """Least in-plane gaps (mm) over the sweep for the new or widened parts in their layer."""
    g = mech()
    cap = poly_of("Thrust cap")
    out = {}
    ob = outer_bell()
    out["outer_bell_to_thrust_cap"] = min(
        translate(rotate(ob, a, origin=(0, 0)), *g["O2"]).distance(cap) for a in g["tilt"])
    w, eye = v.xk
    lip = Point(g["LIP"]).buffer(19.0)             # lip bolt washer
    out["link_to_lip_washer"] = min(
        LineString([x, k]).buffer(max(w / 2, eye)).distance(lip)
        for x, k in zip(g["X"], g["K"], strict=True))
    return {k: round(float(val), 1) for k, val in out.items()}


def per_part_usd(v):
    """Per-profile price on fork_lean's law (fitted to SendCutSend's 9 mm quotes): an
    upper indication for a per-part shop, not a quote for 12 or 6.2 mm."""
    from spiderpig import fork_lean as fl
    return round(sum(fl.scs_file(p.poly, p.qty) for p in v.profiles), 2)


def min_sf(v, case="jam"):
    """Each part's least safety factor in a case, {part: sf}."""
    out: dict[str, float] = {}
    for c in checks(v):
        if c.case == case:
            out[c.part] = min(out.get(c.part, 99.0), c.sf)
    return out


def write(v, folder):
    from spiderpig import fork_travel as ft
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for p in v.profiles:
        path = folder / f"{p.key}.dxf"
        ft.dxf(p.poly, path)
        x0, y0, x1, y1 = p.poly.bounds
        cut = sum(r.length for r in (p.poly.exterior, *p.poly.interiors))
        rows.append([path.name, p.part, p.qty, round(x1 - x0, 1), round(y1 - y0, 1),
                     round(p.poly.area / 100, 1), round(cut / 10, 1)])
    with (folder / "parts.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["file", "part", "qty", "bbox_w_mm", "bbox_h_mm", "area_cm2",
                    "cut_length_cm"])
        w.writerows(rows)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    variants = {n: variant(n) for n in ("18", "T12", "T6")}
    results = {n: checks(v) for n, v in variants.items()}
    report = {"assumptions": ASSUMPTIONS, "allowables": ALLOW, "loads_n": F_CASE,
              "summary": summary(results),
              "deflections_mm": {n: deflections(v) for n, v in variants.items()}}
    for n in ("T12", "T6"):
        v = variants[n]
        rows = write(v, a.out / n)
        report[n] = {"pieces": sum(p.qty for p in v.profiles), "profiles": len(v.profiles),
                     "area_m2": round(sum(r[2] * r[5] for r in rows) / 1e4, 3),
                     "cut_m": round(sum(r[2] * r[6] for r in rows) / 100, 1),
                     "bed_ok_795x395": all(fits_bed(p.poly) for p in v.profiles),
                     "scs_law_usd_upper": per_part_usd(v),
                     "clearances_mm": clearances(v),
                     "extra_hardware": v.extra,
                     "extra_usd": round(sum(e[1] for e in v.extra), 2), "steps": v.steps}
        (a.out / n / "checks.json").write_text(json.dumps(
            [c.__dict__ | {"sf": round(c.sf, 3)} for c in results[n]], indent=1))
    (a.out / "thin.json").write_text(json.dumps(report, indent=1, default=float))
    for r in report["summary"]:
        print(f"{r['part']:18s}", *(f"{n}:{r.get(n + '_jam', '-')}/{r.get(n + '_work', '-')}"
                                    for n in variants), "|", r.get("T12_jam_check", ""))
    for n in ("T12", "T6"):
        print(n, {k: report[n][k] for k in ("pieces", "profiles", "area_m2", "cut_m",
                                            "bed_ok_795x395", "extra_usd")})
    print(report["deflections_mm"])


if __name__ == "__main__":
    main()
