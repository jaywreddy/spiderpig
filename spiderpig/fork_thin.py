"""Fork Travel in thin birch: T12 (1/2 in, routed), T6 (1/4 in, laser), T12L (lean 1/2 in).

The mechanism, every pivot position and the five bottle settings are those of
`fork_travel.build`; only how the wood is made changes. `python -m spiderpig.fork_thin`
checks every wood part at 18 mm (as drawn today), T12, T6 and T12L and writes
build/fork/thin/{T12,T6,T12L}/: one DXF per distinct part (outlines and through-holes, mm),
parts.csv and checks.json. T12L is T12 cut down for Upstate CNC's per-part pricing
(`upstate_usd`): every part at least its 88.9 x 50.8 mm minimum, few pierced parts.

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
from itertools import pairwise
from pathlib import Path
from typing import cast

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


def _weighted(c, thick):
    """A cut's section with a second ply of the same sheet where `thick` covers it:
    area, centroid and inertia per unit sheet thickness, sampled every 0.5 mm."""
    s = np.concatenate([np.arange(a + 0.25, b, 0.5) for a, b in c.segs])
    xy = c.origin + s[:, None] * c.e
    w = 1.0 + shapely.contains_xy(thick, xy[:, 0], xy[:, 1])
    a = 0.5 * w.sum()
    sc = 0.5 * (w * s).sum() / a
    return a, sc, 0.5 * (w * (s - sc) ** 2).sum(), np.abs(s - sc).max()


def cut_stress(poly, loads, t, support=None, step=9.0, dang=15.0, thick=None):
    """Peak |N|/A + |M| c / I over every cut and tilt (2, n_tilt), with the worst cut.
    `thick`: where a second ply of the same sheet doubles the section (T12L)."""
    pts = tuple((float(p.at[0]), float(p.at[1])) for p in loads)
    cuts = _cuts(poly.wkb, pts, support.wkb if support is not None else b"",
                 step, dang)
    best = (np.zeros(loads[0].force.shape[:2]), None)
    worst = -1.0
    for c in cuts:
        s = np.array(c.segs)
        length = s[:, 1] - s[:, 0]
        if thick is not None and not thick.is_empty:
            a, sc, inertia, reach = _weighted(c, thick)
        else:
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


def drive_plate(pilots=True):
    """Outer frame plate on the thrust cap's face, carrying the O2 axle's outer end."""
    g = mech()
    (ox, oy), (ax, ay) = g["O2"], g["A"]
    hull = unary_union([f.disc((ox, oy), 34), f.disc((ax, ay), 35),
                        box(ax - 16, ay, ax + 16, ay + 49)]).convex_hull
    hull = hull.buffer(-8).buffer(8)
    hull = f.holes(hull, (ox, oy), (ax, ay))
    if not pilots:
        return hull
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


# ---- T12L: the lean 1/2 in list (Upstate CNC per-part pricing) ----------------------------

UPSTATE_MIN = (50.8, 88.9)       # mm, short and long side; smaller parts are refused
LEAN_PLIES = {"frame": 1, "tower": 1}
LIP_XY = (0.0, 550.0)
# Park pin: 5/16 in in 8.2 mm holes (Upstate mills those with its 1/4 in cutter; a 6.5 mm
# hole calls a 1/8 in one), 27 mm from the lip in noses grown to r40 (T12: 1/4 in at 24).
PARK_PIN = {"hole": 8.2, "r": 27.0, "nose": 40.0}


def park_holes(poly, lip=LIP_XY, frame=True):
    """Swap the drawn park holes near the lip for PARK_PIN's, the nose grown to r40."""
    from spiderpig import fork_travel as ft
    keep = [r for r in poly.interiors
            if not (Polygon(r).area < 60 and Point(lip).distance(Polygon(r)) < 30)]
    body = unary_union([Polygon(poly.exterior), f.disc(lip, PARK_PIN["nose"])])
    assert isinstance(body, Polygon)
    out = Polygon(Polygon(body).exterior, keep)
    if frame:
        for a in (0, ft.PARK):
            out = f.holes(out, tuple(np.add(lip, rot(np.array([0.0, -PARK_PIN["r"]]), a))),
                          r=PARK_PIN["hole"] / 2)
    return out
FORK_TIE = (25.0, -94.0)         # the bolt and sleeve that replace the nut fork bridge
R_TOOL = 5.0                     # dog-bones and reliefs Upstate's ~3/8 in main cutter can make
LEAN_DIMS = {
    "tenon_h": 26.5,             # tenon height in the crosspiece's plane (v)
    "tenon_len": 8.0,            # into the 12 mm rib: 10 mm runner travel still releases it
    "mortise_w": 13.0,           # across the ply (u): 1/2 in nominal sheet, 12.0-12.7 actual
    "slot": 11.0,                # 1/4-20 seat screw; 11 mm so the main cutter makes it
    "nut": (14.5, 11.0),         # 1/4-20 square nut (7/16 x 7/32) pocket (v, z), r5 corners
    "nut_z": 99.0,               # pocket's inner face: a 2 in screw from the rib's outer face
    "slot_end": 92.0,
    "rib_margin": 9.0,           # rib material kept around each mortise
    "layer": (89.0, 52.0),       # swivel and thrust-case layers (y', z): Upstate's minimum
    "tab": 89.2,                 # thrust mount/cap top, thrust bridge width
    "tab_dx": 6.0,               # ... shifted off A, away from the bell's sweep
    "tab_neck": 50.0,            # mount/cap neck from the A disc up to the bridge
    "bridge_y": (190.0, 202.0),  # thrust bridge, above the 89 mm case's 10 deg sweep
    "frame_tabs": {"frame": ((-60.0, -10.0), (215.0, 265.0)),
                   "tower": ((-20.0, 30.0), (95.0, 140.0))},
    "frame_x": (-80.0, 278.0),   # drive frame's foot trimmed to the A lobe
    "post_x": (-30.0, 75.0),     # plain tower post, and its foot's end
    "post_foot": 150.0,
    "small_wheel_r": 45.0,
    "doubler_x": {"frame": (-70.0, 40.0), "tower": (-100.0, 90.0)},
    "doubler_top": {"frame": 600.0, "tower": 300.0},
}


# Each T12L step on Upstate's law (USD with the $35 job fee, before freight) and the least
# jam safety factor after it; T12 priced its 19 refused small parts as if enlarged.
LEAN_LOG = [
    ("T12 as drawn: 56 pieces, 19 of them under Upstate's minimum", 307.08, 1.48),
    ("Small parts merged or bought: tenons on the crosspieces with T-slot square nuts in "
     "place of the six keys and barrel nuts; bosses, lip bearing, neck ears, soles, "
     "haunches and the nut fork bridge (now a bolt tie) dropped; one-ply identical bridges "
     "and a receiver pad; one-ply heel rest and neck blade; swivel, case and mount layers "
     "at the 89 x 52 mm minimum with U-slots; decorative windows closed; outlines turned "
     "to their least box; frames one ply with glued column doublers (35 pieces)",
     207.63, 1.46),
    ("Plain tower as a straight post; drive frame's foot trimmed; runner locators "
     "dropped; plain rib without the X bore; 28 mm heel slots; neck blade ears to 51 mm",
     196.03, 1.46),
    ("Doublers sized to the drawn 18 mm design's sway, not T12's", 193.90, 1.46),
    ("Bridge screw slots run out through the bridge ends (no pierce); hex pocket in the "
     "bell for the inner trunnion stub's head", 189.23, 1.46),
    ("Tower foot to 150 mm, drive foot to 278 mm", 187.13, 1.46),
    ("Thrust bridge raised clear of the 89 mm case's 10 deg sweep, 50 mm mount necks",
     187.52, 1.46),
    ("Live Upstate estimate of that set: $212.16 (+13 %): its 6.6 mm slots, T-slots and "
     "r3.3 dog-bones call a 1/8 in cutter. Features resized to its drill and 1/4 in "
     "classes: 8 mm T-slots and slots, r4 reliefs, 8 mm webbing slots, 8.2 mm tee-nut "
     "holes, 16 mm doubler park clearances, 5/16 in park pins in 8.2 mm holes at 27 mm "
     "(noses r40), relieved hex pocket, no guard pilots (tool-class law $181.78)",
     187.39, 1.46),
    ("Live: $202.80. 11 mm slots and r5 reliefs (Upstate's ~3/8 in main cutter makes them)"
     "; live $193.39, the T-slots' square ends still calling a second cutter", 187.56, 1.46),
    ("Router rules for any shop: round slot ends, outline corners r4.8, hole corners r3.2, "
     "no web under 5 mm, relieved swivel hex (tool-class law $172.34)", 187.33, 1.46),
]
# Live Upstate guest estimates of the T12L files, 14 Dec 2026 (USD with the $35 job fee).
LEAN_LIVE = [("first T12L set (6.6 mm slots, T-slots, r3.3 dog-bones)", 212.16, 187.54),
             ("drill and 1/4 in feature classes", 202.80, 187.43),
             ("11 mm slots, r5 reliefs", 193.39, 187.59),
             ("final files: router rules (round slot ends, r4.8 / r3.2 corners); the three "
              "tenoned crosspieces still ~$2.70 each over the tool law", 187.76, 187.33)]
LEAN_BENCH = [
    "Seat tenon and T-slot square nut: prong shear SF 1.51; fit of the 12 mm tenon in the "
    "13 mm mortise on the sheet Upstate actually stocks; nut pull-through when snugged.",
    "Frame tabs glued into the runner slots, no screws: twist and pull on a sample joint.",
    "Fork tie (1/2 in bolt in an EMT sleeve), SF 1.46 on the bolt alone.",
    "Thrust face on nylon over a fender washer, SF 1.48 (as T12).",
    "U-slotted swivel, case and mount layers: the rod stays captured with the slots "
    "alternating; glue-up square.",
    "Trunnion stubs still go 16 mm into the swivel and case edges: a drilled hole the "
    "cutter cannot make (as T12); a drill guide or a shop.",
    "Sway with the doublers: 2.6 mm (drive) and 4.4 mm (plain) at 50 N in the cantilever "
    "model, against 4.9 / 5.3 for the drawn 18 mm design.",
]


# Router rules for T12L (any CNC shop, Common Panels' included): a 1/4 in bit, so every
# hole and slot at least 6.5 mm wide, every wall and every hole's edge distance at least
# 5 mm, inside corners at the bit's radius or more. Upstate's main cutter is ~3/8 in, so
# the outer outline's inside corners are drawn at r4.8 (smaller ones call a second tool).
ROUTER = {"bit_r": 3.2, "min_slot": 6.5, "min_wall": 5.0, "outer_r": 4.8}


def finish_corners(poly):
    """Inside corners as a router leaves them: the outline's at `outer_r`, the holes' at
    the bit radius (round holes and dog-boned pockets are unchanged)."""
    def keep(void, r):
        return void.difference(void.buffer(-r, quad_segs=16).buffer(r, quad_segs=16))
    web = ROUTER["min_wall"] / 2 - 0.05          # no web or toe under 5 mm
    poly = _one(poly.buffer(-web, quad_segs=16).buffer(web, quad_segs=16))
    outer = Polygon(poly.exterior)
    void = box(*outer.bounds).buffer(20).difference(outer)
    outer = unary_union([outer, keep(void, ROUTER["outer_r"])])
    holes = [Polygon(r) for r in poly.interiors]
    holes = [h.buffer(-ROUTER["bit_r"], quad_segs=16).buffer(ROUTER["bit_r"], quad_segs=16)
             if 4 * math.pi * h.area / h.exterior.length**2 < 0.97 else h for h in holes]
    out = Polygon(_one(outer).exterior, [h.exterior for h in holes if not h.is_empty])
    # Close hairline gaps the unions leave, so no ring touches itself once offset.
    out = _one(out.buffer(0.05, quad_segs=16).buffer(-0.05, quad_segs=16)).simplify(0.01)
    return f.orient_polygons(out)


def router_faults(poly):
    """What breaks the router rules: holes or slots under 6.5 mm, walls or hole edge
    distances under 5 mm, inside corners tighter than the bit."""
    out = []
    x0, y0 = poly.bounds[:2]
    if not all(r.is_simple for r in translate(rot_min(poly), -x0, -y0).interiors) or \
            not translate(rot_min(poly), -x0, -y0).exterior.is_simple or not poly.is_valid:
        out.append("an outline touches or crosses itself")
    rings = [poly.exterior, *poly.interiors]
    for i, a in enumerate(rings):
        for b in rings[i + 1:]:
            gap = a.distance(b)
            if gap < ROUTER["min_wall"] - 0.05:
                out.append(f"wall {gap:.1f} mm")
    for ring in poly.interiors:
        hole = Polygon(ring)
        if hole.buffer(-ROUTER["min_slot"] / 2 + 0.05).is_empty:
            out.append(f"hole/slot under {ROUTER['min_slot']} mm")
    outer = Polygon(poly.exterior)
    void = box(*outer.bounds).buffer(20).difference(outer)
    voids = [void] + [Polygon(r) for r in poly.interiors]
    for v_ in voids:
        r = ROUTER["bit_r"] - 0.05
        gone = v_.difference(v_.buffer(-r, quad_segs=16).buffer(r, quad_segs=16))
        big = [g for g in shapely.get_parts(gone) if g.area > 1.0]
        if big:
            area = sum(g.area for g in big)
            out.append(f"corner tighter than r{ROUTER['bit_r']} ({area:.1f} mm2)")
    r = ROUTER["min_wall"] / 2 - 0.1
    thin = poly.difference(poly.buffer(-r, quad_segs=16).buffer(r, quad_segs=16))
    slivers = [g for g in shapely.get_parts(thin) if g.area > 6.0]
    if slivers:
        out.append(f"web under {ROUTER['min_wall']} mm ({max(g.area for g in slivers):.0f} mm2)")
    return out


def shelf_fits(v, w, h, gap=10.0, margin=15.0):
    """A quick sufficient test that every piece fits one w x h sheet: least-area boxes,
    long side along x, in rows tallest first (the true-shape nest packs tighter)."""
    boxes = []
    for p in v.profiles:
        bw, bh = bbox_wh(rot_min(p.poly))
        boxes += [(max(bw, bh), min(bw, bh))] * p.qty
    boxes.sort(key=lambda b: -b[1])
    x = y = row = 0.0
    width, height = w - 2 * margin, h - 2 * margin
    for bw, bh in boxes:
        if bw > width:
            bw, bh = bh, bw
        if x + bw > width:
            x, y, row = 0.0, y + row + gap, 0.0
        if y + bh > height or bw > width:
            return False
        x, row = x + bw + gap, max(row, bh)
    return True


def rot_min(poly):
    """The outline turned to its least-area bounding box (Upstate prices the box)."""
    rect = poly.minimum_rotated_rectangle
    xy = np.array(rect.exterior.coords)
    best, ang = None, 0.0
    for a, b in pairwise(xy):
        deg = -math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        x0, y0, x1, y1 = rotate(poly, deg, origin="centroid").bounds
        if best is None or (x1 - x0) * (y1 - y0) < best - 1e-6:
            best, ang = (x1 - x0) * (y1 - y0), deg
    out = rotate(poly, ang, origin="centroid")
    x0, y0, x1, y1 = out.bounds
    if (x1 - x0) * (y1 - y0) >= box(*poly.bounds).area - 1e-6:
        return poly
    return f.orient_polygons(out)


def bbox_wh(poly):
    x0, y0, x1, y1 = poly.bounds
    return x1 - x0, y1 - y0


def hex_pocket(af, r=R_TOOL):
    """A hex pocket with a relief at each corner, so a bolt head's sharp corners seat."""
    rv = af / math.sqrt(3)
    return unary_union([hexagon(af)] + [Point((rv - r) * math.cos(math.radians(30 + 60 * k)),
                                              (rv - r) * math.sin(math.radians(30 + 60 * k)))
                                        .buffer(r) for k in range(6)])


def rrect(cx, cy, w, h, r=R_TOOL):
    """A pocket with corners rounded to the cutter (no dog-bones: what sits in it is
    smaller than the pocket, e.g. a square nut)."""
    return box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2).buffer(-r).buffer(r)


def dog_rect(cx, cy, w, h, r=R_TOOL):
    """A square-cornered pocket a round cutter can make: a dog-bone at each corner."""
    d = r / math.sqrt(2)
    rect = box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
    return unary_union([rect] + [Point(cx + sx * (w / 2 - d), cy + sy * (h / 2 - d)).buffer(r)
                                 for sx in (-1, 1) for sy in (-1, 1)])


def lean_stations():
    """Tenon centres in the rib (u, v): neck (one slot), rear and heel, five sizes each.
    The heel face and the rear saddle's centre keep their drawn stations; the tenon ply
    sits beside them, so the mortises move (heel -3 mm, rear -6 mm, neck to the blade)."""
    from spiderpig import fork_travel as ft
    front, rear, heel = zip(*(f._mounts(f.setting("fork", k)) for k in ft.SIZES),
                            strict=True)
    return ([(58.0, v) for _, v in front], [(u - 6.0, v) for u, v in rear],
            [(u - 3.0, v) for u, v in heel])


def lean_rib():
    """One rib for both sides: the drawn outline, no decorative windows, tenon mortises
    with dog-bones, material grown to keep `rib_margin` round each mortise."""
    d = LEAN_DIMS
    rib = poly_of("Tray rib")
    front, rear, heel = lean_stations()
    w, h = d["mortise_w"], d["tenon_h"] + 0.4
    slot = unary_union([dog_rect(u, v, w, h) for u, v in front]).convex_hull
    mortises = [dog_rect(u, v, w, h) for u, v in (*rear, *heel)]
    grown = unary_union([Polygon(rib.exterior), f.disc((0.0, 0.0), PARK_PIN["nose"])]
                        + [m.envelope.buffer(d["rib_margin"], 4) for m in (slot, *mortises)])
    grown = grown.buffer(4).buffer(-4)
    out = f.holes(Polygon(grown.exterior), (0.0, 0.0), tuple(mech()["K_loc"]))
    out = f.holes(out, (0.0, -PARK_PIN["r"]), r=PARK_PIN["hole"] / 2)
    return f.orient_polygons(out.difference(unary_union([slot, *mortises])))


def heel_rest():
    """The drawn heel rest with its webbing slots lengthened to 28 mm (25 mm webbing)."""
    from spiderpig import fork_mounts as mounts
    a = math.radians(mounts._phi()[0])
    slots = []
    for side in (-1, 1):
        def end(d, side=side):
            return (side * (mounts.ANCHOR_RADIUS * math.cos(a) - d * math.sin(a)),
                    mounts.ANCHOR_RADIUS * math.sin(a) + d * math.cos(a))
        slots.append(f.capsule(end(-8.5), end(8.5), 5.5))    # 28 x 11 mm
    return box(-131, -58, 131, 42).difference(unary_union(slots))


def tenoned(poly, v, z_end=131.0):
    """A crosspiece (z, v) with a tenon at each end and a T-slot for a square nut."""
    d = LEAN_DIMS
    hh, ln = d["tenon_h"] / 2, d["tenon_len"]
    add, cut = [], []
    for s in (-1, 1):
        a, b = sorted((s * z_end, s * (z_end + ln)))
        add.append(box(a, v - hh, b, v + hh))
        cut.extend(Point(s * (z_end - R_TOOL / math.sqrt(2)),   # shoulder reliefs
                         v + sv * (hh + R_TOOL / math.sqrt(2))).buffer(R_TOOL)
                   for sv in (-1, 1))
        cut.append(f.capsule((s * (d["slot_end"] + d["slot"] / 2), v),
                             (s * (z_end + ln + d["slot"]), v), d["slot"] / 2))
        nv, nz = d["nut"]
        cut.append(rrect(s * (d["nut_z"] + nz / 2), v, nz, nv))
    return _one(unary_union([poly, *add]).difference(unary_union(cut)))


def _one(geom):
    """The part itself; a relief may clip off a corner sliver under 2 mm2."""
    parts = sorted(shapely.get_parts(geom), key=lambda g: -g.area)
    if len(parts) > 1 and parts[1].area > 2.0:
        raise ValueError(f"part split: pieces {[round(g.area) for g in parts]}")
    return parts[0]


def frame_tabs(poly, member):
    """Two tabs from the frame's foot (y 12) down into slots in the 12 mm runner."""
    bottom = poly.bounds[1]
    tabs = [box(x0, bottom - 11.5, x1, bottom + 0.5)
            for x0, x1 in LEAN_DIMS["frame_tabs"][member]]
    relief = [Point(x + sx * R_TOOL / math.sqrt(2), bottom + R_TOOL / math.sqrt(2))
              .buffer(R_TOOL) for (x0, x1) in LEAN_DIMS["frame_tabs"][member]
              for x, sx in ((x0, -1), (x1, 1))]
    return _one(unary_union([poly, *tabs]).difference(unary_union(relief)))


def second_ply(member, poly):
    """A glued doubler on the column of a single-ply frame (outer face), for sway: the
    column from just above the runner to `doubler_top`, no bore inside it (a U-slot
    clears the O2 axle), so it carries no hole fee."""
    x0, x1 = LEAN_DIMS["doubler_x"][member]
    top = LEAN_DIMS["doubler_top"][member]
    if x0 >= x1:
        return Polygon()
    dbl = poly.intersection(box(x0, 14.0, x1, top))
    dbl = Polygon(max(shapely.get_parts(dbl), key=lambda g: g.area).exterior)
    if member == "frame":
        o2 = tuple(mech()["O2"])
        dbl = dbl.difference(f.capsule(o2, (o2[0] - 150, o2[1]), 6.5))
    dbl = _one(dbl.buffer(-2).buffer(2))
    if top > 550:                       # up to the lip: its bore, and 16 mm clearance
        near = [Polygon(r) for r in poly.interiors   # (no drill) for the park pin
                if Polygon(r).centroid.y > 500 and Polygon(r).area < 200]
        dbl = Polygon(dbl.exterior, [r.exterior for r in near if r.area > 100])
        dbl = f.holes(dbl, *[r.centroid.coords[0] for r in near if r.area <= 100], r=8.0)
        dbl = _one(unary_union([dbl, f.disc(LIP_XY, PARK_PIN["nose"])
                                .difference(f.disc(LIP_XY, 6.5))
                                .difference(unary_union([Point(r.centroid).buffer(8.0)
                                                         for r in near if r.area <= 100]))]))
    return f.orient_polygons(dbl)


def post_tower(v):
    """The plain tower as a straight post: it carries only the lip (277 N at a jam, nearly
    vertical), so the drawn curved brace was sway stiffness the doubler now gives. The
    service window, park holes and lip bore stay where they were."""
    tower = extend_down(poly_of("Hinge tower"), v.frame_drop)
    x0, x1 = LEAN_DIMS["post_x"]
    foot = LEAN_DIMS["post_foot"]
    bottom = tower.bounds[1]
    body = f.join(box(x0, bottom, x1, 550), f.disc(LIP_XY, 35),
                  Polygon([(x0, bottom), (foot, bottom), (foot, bottom + 30),
                           (x1, bottom + 190), (x0, bottom + 190)]), fillet=12)
    body = body.intersection(box(-1e4, bottom, 1e4, 1e4))
    assert isinstance(tower, Polygon)
    assert isinstance(body, Polygon)
    keep = [r for r in tower.interiors if Polygon(r).area < 3000]
    return f.orient_polygons(park_holes(Polygon(Polygon(body).exterior, keep)))


def lean_frame(member, v):
    if member == "tower":
        return post_tower(v)
    poly = extend_down(poly_of("Bow frame"), v.frame_drop)
    lo, hi = LEAN_DIMS["frame_x"]
    poly = _one(poly.intersection(box(lo, -1e4, hi, 1e4)).buffer(3).buffer(-3))
    drawn_ = extend_down(poly_of("Bow frame"), v.frame_drop)
    assert isinstance(drawn_, Polygon)
    poly = Polygon(poly.exterior, list(drawn_.interiors))
    if member == "frame":
        poly = f.holes(poly, tuple(mech()["A"]))
    return park_holes(poly)


def lean_runner(member):
    """The drawn runner without the two locator holes (two bridge screws per runner,
    512 mm apart in parallel slots, already square it to the bridges)."""
    z0, z1, zc = (-235, -106, -130) if member == "tower" else (120, 278, 151)
    rail = box(-192, z0, 516, z1).buffer(-39).buffer(39)
    return f.holes(rail, (-72, zc), (440, zc), r=4.1)    # tee-nut barrels, milled


def lean_bridge():
    """Both base bridges: the stretcher strip, no locator slots, and each screw slot run
    out through the bridge's end: its inner end is still the engaged stop, the screw has
    21 mm of release travel (10 needed), and the part is never pierced."""
    x = 440
    shape = box(x - 32, -151, x + 32, 173).buffer(-15).buffer(15)
    for z, end in ((-130, -160), (151, 182)):
        shape = shape.difference(f.capsule((x, z), (x, end), 5.5))
    return f.orient_polygons(shape)


def runner_slots(poly, member, v):
    """Through slots in a runner for the frame's tabs (runner coordinates are x, z)."""
    zf = (206.0, 206.0 + v.th("frame")) if member == "frame" else \
        (-152.0 - v.th("tower"), -152.0)
    slots = [dog_rect((x0 + x1) / 2, sum(zf) / 2, x1 - x0 + 0.5, zf[1] - zf[0] + 0.5)
             for x0, x1 in LEAN_DIMS["frame_tabs"][member]]
    return poly.difference(unary_union(slots))


def layer(slot_r, open_dir=None, hexa=False):
    """A swivel or thrust-case layer, 89 (y') x 52 (z) mm: a bore, or a U-slot open to one
    edge (no pierce, no hole fee; alternate layers face opposite ways)."""
    hy, hz = LEAN_DIMS["layer"][0] / 2, LEAN_DIMS["layer"][1] / 2
    blank = box(-hz + 3, -hy + 3, hz - 3, hy - 3).buffer(3)
    cut = hex_pocket(20.4) if hexa else f.disc((0, 0), slot_r)
    width = 20.4 if hexa else 2 * slot_r
    if open_dir is not None:
        cut = unary_union([cut, box(-width / 2, 0, width / 2, open_dir * (hy + 1))
                           if open_dir > 0 else box(-width / 2, -hy - 1, width / 2, 0)])
    return blank.difference(cut)


def mount_layer(bore=False, open_deg=-90.0):
    """Thrust mount / cap: the drawn block widened at the top to carry the thrust bridge."""
    g = mech()
    ax, ay = g["A"]
    y0, y1 = LEAN_DIMS["bridge_y"]
    half = LEAN_DIMS["tab"] / 2
    dx = LEAN_DIMS["tab_dx"]
    neck = LEAN_DIMS["tab_neck"] / 2
    blk = f.join(f.disc((ax, ay), 35), box(ax - neck, ay, ax + neck, y1),
                 box(ax - half + dx, y0 - 6, ax + half + dx, y1), fillet=6)
    if bore:
        return f.holes(blk, (ax, ay))
    return blk.difference(f.capsule((ax, ay), np.add((ax, ay), f.polar(60, open_deg)), 6.5))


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
    shapes: dict = field(default_factory=dict)  # member -> outline the checks use (T12L)
    ply2: dict = field(default_factory=dict)    # "frame"/"tower" -> partial second ply
    dims: dict = field(default_factory=dict)    # resized small parts (T12L), mm

    def th(self, member):
        return self.plies[member] * self.t

    def tower_t(self, member, y=0.0):
        """A tower's wood thickness at height y (one ply fewer across a Ponoko split)."""
        return 18.0 if self.name == "18" else self.th(member)

    def section(self, member, poly, y):
        """Weak-axis (I, c) of a frame's horizontal section at y: a partial second ply
        (T12L) doubles only the width it covers; each strip bends about its own plane."""
        segs = _sections(poly, "y", y)
        if not len(segs):
            return 0.0, 0.0
        width = float((segs[:, 1] - segs[:, 0]).sum())
        if member not in self.ply2:
            t = self.tower_t(member, y)
            return width * t**3 / 12, t / 2
        s2 = _sections(self.ply2[member], "y", y)
        w2 = float((s2[:, 1] - s2[:, 0]).sum()) if len(s2) else 0.0
        t1, t2 = self.t, 2 * self.t
        return w2 * t2**3 / 12 + (width - w2) * t1**3 / 12, (t2 if w2 else t1) / 2

    def bore_t(self, member, at):
        """A frame's wood thickness at a bore: two plies where the partial ply covers it."""
        if member not in self.ply2:
            return self.th(member)
        dbl = self.ply2[member]
        covered = not dbl.is_empty and Polygon(dbl.exterior).contains(Point(at))
        return self.th(member) + self.t if covered else self.th(member)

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
    elif name == "T12L":
        plies = dict(BASE_PLIES, frame=LEAN_PLIES["frame"], tower=LEAN_PLIES["tower"],
                     outer_bell=1, swivel=4, thrust_case=4, plate=1, cleat=0, land=0,
                     key=0, lip_bearing=0, blade=1, ear=0, sole=0, haunch=0, rear_v=2,
                     heel=1, bridge=1, mount=4 - LEAN_PLIES["frame"], cap=1)
        zf = 206.0 + 6.0 * plies["frame"]
        v = Variant("T12L", 12.0, plies, {"bell": (240, 328), "swivel": (252, 328),
                                          "frame": (zf, 344), "mount_top": 266.0},
                    (48.0, 30.0), 12.0, 6.0, True)
        v.dims = dict(LEAN_DIMS)
        bell = poly_of("Lower bell")
        cheek = f.join(poly_of("Nut cheek"), box(5, -110, 45, -78), fillet=4)
        assert isinstance(cheek, Polygon)
        # The inner trunnion stub's head sits captive in a hex pocket in the bell plate,
        # under the glued cheek (T12 left the head undrawn).
        n_loc = tuple(mech()["N_loc"])
        bell = Polygon(bell.exterior, [r for r in bell.interiors if Polygon(r).area < 1000])
        v.shapes = {"rib": lean_rib(), "frame": lean_frame("frame", v),
                    "tower": lean_frame("tower", v),
                    "bell": bell.difference(translate(hex_pocket(20.4), *n_loc)),
                    "bell_outer": f.holes(outer_bell(), FORK_TIE),
                    "cheek": f.holes(Polygon(cheek.exterior), (25, -159), FORK_TIE),
                    "Idle runner": runner_slots(lean_runner("tower"), "tower", v),
                    "Drive runner": runner_slots(lean_runner("frame"), "frame", v)}
        v.ply2 = {m: second_ply(m, v.shapes[m]) for m in ("frame", "tower")}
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


def lean_profiles(v):
    """T12L: every part at least Upstate's minimum, holes only where a bore must be closed."""
    p, q = v.plies, []
    d = v.dims

    def add(key, part, poly, qty, note=""):
        if qty:
            q.append(Profile(key, part, finish_corners(f.orient_polygons(poly)), qty, note))

    for key, part, src in (("runner-a", "Plain-side runner", "Idle runner"),
                           ("runner-b", "Drive-side runner", "Drive runner")):
        add(key, part + ", tab slots for the frame", v.shapes[src], 1)
    add("bridge", "Base bridge (landing and stretcher alike)", lean_bridge(), 2)
    add("receiver-pad", "Receiver pad glued on the landing bridge (keeps its height)",
        f.disc((0.0, 0.0), 110), 1)
    add("rib-b", "Tray rib, drive side (tenon mortises, X bore)", v.shapes["rib"], 1)
    k = tuple(mech()["K_loc"])
    add("rib-a", "Tray rib, plain side (no X bore)",
        Polygon(v.shapes["rib"].exterior, [r for r in v.shapes["rib"].interiors
                                           if Polygon(r).distance(Point(k)) > 1]), 1)
    front, rear, heel = lean_stations()
    rear_v = deepen(poly_of("Rear V"), v.rear_deepen)
    add("saddle-rear-a", "Rear saddle (V), tenon ply", tenoned(rear_v, rear[-1][1]), 1)
    add("saddle-rear-b", "Rear saddle (V), plain ply (lip side)", rear_v, p["rear_v"] - 1)
    add("heel-rest", "Heel rest, tenons, 28 mm webbing slots",
        tenoned(heel_rest(), heel[-1][1]), p["heel"])
    blade = poly_of("Neck blade")
    top = blade.bounds[3]
    ears = [box(z0, top - 1, z1, top + UPSTATE_MIN[0] + 0.5 - (top - blade.bounds[1]))
            for z0, z1 in ((-131, -89), (89, 131))]
    add("saddle-neck", "Neck blade, tenons, end ears up to 51 mm",
        tenoned(f.join(blade, *ears), front[-1][1]), 1)
    add("saddle-neck-b", "Neck blade second ply (plain)", poly_of("Neck blade"),
        p["blade"] - 1)
    for key, part, member in (("frame-b", "Drive-side frame", "frame"),
                              ("frame-a", "Plain-side tower", "tower")):
        add(key, part + ", tabs into the runner", frame_tabs(v.shapes[member], member), 1)
        if p[member] > 1:
            add(key + "-2", part + ", second ply", v.shapes[member], p[member] - 1)
        if not v.ply2[member].is_empty:
            add(key + "-dbl", part + ", partial doubler", v.ply2[member], 1)
    add("link", "X-K link", xk_link(*v.xk), p["xk"])
    add("bell", "Lower bell (inner plate), window closed, hex pocket for the N stub head",
        v.shapes["bell"], 1)
    add("bell-outer", "Outer bell plate, fork tie hole", v.shapes["bell_outer"], 1)
    add("cheek", "Nut cheek grown to the fork tie", v.shapes["cheek"], 1)
    add("swivel-end", "Swivel nut block, end layer (U-slot)", layer(7.0, 1), 2)
    add("swivel-hex", "Swivel nut block, hex-pocket layer (U-slot)", layer(0, 1, True), 2)
    add("thrust-end", "Thrust case, end layer", layer(7.94), 2)
    add("thrust-mid", "Thrust case, middle layer (U-slot)", layer(7.94, 1), 2)
    n_mount = p["mount"] + p["cap"]
    for i, ang in enumerate((-90.0, 0.0, 180.0, -45.0, -135.0)[:n_mount]):
        add(f"thrust-mount-{i + 1}", "Thrust mount layer (U-slot)" if i < p["mount"]
            else "Thrust cap (U-slot; the drive plate closes it)", mount_layer(False, ang), 1)
    add("thrust-bridge", "Thrust bridge (mount to cap, over the case)",
        box(0, 0, LEAN_DIMS["tab"], 326.0 - v.z["mount_top"]), 1)
    add("drive-plate", "Outer drive plate on the thrust cap (O2 bearing); guard screws "
        "self-drilling, no pilots", drive_plate(pilots=False), p["plate"])
    add("wheel-small", "Handwheel hub, 89 mm (Upstate minimum)",
        f.holes(f.disc((0, 0), d["small_wheel_r"]), (0, 0)), 1)
    add("wheel-large", "Handwheel 92 mm", poly_of("Handwheel", 1)
        if poly_of("Handwheel", 0).bounds[2] < 40 else poly_of("Handwheel", 0), 1)
    return q


def profiles(v):
    """One entry per distinct cut profile: neutral key, part, outline, pieces."""
    if v.name == "T12L":
        return lean_profiles(v)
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


def lean_hardware(v):
    """T12L's bought parts over fork-basket.csv (USD, estimates; - a saving)."""
    extra = [
        ("O2 axle: 1/2-13 x 7 in hex bolt in place of the 3 in", 1.90),
        ("O2 spacer between the bell plates: 1/2 in EMT, ~76 mm", 3.00),
        ("Fork tie in place of the nut fork bridge: 1/2-13 x 5 in hex bolt, nylon-insert "
         "nut, 1/2 in EMT spacer ~64 mm from the O2 spacer's stick", 2.40),
        ("Thrust stubs through-bolted: 1/2 x 5 in (frame-mount-case) and 1/2 x 3 in "
         "(plate-cap-case) in place of two 2-1/2 in stubs", 2.50),
        ("Guard on the drive plate: four 5/8 in nylon spacers, #8 x 1-1/4 in screws; "
         "cleat screws dropped", 3.00),
        ("1/2 in washers taking up the thinner layers on the pivot bolts", 3.00),
        ("Six 1/4 in fender washers under the seat screws (over the mortises)", 1.50),
        ("Six 1/4-20 square nuts in the crosspieces' T-slots, in place of the six "
         "barrel nuts", 1.20 - 8.88),
        ("Shoe screws dropped: the frames' tabs are glued into the runners", -1.50),
        ("Runner locators dropped: two bridge screws in parallel slots square each runner",
         -1.20),
        ("Park pins 5/16-18 x 5 in and x 4 in with wing nuts in place of 1/4-20", 0.40),
    ]
    steps = ["+ fit the outer bell plate, the O2 spacer and the fork tie",
             "+ bond the drive plate to the thrust cap; through-bolt both thrust stubs",
             "+ glue each frame's two tabs into its runner (square, clamp)",
             "+ glue the receiver pad on the landing bridge; laminate the rear saddle pair",
             "- cover cleats, keys, soles, haunches, neck ears, bosses",
             "- barrel nuts and their blind pilots: square nuts drop into cut T-slots",
             "- chisel the swivel's hex pocket (cut in the layers)"]
    return extra, steps


def hardware(v):
    """Bought parts added over fork-basket.csv (USD, estimates) and assembly steps."""
    if v.name == "T12L":
        return lean_hardware(v)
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
        rib = v.shapes.get("rib", poly_of("Tray rib"))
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
            boss = " (rib + boss)" if v.th("land") else " (rib alone)"
            add("Tray rib", name + " bearing" + boss, case, _peak(b), "bear")
            add("Tray rib", name + " shear-out" + boss, case,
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
        bell = v.shapes.get("bell", poly_of("Lower bell"))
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
        u_on = unit(np.array(n_loc))        # the O2-N arm's direction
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
            ob = v.shapes.get("bell_outer", outer_bell())
            to = v.th("outer_bell")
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
        b, sh, _ = bore(v.shapes.get("cheek", poly_of("Nut cheek")), n_loc, fN * sw_in,
                        tc, tc)
        add("Nut cheek", "N stub bore bearing", case, _peak(b), "bear")
        add("Nut cheek", "N stub bore shear-out", case, _peak(sh), "shear")
        tfb = v.th("fork_bridge") if v.name != "18" else 18.0
        vb = fN * (1 - sw_in)
        if boxed:
            perp = np.array([-u_on[1], u_on[0]])
            vb = (fN @ perp)[..., None] * perp * (1 - sw_in)
        if v.name == "T12L":
            # A 1/2 in bolt in an EMT sleeve: the bolt alone, cantilevered half the 64 mm
            # gap from each plate (the clamped sleeve is not counted); grade 2 proof 379 MPa
            # taken at 250.
            vmag = np.linalg.norm(vb, axis=-1)
            out.append(Check("Fork tie", "1/2 in bolt bending over half the 64 mm gap (MPa)",
                             case, _peak(vmag) * 32.0 / (math.pi * D_BOLT**3 / 32), 250.0))
            add("Fork tie", "bolt bearing in the outer bell plate (12 mm)", case,
                _peak(vmag) / (D_BOLT * v.t), "bear")
        else:
            mom = 58.0 / 2
            sig = mom * (np.abs(vb[..., 0]) / (tfb * 40**2 / 6) + np.abs(vb[..., 1])
                         / (40 * tfb**2 / 6))
            add("Nut fork bridge", "fixed-fixed bending, 58 mm span", case, _peak(sig), "bend")
        wall = 16.0 if v.name == "18" else (12.0 if v.name in ("T12", "T12L") else 2 * v.t)
        perim, face = math.pi * 38, math.pi / 4 * (38**2 - 14**2)
        if v.name == "T12L":            # the end layer's U-slot (14 wide) under the washer
            perim, face = perim - 14, face - 14 * (19 - 7)
        add("Swivel nut", "end wall punching (38 mm washer)", case, F / (perim * wall), "shear")
        add("Swivel nut", "nut face bearing, 38 mm washer (5 MPa face)", case,
            F / face * ALLOW[case]["bend"] / 5, "bend")
        add("Thrust case", "thrust face bearing, 1.25 in spread (5 MPa face)", case,
            F / (math.pi / 4 * (31.75**2 - 15.9**2)) * ALLOW[case]["bend"] / 5, "bend")
        add("Swivel nut", "trunnion stub bearing, 16 mm engagement", case,
            F / 2 / (D_BOLT * 16), "bear")
        tcap = v.th("cap") if v.name != "18" else 18.0
        tmount = v.th("mount") if v.name != "18" else 36.0
        if v.name == "T12L":
            # U-slotted cap and mount layers: the drive plate's closed bore carries the
            # outer stub; of the mount layers, one may open toward the load.
            add("Thrust cap", "outer stub bore bearing (drive plate's closed bore)", case,
                F / 2 / (D_BOLT * v.th("plate")), "bear")
            add("Thrust mount", "inner stub bore bearing (one U-slotted layer discounted)",
                case, F / 2 / (D_BOLT * (tmount - v.t)), "bear")
            span = 326.0 - v.z["mount_top"]
            add("Thrust bridge", f"carries the cap's half, {span:g} mm, "
                f"{LEAN_DIMS['tab']:g} mm deep", case,
                F / 2 * span / 2 / (v.t * LEAN_DIMS["tab"]**2 / 6), "bend")
            lever = sum(LEAN_DIMS["bridge_y"]) / 2 - mech()["A"][1] - 35
            add("Thrust cap", f"neck bending, the cap's half through the bridge ({lever:.0f} "
                "mm, the cap ply alone)", case,
                F / 2 * lever / (v.t * LEAN_DIMS["tab_neck"]**2 / 6), "bend")
        else:
            add("Thrust cap", "outer stub bore bearing", case, F / 2 / (D_BOLT * tcap), "bear")
            add("Thrust mount", "inner stub bore bearing", case,
                F / 2 / (D_BOLT * tmount), "bear")
            ttb = v.th("thrust_bridge") if v.name != "18" else 18.0
            add("Thrust bridge", "carries the cap's half, fixed-fixed 66 mm", case,
                F / 2 * 33 / (ttb * 32**2 / 6), "bend")
        # Frames.
        tf = v.th("frame") if v.name != "18" else 18.0
        sin_ = v.share("frame")
        frame = v.shapes.get("frame", extend_down(poly_of("Bow frame"), v.frame_drop))
        thick = v.ply2.get("frame")
        o2, lip, a_pt = (tuple(map(float, g[k])) for k in ("O2", "LIP", "A"))
        loads = [Load(lip, -st["lip_drive"]), Load(o2, -st["fO2"] * sin_),
                 Load(a_pt, st["fA"] * sin_)]
        support = box(-400, -10, 800, 57)
        sig, _ = cut_stress(frame, loads, v.t if thick is not None else tf, support,
                            thick=thick)
        add("Drive frame", "in-plane cut sweep", case, _peak(sig), "bend")
        t_lipb = v.bore_t("frame", lip) if v.ply2 else v.tower_t("frame")
        b, sh, lig = bore(frame, lip, -st["lip_drive"], t_lipb, t_lipb if v.ply2 else tf)
        label = "lip bore shear-out"
        if v.ply2 and t_lipb > v.th("frame"):
            # Each ply on its own ligament: the doubler's 16 mm park clearances sit nearer.
            _, _, lig_d = bore(v.ply2["frame"], lip, -st["lip_drive"], v.t, v.t)
            sh = np.linalg.norm(st["lip_drive"], axis=-1) / (2 * v.t * (lig + lig_d))
            label += f" (frame {lig:.1f} + doubler {lig_d:.1f} mm ligaments)"
        add("Drive frame", "lip bore bearing", case, _peak(b), "bear")
        add("Drive frame", label, case, _peak(sh), "shear")
        t_o2 = v.bore_t("frame", o2) if v.ply2 else tf
        b, sh, _ = bore(frame, o2, st["fO2"] * sin_, t_o2, t_o2)
        add("Drive frame", "O2 bore bearing", case, _peak(b), "bear")
        add("Drive frame", "O2 bore shear-out", case, _peak(sh), "shear")
        if v.splits:
            for y in v.splits:
                segs = _sections(frame, "y", y)
                a_, c_, i_, r_ = _inertia(segs)
                fy_ = cast(np.ndarray, sum(ld.force for ld in loads if ld.at[1] > y))[..., 1]
                mom_ = sum(cross(np.array(ld.at) - (c_, y), ld.force)
                           for ld in loads if ld.at[1] > y)
                t_s = tf - v.t
                sig_s = np.abs(fy_) / (a_ * t_s) + np.abs(mom_) * r_ / (i_ * t_s)
                add("Drive frame", f"ply split at y {y:g}: the other plies across", case,
                    _peak(sig_s), "bend")
        tower = v.shapes.get("tower", extend_down(poly_of("Hinge tower"), v.frame_drop))
        tt = v.th("tower") if v.name != "18" else 18.0
        tthick = v.ply2.get("tower")
        sig, _ = cut_stress(tower, [Load(lip, -st["lip_idle"])],
                            v.t if tthick is not None else tt, support, thick=tthick)
        if tthick is not None:
            tt = v.bore_t("tower", lip)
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
        if v.name == "T12L":
            d = v.dims
            prong = (d["tenon_h"] - d["slot"]) / 2
            add("Seat tenon", "tenon bearing on the rib mortise edge (12 x 8)", case,
                r_rear / 2 / (v.t * d["tenon_len"]), "bear")
            add("Seat tenon", f"prong root shear beside the T-slot ({prong:g} mm)", case,
                r_rear / 2 / (prong * v.t), "shear")
            add("Seat tenon", "prong bending, load at mid-engagement", case,
                r_rear / 2 * d["tenon_len"] / 2 / (v.t * prong**2 / 6), "bend")
        else:
            t_key = {"18": 8.0, "T12": 11.0, "T6": v.t}[v.name]
            add("Seat key", "key bearing on the rib mortise edge", case,
                r_rear / 2 / (14 * t_key), "bear")
        # Base and lateral cases.
        if case == "work":
            for nm, pnm, a_over in (("Plain-side runner", "Idle runner", 274.0),
                                    ("Drive-side runner", "Drive runner", 207.0)):
                tr = v.th("runner") if v.name != "18" else 18.0
                r_ = v.shapes.get(pnm, poly_of(pnm))
                x0 = r_.bounds[0]
                wmin = min(float(np.diff(_sections(r_, "x", x)).sum())
                           for x in np.arange(x0 + 20, x0 + a_over, 10))
                add(nm, f"spans {a_over:g} mm end to sole, half the weight", case,
                    WEIGHT / 2 * a_over / (wmin * tr**2 / 6), "bend")
            tbr = v.th("bridge") if v.name != "18" else 18.0
            wb = 64.0 if v.name == "T12L" else 200.0    # T12L: the strip alone, no pad
            add("Landing bridge", "80 N receiver at mid-span 226 mm", case,
                80 * 226 / 4 / (wb * tbr**2 / 6), "bend")
        else:
            tbr = v.th("bridge") if v.name != "18" else 18.0
            for nm in ("Landing bridge", "Stretcher bridge"):
                add(nm, "half the tower roll moment at the runner", case,
                    LATERAL * 550 / 4 / (57 * tbr**2 / 6), "bend")
            if v.name == "T12L":
                for nm, mem in (("Drive frame", "frame"), ("Plain tower", "tower")):
                    tabs = LEAN_DIMS["frame_tabs"][mem]
                    length = sum(b - a for a, b in tabs)
                    add(nm, "tabs in the runner: sway moment as edge bearing", case,
                        6 * LATERAL * 550 / (length * v.t**2), "bend")
                    lipr = st["lip_drive"] if mem == "frame" else st["lip_idle"]
                    add(nm, "tabs in the runner: lip reaction in bearing on the slot ends",
                        case, _peak(lipr) / (len(tabs) * v.t * v.th(mem)), "bear")
            else:
                th_h = v.th("haunch") if v.name != "18" else 18.0
                add("Haunches", "tower sway moment as a gusset couple", case,
                    LATERAL * 550 / 42 / 2 / (25 * th_h), "bend")
            for nm, poly, mem in (("Drive frame", frame, "frame"),
                                  ("Plain tower", tower, "tower")):
                worst = 0.0
                for y in np.arange(70, 520, 10):
                    segs = _sections(poly, "y", y)
                    if len(segs):
                        i_, c_ = v.section(mem, poly, y)
                        worst = max(worst, LATERAL * (550 - y) * c_ / i_)
                add(nm, "sway: 50 N sideways at the lip, weak axis", case, worst, "bend")
    return out


def deflections(v):
    """Deflections (mm) under the working loads and the sway load."""
    g = mech()
    st = statics("work")
    t_rib = v.th("rib") if v.name != "18" else 18.0
    rib = v.shapes.get("rib", poly_of("Tray rib"))
    p = _peak(st["P"])
    tip = 0.0
    for u in np.arange(180, 440, 5.0):
        segs = _sections(rib, "x", u)
        _, _, i, _ = _inertia(segs)
        tip += p * (440 - u) ** 2 * 5.0 / (E * i * t_rib)
    out = {"rib_rear_saddle_mm": tip}
    for nm, src in (("drive_frame", "Bow frame"), ("plain_tower", "Hinge tower")):
        mem = "frame" if nm == "drive_frame" else "tower"
        poly = v.shapes.get(mem, extend_down(poly_of(src), v.frame_drop))
        d = 0.0
        for y in np.arange(60, 545, 5.0):
            segs = _sections(poly, "y", y)
            if len(segs):
                d += LATERAL * (550 - y) ** 2 * 5.0 / (E * v.section(mem, poly, y)[0])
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
    "Fork tie": "T12L: a 1/2 in bolt in an EMT sleeve replaces the nut fork bridge",
    "Seat tenon": "T12L: tenons on the crosspieces, square nuts in cut T-slots, replace "
                  "the six keys and barrel nuts",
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
    if v.name == "T12L":
        out.update(lean_clearances(v))
    return {k: round(float(val), 1) for k, val in out.items()}


def lean_clearances(v):
    """T12L's resized drive parts against what sweeps past them in their layer (mm)."""
    g = mech()
    o2, a_pt, tilt = g["O2"], g["A"], g["tilt"]
    rod = np.degrees(np.arctan2(a_pt[1] - g["N"][:, 1], a_pt[0] - g["N"][:, 0]))
    hy = LEAN_DIMS["layer"][0] / 2
    blk = box(-24, -hy, 24, hy)                  # four 12 mm layers along the screw
    swivel = unary_union([translate(rotate(blk, a - t, origin=(0, 0)), *g["N_loc"])
                          for a, t in zip(rod, tilt, strict=True)])
    case = unary_union([translate(rotate(blk, a, origin=(0, 0)), *a_pt) for a in rod])
    y0, y1 = LEAN_DIMS["bridge_y"]
    half, dx = LEAN_DIMS["tab"] / 2, LEAN_DIMS["tab_dx"]
    bridge = box(a_pt[0] - half + dx, y0, a_pt[0] + half + dx, y1)
    mount = mount_layer(True)
    bell = unary_union([translate(rotate(v.shapes["bell"], t, origin=(0, 0)), *o2)
                        for t in tilt])
    r = LEAN_DIMS["small_wheel_r"]
    hub = unary_union([translate(rotate(box(64, -r, 82, r), a, origin=(0, 0)), *a_pt)
                       for a in rod])
    karc = unary_union([Point(k).buffer(19.0) for k in g["K"]])
    return {"swivel_to_fork_tie_sleeve": swivel.distance(Point(FORK_TIE).buffer(9.0)),
            "thrust_case_to_thrust_bridge": case.distance(bridge),
            "bell_to_thrust_mount": bell.distance(mount),
            "hub_wheel_to_thrust_mount": hub.distance(mount),
            "k_bolt_washer_to_drive_frame": karc.distance(v.shapes["frame"])}


def per_part_usd(v):
    """Per-profile price on fork_lean's law (fitted to SendCutSend's 9 mm quotes): an
    upper indication for a per-part shop, not a quote for 12 or 6.2 mm."""
    from spiderpig import fork_lean as fl
    return round(sum(fl.scs_file(p.poly, p.qty) for p in v.profiles), 2)


# Upstate CNC's 1/2 in Baltic birch, fitted to its live estimates (build/fork/thinquotes):
# per piece = bounding box sq ft x 5.634 + 0.79 per metre cut + 2.18 if pierced + 0.38 per
# further hole; ~-5 % from 5 pieces of a part; $35 a job. Within ~2 % of a live $148.90.
UPSTATE = {"sqft": 5.634, "cut_m": 0.79, "hole": 2.18, "extra_hole": 0.38, "qty5": 0.95,
           "job": 35.0, "minimum": 100.0}


def upstate_piece(poly, enlarge=False):
    """Law price of one piece as drawn (T12 enlarged its small parts to the minimum)."""
    w, h = sorted(bbox_wh(poly))
    if enlarge:
        w, h = max(w, UPSTATE_MIN[0]), max(h, UPSTATE_MIN[1])
    cut = sum(r.length for r in (poly.exterior, *poly.interiors)) / 1000
    n = len(poly.interiors)
    return (UPSTATE["sqft"] * w * h / 92903.04 + UPSTATE["cut_m"] * cut
            + (UPSTATE["hole"] if n else 0.0) + UPSTATE["extra_hole"] * max(0, n - 1))


def upstate_usd(v, law=None):
    """Upstate's law total for a variant's list (parts + job fee, before freight).
    law="tools" prices T12L on the tool-class law (`upstate_piece_tools`)."""
    lean = v.name == "T12L"
    total = 0.0
    for p in v.profiles:
        poly = rot_min(p.poly) if lean else p.poly
        each = upstate_piece_tools(poly) if law == "tools" else \
            upstate_piece(poly, enlarge=not lean)
        total += each * p.qty * (UPSTATE["qty5"] if p.qty >= 5 else 1.0)
    return round(max(total + UPSTATE["job"], UPSTATE["minimum"]), 2)


# What Upstate's estimator charges for, found with probe plates and three live sets on
# 14 Dec 2026: the outline, holes of 16 mm and up, slots and pockets of ~10 mm and up and
# r5 reliefs cost only cut length (a ~3/8 in cutter); 12-13 mm holes one charge however
# many (drilled); what only a 1/4 in cutter reaches (8 mm slots, 8.2-10 mm holes, r4
# dog-bones) a tool charge plus the area it clears; holes of 8 mm and less, narrower slots,
# r3.3 dog-bones and square inside corners of holes a 1/8 in cutter, the same way dearer.
# Fitted to 60 live parts and 22 probes (`UPSTATE_TOOLS`).
UPSTATE_TOOLS = {"cut_m": 0.90, "drill": 2.41, "mid": 1.05, "mid_cm2": 0.33, "small": 2.34,
                 "small_cm2": 0.34}   # rms 4.7 %, worst 19 % over the 82


def tool_features(poly):
    """{"drill": bool, "mid": cm2, "small": cm2}: whether the part is drilled, and the
    area (cm2, -1e-9 flags a feature of no area) each smaller cutter must clear."""
    drill, mid, small = False, [], []

    def lost(geom, r, piece):
        gone = geom.difference(geom.buffer(-r).buffer(r))
        return [g for g in shapely.get_parts(gone) if g.area > piece]

    for ring in poly.interiors:
        hole = Polygon(ring)
        if 4 * math.pi * hole.area / ring.length**2 > 0.97:
            dia = 2 * math.sqrt(hole.area / math.pi)
            if dia >= 15.5:
                continue
            if 11.5 <= dia <= 13.5:
                drill = True
            else:
                (mid if dia >= 8.15 else small).append(hole.area)
            continue
        main = lost(hole, 4.7, 1.0)
        if not main:
            continue
        (small if lost(hole, 3.6, 1.0) else mid).append(sum(g.area for g in main))
    outer = Polygon(poly.exterior)
    void = box(*outer.bounds).buffer(15).difference(outer)
    wide = lost(void, 4.7, 20.0)
    if wide:
        (small if lost(void, 3.6, 5.0) else mid).append(sum(g.area for g in wide))
    return {"drill": drill, "mid": sum(mid) / 100 if mid else 0.0,
            "small": sum(small) / 100 if small else 0.0, "uses_mid": bool(mid),
            "uses_small": bool(small)}


def upstate_piece_tools(poly):
    """Tool-class law: material + cut + drilling + each smaller cutter and its area."""
    w, h = bbox_wh(poly)
    cut = sum(r.length for r in (poly.exterior, *poly.interiors)) / 1000
    f_ = tool_features(poly)
    t = UPSTATE_TOOLS
    return (UPSTATE["sqft"] * w * h / 92903.04 + t["cut_m"] * cut + t["drill"] * f_["drill"]
            + (t["mid"] + t["mid_cm2"] * f_["mid"] if f_["uses_mid"] else 0.0)
            + (t["small"] + t["small_cm2"] * f_["small"] if f_["uses_small"] else 0.0))


def under_minimum(v):
    """Parts Upstate refuses (short side under 50.8 or long side under 88.9 mm)."""
    out = []
    for p in v.profiles:
        w, h = sorted(bbox_wh(rot_min(p.poly)))
        if w < UPSTATE_MIN[0] or h < UPSTATE_MIN[1]:
            out.append(p.key)
    return out


def min_sf(v, case="jam"):
    """Each part's least safety factor in a case, {part: sf}."""
    out: dict[str, float] = {}
    for c in checks(v):
        if c.case == case:
            out[c.part] = min(out.get(c.part, 99.0), c.sf)
    return out


def write(v, folder):
    """One DXF per distinct profile and parts.csv; T12L's outlines are drawn turned to
    their least bounding box (Upstate prices the box) and priced on Upstate's law."""
    from spiderpig import fork_travel as ft
    folder.mkdir(parents=True, exist_ok=True)
    lean = v.name == "T12L"
    rows = []
    for p in v.profiles:
        poly = rot_min(p.poly) if lean else p.poly
        path = folder / f"{p.key}.dxf"
        ft.dxf(poly, path)
        w_, h_ = bbox_wh(poly)
        cut = sum(r.length for r in (poly.exterior, *poly.interiors))
        row = [path.name, p.part, p.qty, round(w_, 1), round(h_, 1),
               round(poly.area / 100, 1), round(cut / 10, 1), len(poly.interiors)]
        if lean:
            row += [round(upstate_piece(poly), 2), round(upstate_piece_tools(poly), 2)]
        rows.append(row)
    with (folder / "parts.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["file", "part", "qty", "bbox_w_mm", "bbox_h_mm", "area_cm2",
                    "cut_length_cm", "holes"]
                   + (["upstate_law_usd_each", "upstate_tool_law_usd_each"] if lean else []))
        w.writerows(rows)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    variants = {n: variant(n) for n in ("18", "T12", "T6", "T12L")}
    results = {n: checks(v) for n, v in variants.items()}
    report = {"assumptions": ASSUMPTIONS, "allowables": ALLOW, "loads_n": F_CASE,
              "summary": summary(results),
              "deflections_mm": {n: deflections(v) for n, v in variants.items()}}
    for n in ("T12", "T6", "T12L"):
        v = variants[n]
        rows = write(v, a.out / n)
        report[n] = {"pieces": sum(p.qty for p in v.profiles), "profiles": len(v.profiles),
                     "area_m2": round(sum(r[2] * r[5] for r in rows) / 1e4, 3),
                     "cut_m": round(sum(r[2] * r[6] for r in rows) / 100, 1),
                     "bed_ok_795x395": all(fits_bed(p.poly) for p in v.profiles),
                     "scs_law_usd_upper": per_part_usd(v),
                     "clearances_mm": clearances(v),
                     "extra_hardware": v.extra,
                     "extra_usd": round(sum(e[1] for e in v.extra), 2), "steps": v.steps,
                     "upstate_law_usd": upstate_usd(v),
                     "upstate_refused": under_minimum(v) if n == "T12L" else None}
        if n == "T12L":
            sf = min_sf(v, "jam")
            nest = OUT / "T12L" / "sheets" / "nest.json"
            report[n] |= {"router_rules": ROUTER,
                          "router_faults": {p.key: router_faults(p.poly) for p in v.profiles
                                            if router_faults(p.poly)},
                          "nest": json.loads(nest.read_text()) if nest.exists() else None,
                          "upstate_live": LEAN_LIVE,
                          "upstate_tool_law_usd": upstate_usd(v, "tools"),
                          "upstate_tools": UPSTATE_TOOLS,
                          "min_jam_sf": round(min(sf.values()), 2),
                          "weakest": sorted(((round(x, 2), k) for k, x in sf.items()))[:5],
                          "iterations": LEAN_LOG, "bench": LEAN_BENCH,
                          "dims_mm": {k: val for k, val in LEAN_DIMS.items()
                                      if not isinstance(val, dict)}}
        (a.out / n / "checks.json").write_text(json.dumps(
            [c.__dict__ | {"sf": round(c.sf, 3)} for c in results[n]], indent=1))
    (a.out / "thin.json").write_text(json.dumps(report, indent=1, default=float))
    for r in report["summary"]:
        print(f"{r['part']:18s}", *(f"{n}:{r.get(n + '_jam', '-')}/{r.get(n + '_work', '-')}"
                                    for n in variants), "|", r.get("T12_jam_check", ""))
    for n in ("T12", "T6", "T12L"):
        print(n, {k: report[n][k] for k in ("pieces", "profiles", "area_m2", "cut_m",
                                            "upstate_law_usd", "extra_usd")})
    print(report["deflections_mm"])


if __name__ == "__main__":
    main()
