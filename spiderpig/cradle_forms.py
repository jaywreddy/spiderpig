"""Open-frame 6 L pourers. Concept builder for forms.html, independent of fabrication.

Lengths are mm. The lip is (0, 550, 0), +x toward the heel, +y up. One polygon
per cut profile drives the mesh, STEP solid and net wood measure. The two historic
linkages use the same solved points as the original cradles. No purchase or strength
rating is implied by a study mesh.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from shapely import (
    LineString,
    Point,
    Polygon,
    box,
    constrained_delaunay_triangles,
    orient_polygons,
    union_all,
)

from spiderpig import cradle_budget as budget
from spiderpig import cradle_forms_drip as drip
from spiderpig import cradle_forms_motion as motion
from spiderpig.cradle_budget_clearance import TAPERED

OUT = Path("build/forms")
PUBLIC = Path("viewer/public/pourer-forms.json")
WOOD = {"birch", "walnut"}
LIP = (0, 550)
# Each pair (key, label) is stable across poses, camera changes and exports.
OPEN = {"reed": "body", "fork": "neck", "loop": "body"}
LOW = {"reed", "fork", "relay"}
WHEEL = {"orbit", "loop"}
SIZES = {b.key: b for b in budget.clearance.BOTTLES}
SIZE_LABELS = {"standard": "750 mL", "magnum": "1.5 L", "jeroboam": "3 L",
               "imperial": "6 L Bordeaux", "methuselah": "6 L Champagne"}
OPTIONS = {
    "reed": ("Reed", "Open Relay · body supports",
             "Two removable V seats carry the body. The entire neck projects over the funnel.",
             ""),
    "fork": ("Fork", "Open Relay · neck support",
             "A shallow V cradles the neck. The two low runners start behind the lip.", ""),
    "loop": ("Loop", "Open rocker · body supports",
             "The spoked wheel drives a stripped-back cradle. A braked input is still needed.",
             "Drive unpriced"),
    "relay": ("Relay", "Low screw · parallel four-bar",
              "The screw turns the lower arm. The long upright keeps both arms parallel.",
              ""),
    "crescent": ("Crescent", "Direct screw · fixed hinge",
                 "Two lip pins and a single screw keep the tray on a fixed axis.",
                 ""),
    "orbit": ("Orbit", "Original four-bar · driven wheel",
              "A single long rod connects the eccentric pin to the tray. Needs a braked drive.",
              "Drive unpriced"),
    "pantograph": ("Pantograph", "Original double parallelogram",
                   "Two linked parallelograms hold a virtual pivot at the lip. No pin at the neck.",
                   "Drive unpriced"),
    "panel": ("Panel", "Earlier plywood study",
              "Full-height sides and the original box cover. Reference for the wood comparison.",
              ""),
}


def disc(p, r):
    return Point(p).buffer(r, quad_segs=10)


def join(*pieces, fillet: float = 0):
    p = union_all(pieces)
    if fillet:
        p = p.buffer(fillet).buffer(-fillet)
    return p


def capsule(a, b, r):
    return LineString([a, b]).buffer(r)


def sweep(a, b, c, d, first, last):
    """A tapered cubic ribbon made of tangent spans."""
    t = np.linspace(0, 1, 19)[:, None]
    spine = np.hstack(((1-t)**3, 3*t*(1-t)**2, 3*t**2*(1-t), t**3)) @ np.array([a, b, c, d])
    radius = first + (last-first)*t[:, 0]
    disks = [disc(p, r) for p, r in zip(spine, radius, strict=True)]
    return union_all([disks[i].union(disks[i+1]).convex_hull for i in range(len(disks)-1)])


def holes(poly, *centres, r=6.5):
    return poly.difference(union_all([disc(c, r) for c in centres]))


def polar(r, deg):
    t = math.radians(deg)
    return (r * math.cos(t), r * math.sin(t))


def poses(rows, a=None, b=None):
    """Pose the local +x axis along a solved rigid link. Unwrap across zero."""
    xy = [row["points"][a] if a else LIP for row in rows]
    if b:
        delta = np.array([r["points"][b] for r in rows]) - xy
        angles = np.degrees(np.unwrap(np.arctan2(delta[:, 1], delta[:, 0])))
    else:
        angles = [r["tilt"] if not a else 0 for r in rows]
    return [(x, y, 0, angle) for (x, y), angle in zip(xy, angles, strict=True)]


def world(v, transform):
    x, y, z, deg = transform
    c, s = polar(1, deg)
    return np.asarray(v) @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + (x, y, z)


def prism(poly, bottom, top, axis):
    """Caps and walls have separate normals so the rims stay sharp."""
    xy = np.vstack([np.array(r.coords)[:-1] for r in [poly.exterior, *poly.interiors]])
    lookup = {tuple(p): i for i, p in enumerate(xy)}
    cap = orient_polygons(constrained_delaunay_triangles(poly))
    f = np.array([[lookup[p] for p in t.exterior.coords[:-1]] for t in cap.geoms])
    n = len(xy)
    low = np.column_stack((xy, np.full(n, bottom)))
    high = np.column_stack((xy, np.full(n, top)))
    base = 0
    edges = []
    for line in [poly.exterior, *poly.interiors]:
        ids = np.arange(base, base + len(line.coords) - 1)
        edges.append(np.c_[ids, np.roll(ids, -1)])
        base += len(ids)
    a, b = np.vstack(edges).T + 2*n
    faces = np.vstack((f[:, ::-1], f+n, np.c_[a, b, b+n], np.c_[a, b+n, a+n]))
    vertices = np.vstack((low, high, low, high))
    if axis == "x":  # sketch in z,y
        return vertices[:, [2, 1, 0]], faces[:, ::-1]
    if axis == "y":  # sketch in x,z
        return vertices[:, [0, 2, 1]], faces[:, ::-1]
    return vertices, faces


@dataclass
class Panel:
    name: str
    role: str
    poly: Polygon
    lo: float
    hi: float
    axis: str
    path: list | None
    material: str

    @property
    def litres(self):
        return self.poly.area * (self.hi - self.lo) / 1e6


@dataclass
class Model:
    key: str
    rows: list
    panels: list[Panel] = field(default_factory=list)
    parts: list[dict] = field(default_factory=list)

    def mesh(self, name, role, mat, v, f, path=None):
        part = {"name": name, "material": mat, "role": role,
                "vertices": np.round(v, 3).flatten().tolist(), "faces": f.flatten().tolist()}
        if path is not None:
            part["poses"] = np.round(path, 5).tolist()
        self.parts.append(part)

    def panel(self, name, role, shape, lo, hi, mat="birch", path=None, axis="z"):
        lo, hi = sorted((lo, hi))
        shape = orient_polygons(shape.simplify(0.15))
        if shape.geom_type != "Polygon" or not shape.is_valid or shape.area <= 0:
            raise ValueError(f"{self.key}/{name}: {shape.geom_type}, area {shape.area}")
        if mat in WOOD:
            self.panels.append(Panel(name, role, shape, lo, hi, axis, path, mat))
        self.mesh(name, role, mat, *prism(shape, lo, hi, axis), path)

    def turned(self, name, role, mat, profile, centre=(0, 0, 0), axis="z", path=None, n=28):
        """Turn an axial profile around the given axis."""
        p = np.array(profile)
        t = np.arange(n)*2*math.pi/n
        v = np.stack(np.broadcast_arrays(p[:, 1, None]*np.cos(t), p[:, 1, None]*np.sin(t),
                                         p[:, 0, None]), axis=-1).reshape(-1, 3)
        a = np.arange(len(v)-n)
        b = np.where(a % n == n-1, a-n+1, a+1)
        f = np.vstack((np.c_[a, b, a+n], np.c_[b, b+n, a+n]))
        order = {"x": [2, 0, 1], "y": [1, 2, 0], "z": [0, 1, 2]}[axis]
        self.mesh(name, role, mat, v[:, order] + centre, f, path)

    def pin(self, name, p, start, end, path=None, radius=15):
        """Stock shoulder and contrasting washer, recessed screw and cap."""
        if name in ("Nut", "Thrust"):
            # Two stubs leave the screw passage open. Neither crosses the thread.
            start = end - 18
        side = 1 if end > start else -1
        lo, hi = sorted([start, end+side*5])
        for tag, mat, sec, n in [
            ("shaft", "steel", [(lo, 0), (lo, 6.35), (hi, 6.35), (hi, 0)], 18),
            ("washer", "black", [(0, 0), (0, radius+1), (2, radius+1), (2, 0)], 32),
            ("face", "bronze", [(2, 0), (2, radius), (5, radius), (6, radius-1), (6, 0)], 36),
            ("socket", "black", [(6, 0), (6, 4), (6.5, 4), (6.5, 0)], 6),
        ]:
            if tag != "shaft":
                sec = [(end + side*x, r) for x, r in sec]
                if side < 0:
                    sec.reverse()
            if tag == "face" and name in ("O", "O1", "O2", "Thrust"):
                mat = "steel"
            self.turned(name+" "+tag, "pivot", mat, sec, (*p, 0), path=path, n=n)

    def totals(self):
        by_role: dict[str, float] = defaultdict(float)
        for part in self.panels:
            by_role[part.role] += part.litres
        return dict(by_role)


def glassware(m, tray):
    r = [(8, 0), (8, 14), (0, 14), (0, 23), (3, 24), (15, 24), (20, 22), (122, 24)]
    r += [(128+103*t, 24+31.5*(1-math.cos(math.pi*t))) for t in np.linspace(0, 1, 21)]
    r += [(549, 87), (560, 86), (567, 82), (571, 74), (571, 61), (544, 27), (541, 0)]
    m.turned("Methuselah", "bottle", "green", r, axis="x", path=tray, n=64)
    m.turned("Capsule", "bottle", "foil", [(0, 23.4), (0, 25), (14, 25), (21, 23.5),
             (89, 24.5), (89, 23)], axis="x", path=tray, n=40)
    for u, radius in [(7, 25.3), (82, 24.8), (86, 24.8), (297, 87.5), (447, 87.5)]:
        m.turned("Gold line", "bottle", "bronze", [(u, radius), (u+2, radius)],
                 axis="x", path=tray, n=48)
    m.turned("Label", "bottle", "label", [(291, 87.25), (455, 87.25)],
             axis="x", path=tray, n=64)
    for u in (249, 496):
        m.turned("Padded strap", "cradle", "strap", [(u, 87.4), (u, 90), (u+21, 90),
                 (u+21, 87.4)], axis="x", path=tray, n=48)
        for s in (-1, 1):
            m.panel("Webbing", "cradle", box(u, -47, u+21, 1), s*86, s*131, "strap", tray)
    receiver(m)


def receiver(m):
    x, floor = (drip.CENTRE, drip.HEIGHT-300) if m.key in OPEN else (-75, 18)
    outline = [(0, 0), *TAPERED, (226, 36), *[(h, r-2) for h, r in TAPERED[:0:-1]], (5, 0)]
    m.turned("Receiver", "receiver", "glass", outline, (x, floor, 0), "y", n=56)
    m.turned("Catch funnel", "receiver", "glass", [(194, 14), (243, 14), (252, 24),
             (313, 100), (318, 100), (318, 98), (314, 98), (254, 22), (244, 12), (194, 12)],
             (x, floor-18, 0), "y", n=48)
    m.turned("Funnel rim", "receiver", "bronze", [(315, 100.5), (318, 100.5)],
             (x, floor-18, 0), "y", n=48)
    m.turned("Wine", "receiver", "wine", [(6, 0), (7, 24), (22, 80), (32, 94), (32, 0)],
             (x, floor, 0), "y", n=44)


def base(m):
    seat = drip.CENTRE if m.key in OPEN else -75
    if m.key == "panel":
        deck = box(-210, -220, 550, 290).buffer(-15).buffer(15)
    else:
        # Two long runners and a circular landing, with end ties and open centres.
        # Keep the soles fully on the rails, including both outboard pivots on B.
        front = 228 if m.key in LOW or m.key == "pantograph" else 195
        back = 228 if m.key == "pantograph" else 193
        deck = join(box(-209, -back-44, 548, -back+35).buffer(-32).buffer(32),
                    box(-209, front-44, 548, front+44).buffer(-36).buffer(36),
                    capsule((seat, -back), (seat, front), 24),
                    capsule((385, -back), (385, front), 23),
                    disc((seat, 0), 119), fillet=29)
    m.panel("Plinth", "base", deck, 0, 18, axis="y")
    top = 18
    if m.key in OPEN:
        # The extra landing comes from the plinth cutout. Keep the receiver
        # foot supported. The lip datum stays 550 mm above the table.
        m.panel("Landing", "base", disc((seat, 0), 77), 18, 36, axis="y")
        m.parts[-1]["pack_group"] = "plinth"
        top = 36
    r = 73 if m.key in OPEN else 112
    m.panel("Receiver seat", "base", disc((seat, 0), r).difference(disc((seat, 0), r-4)),
            top, top+1, "bronze", axis="y")


def tray_profile(key):
    lip = (0, 0)
    if key == "panel":
        return Polygon([*budget.LAYOUT.cheek_edge, (592, 40), (-35, 40)])
    # One long tapered aperture. The lower rail passes through every peg
    # centre without a scallop at each saddle setting.
    stations = [(budget.LAYOUT.rear_u[b.key], budget.clearance.rear_apex(b, budget.LAYOUT)-23)
                for b in budget.clearance.BOTTLES]
    knots = [(98, -146), (166, -89), *stations, (494, -108), (565, -56)]
    u = np.linspace(knots[0][0], knots[-1][0], 85)
    ku, kv = zip(*knots, strict=True)
    v = PchipInterpolator(ku, kv)(u)
    lower = LineString(np.column_stack((u, v))).buffer(21)
    upper = sweep((70, -21), (203, -8), (413, -29), (557, -19), 19, 15)
    cheek = join(upper, lower, capsule((569, -52), (572, 9), 19),
                 capsule((528, -77), (568, -21), 18), box(-2, -176, 109, -50).buffer(5),
                 capsule((49, -73), (44, -19), 23),
                 capsule((106, -146), (181, -54), 19), fillet=23)
    if key in ("crescent", "panel"):
        cheek = join(cheek, disc((25, -159), 37), fillet=16)
    if key == "pantograph":
        # The two output joints are on the line 8 degrees ahead of the bottle.
        x, y = polar(174, 8), polar(-110, 8)
        cheek = join(cheek, capsule(y, x, 18), capsule(y, (48, -134), 16),
                     capsule(x, (89, -122), 17), disc(y, 26), disc(x, 26), fillet=11)
    else:
        cheek = join(cheek, disc(lip, 35), capsule(lip, (36, -64), 28),
                     capsule(lip, (69, -22), 21), fillet=12)
        if key in ("relay", "orbit"):
            anchor = (140, 0) if key == "orbit" else polar(174, 8)
            cheek = join(cheek, capsule(lip, anchor, 19), disc(anchor, 29),
                         capsule(anchor, (104, -125), 17), fillet=13)
    # Remove only the little isolated pockets left by the tangent blends.
    if not isinstance(cheek, Polygon):
        raise ValueError("Disconnected tray rail")
    return Polygon(cheek.exterior, [r for r in cheek.interiors if Polygon(r).area > 1800])


def tray_parts(m):
    tray = poses(m.rows)
    glassware(m, tray)
    profile = tray_profile(m.key)
    pegs = [(budget.LAYOUT.rear_u[b.key], budget.clearance.rear_apex(b, budget.LAYOUT) - 23)
            for b in budget.clearance.BOTTLES]
    for side in (-1, 1):
        pivots: list[tuple[float, float]] = [(0, 0)]
        if m.key == "pantograph":
            pivots = [polar(-110, 8), polar(174, 8)]
        if side == 1 and m.key in ("relay", "orbit"):
            pivots.append((140, 0) if m.key == "orbit" else polar(174, 8))
        cheek = holes(holes(profile, *pegs, r=5), *pivots)
        if m.key in ("orbit", "pantograph", "relay"):
            # End window inside the torsion box. All four long walls remain intact.
            cheek = holes(cheek, (54, -116.5), r=29)
        m.panel("Tray rib", "cradle", cheek, 131*side, 149*side, path=tray)
        for p in pivots:
            radius = 35 if p == (0, 0) else 26
            m.panel("Bearing land", "cradle", holes(disc(p, radius), p), 113*side, 131*side,
                    path=tray)
        # The saddle hardware is flush with the tray. The other holes stay empty.
        u, v = pegs[-1]
        m.turned("Seat peg", "pivot", "black", [(-9, 0), (-9, 4.9), (9, 4.9), (9, 0)],
                 (u, v, side*140), path=tray, n=16)
    for v in (-175, -76):
        m.panel("Cross box skin", "cradle", box(0, v, 108, v+18), -131, 131, path=tray)
    for u in (0, 90):
        m.panel("Cross box web", "cradle", box(u, -157, u+18, -76), -131, 131, path=tray)
    for u, w, half, v, bottom in ((42, 18, 48, -30, -58), (422, 36, 131, -103, -121)):
        h = v + half/math.sqrt(3)
        seat = Polygon([(-half, bottom), (half, bottom), (half, h), (0, v), (-half, h)])
        m.panel("Lined V", "cradle", seat, u, u+w, "walnut", tray, "x")
    m.panel("Heel rest", "cradle", box(573, -58, 591, 42), -131, 131, "walnut", tray)
    m.panel("Heel pad", "cradle", box(570, -48, 573, 35), -85, 85, "strap", tray)


def setting(key, size):
    from spiderpig.cradle_fittings import fittings

    return fittings(OPEN[key], size)


def _mark(m, start, group, adjustable=True):
    for part in m.parts[start:]:
        part["pack_group"] = group
        if adjustable:
            part["fitted"] = True


def _mounts(f):
    return [(f["front_u"], f["front_peg_v"]), (f["rear_u"], f["rear_peg_v"]),
            (f["heel_u"]+9, -15)]


def mortise(u, v, clearance=0.0):
    return box(u-6, v-5, u+6, v+5).buffer(clearance+1)


def open_sides(m):
    """A continuous side skeleton, never five different trays for five bottles."""
    tray = poses(m.rows)
    holes_by_size = [_mounts(setting(m.key, size)) for size in SIZES]
    front, rear, heel = zip(*holes_by_size, strict=True)
    driven = (140, 0) if m.key == "loop" else polar(174, 8)
    lip = (0, 0)
    # The true mouth hinge is entirely outside the drip corridor. Carry the
    # X/E reaction in a bar in the tray plane. No wall under the neck.
    nose = join(disc(lip, 31), capsule(lip, driven, 16), disc(driven, 28), fillet=14)
    top = join(sweep(driven, (229, 22), (239, -15), (319, -15), 18, 15),
               capsule((305, -15), (578, -15), 17), fillet=20)
    # A smooth lower rail follows the actual locking heights. Add material at
    # the bearing lands, keeping the centre of the side open.
    start = (80, -32) if m.key == "fork" else (120, -27)
    low = sweep(start, (247, -107), (440, -128), (570, -35), 16, 16)
    low = join(low, capsule((571, -38), (580, -12), 17), fillet=16)
    ribs = [nose, top, low, capsule((582, -10), (574, -34), 19)]
    for bank in (front, rear):
        ribs.extend(capsule(a, b, 17) for a, b in pairwise(bank))
    ribs.append(capsule(rear[-1], (559, -47), 17))
    if m.key == "fork":
        ribs.extend([capsule(front[0], (119, -48), 16), capsule(lip, front[0], 16),
                     capsule((113, -48), rear[0], 17)])
    else:
        ribs += [capsule((65, 6), front[0], 17), capsule(front[-1], rear[-1], 17)]
    if m.key == "loop":
        ribs.append(sweep((174, 0), (237, -11), (308, -64), rear[-1], 13, 12))
    profile = join(*ribs, fillet=10)
    if not isinstance(profile, Polygon):
        raise ValueError(f"{m.key}: side rail is not connected")
    profile = Polygon(profile.exterior, [r for r in profile.interiors if Polygon(r).area > 1050])
    for side in (-1, 1):
        first = len(m.parts)
        pivots = [lip, driven] if side == 1 else [lip]
        fixed = holes(profile, *pivots)
        for bank in (front, rear, heel):
            slot = bank is front and m.key == "fork"
            if slot:
                # The neck has a single short vertical adjustment slot.
                cut = join(*(mortise(p[0], p[1], 0.2) for p in bank)).convex_hull
                fixed = fixed.difference(cut)
            else:
                fixed = fixed.difference(join(*(mortise(p[0], p[1], 0.2) for p in bank)))
        m.panel("Tray rib", "cradle", fixed, side*131, side*149,
                "walnut" if m.key == "loop" else "birch", tray)
        for p in pivots:
            outer = disc(p, 31 if p == lip else 26)
            # At the small-bottle station the Loop saddle would otherwise
            # intersect the crank-rod bearing land inside the tray.
            z = 149 if m.key == "loop" and p == driven else 113
            m.panel("Bearing land", "cradle", holes(outer, p), side*z, side*(z+18),
                    "walnut", tray)
        _mark(m, first, "rib-left" if side == 1 else "rib-right", False)


def bottle_mesh(m, b, tray):
    """Turn the five bottle outlines at actual size. Origin stays on the lip."""
    start = len(m.parts)
    radius = b.profile()[0][1]
    bore = radius * .62
    wall = [(10, 0), (10, bore), (0, bore), *b.profile(), (b.length, 0)]
    m.turned(b.key, "bottle", "green", wall, axis="x", path=tray, n=48)
    # Dark foil, then a removable wick. The band is on the exterior.
    for name, mat, a, z, extra in (("Foil", "foil", 1, 22, .45),
                                    ("Drip band", "strap", 22, drip.BAND, 2)):
        cap = [(a, b.radius_at(a))]
        cap.extend((u, b.radius_at(u)+extra) for u in np.linspace(a, z, 13))
        cap.append((z, b.radius_at(z)))
        m.turned(name, "bottle", mat, cap, axis="x", path=tray, n=40)
    lo = b.shoulder + (b.length-b.shoulder)*.20
    hi = b.shoulder + (b.length-b.shoulder)*.67
    label = [(u, b.radius_at(u)+0.22) for u in np.linspace(lo, hi, 11)]
    m.turned("Label", "bottle", "label", label, axis="x", path=tray, n=48)
    for u in (lo+3, hi-5):
        r = b.radius_at(u)+.42
        m.turned("Gold line", "bottle", "bronze", [(u, r), (u+2, r)], axis="x", path=tray, n=48)
    _mark(m, start, "bottle")


def fit_tray(m, size):
    """Removable parts for a single bottle. Other settings reuse the same holes."""
    b, tray, f = SIZES[size], poses(m.rows), setting(m.key, size)
    bottle_mesh(m, b, tray)
    for name, (u, v) in zip(("front", "rear", "heel"), _mounts(f), strict=True):
        start = len(m.parts)
        if name == "heel":
            h = f["heel_u"]
            m.panel("Heel rest", "cradle", box(h, -58, h+18, 42), -131, 131, "walnut", tray)
            m.panel("Heel pad", "cradle", box(h-2, -37, h, 37), -68, 68, "strap", tray)
        else:
            half = 18
            m.panel(name.title()+" V", "cradle", Polygon(f[name+"_profile"]),
                    u-half, u+half, "walnut", tray, "x")
        for side in (-1, 1):
            m.panel(name+" key", "cradle", holes(mortise(u, v), (u, v), r=3.15),
                    side*131, side*149, "walnut", tray)
            m.turned(name+" lock", "pivot", "bronze",
                     [(-9, 0), (-9, 3), (9, 3), (9, 0)],
                     (u, v, side*140), path=tray, n=20)
        _mark(m, start, name)
    start = len(m.parts)
    for u in f["straps"]:
        w = 12.5
        strap = [(j, b.radius_at(j)+3) for j in np.linspace(u-w, u+w, 5)]
        m.turned("Body strap", "cradle", "strap", strap, axis="x", path=tray, n=44)
        for s in (-1, 1):
            m.panel("Strap tail", "cradle", box(u-w, -33, u+w, -6),
                    s*(b.radius_at(u)+1), s*131, "strap", tray)
    _mark(m, start, "straps")
    return {"key": size, "label": SIZE_LABELS[size],
            **{k: round(f[k], 2) for k in ("front_u", "rear_u", "front_v", "rear_v", "heel_u")}}


def shoe(m, side, x, width, z):
    s = side
    foot = box(x, 18, x+width, 36)
    m.panel("Sole", "base", foot, s*z, s*(z+47), "birch", axis="z")
    for q in (x+25, x+width-25):
        m.turned("Floor bolt", "pivot", "black", [(35, 0), (35, 11), (36.1, 11), (36.1, 0)],
                 (q, 0, (z+21)*s), "y", n=18)
    for a in (x+42, x+width-60):
        if m.key in LOW and side == 1 and a == x+42:
            # Carry this gusset on the inside of the bow, out of the bell sweep.
            m.panel("Inner haunch", "frame", Polygon([(206, 18), (181, 18), (206, 102)]),
                    a, a+18, axis="x")
            continue
        height = 76 if m.key in LOW and s > 0 else 101
        m.panel("Haunch", "frame", Polygon([(s*z, 36), (s*(z+42), 36), (s*z, height)]),
                a, a+18, axis="x")


def hinge_frame(m, side):
    s = side
    panel = m.key == "panel"
    direct = m.key in ("panel", "crescent") and s == 1
    if panel:
        p = [(-45, 510), (155, 510), (155, 18), (445, 18), (445, 133), (285, 265),
             (285, 590), (-45, 590)] if direct else [
                 (-45, 510), (85, 510), (85, 18), (365, 18), (365, 590), (-45, 590)]
        profile = Polygon(p)
    elif direct:
        profile = join(sweep(LIP, (330, 590), (195, 290), (185, 55), 35, 40),
                       box(155, 293, 285, 467).buffer(3),
                       sweep((220, 390), (258, 187), (297, 103), (415, 52), 52, 27),
                       box(142, 18, 445, 56), fillet=30)
        eye = Polygon([(228, 67), (226, 213), (333, 67)])
        profile = profile.difference(eye.buffer(-13).buffer(13))
    else:
        profile = join(sweep(LIP, (176, 519), (168, 203), (89, 50), 35, 30),
                       sweep((135, 381), (172, 263), (201, 72), (340, 43), 32, 23),
                       box(59, 18, 368, 53), fillet=23)
    profile = profile.intersection(box(-300, 18, 600, 650))
    if direct:
        # Save the full doubled neck width at the thrust bearing.
        doubler = box(155, 110, 285, 560)
        if not panel:
            doubler = doubler.intersection(profile).buffer(-6).buffer(6)
        m.panel("Thrust reinforcement", "frame", doubler, 170, 188)
    m.panel("Hinge tower", "frame", holes(profile, LIP), s*152, s*170)
    m.panel("Lip bearing", "frame", holes(disc(LIP, 35), LIP), s*170, s*188,
            "walnut")
    m.pin("Lip", LIP, 113*s, s*188, radius=18)
    shoe(m, s, 155 if direct else 82, 286, 170)


def rod(m, a, b, lo, hi, width=12, eye=27, belly=False):
    p = m.rows[0]["points"]
    length = math.dist(p[a], p[b])
    start, end = (0, 0), (length, 0)
    sh = capsule(start, end, width)
    if belly:
        t = np.linspace(0, 1, 31)
        mid = [(u*length, 12+10*math.sin(math.pi*u)**2) for u in t]
        sh = Polygon([*mid, *((x, -y) for x, y in reversed(mid))])
    sh = join(sh, disc(start, eye), disc(end, eye), fillet=12)
    m.panel(f"{a} – {b}", "link", holes(sh, start, end), lo, hi, "walnut", poses(m.rows, a, b))


def flywheel(m, lo, hi, radius):
    points = m.rows[0]["points"]
    throw = math.dist(points["O"], points["M"])
    sh = disc((0, 0), radius).difference(disc((0, 0), radius-12))
    spokes = [capsule((0, 0), polar(radius-6, i*72), 8.5) for i in range(5)]
    sh = join(sh, *spokes, disc((0, 0), 32), disc((throw, 0), 21), fillet=10)
    m.panel("Five-spoke crank", "drive", holes(sh, (0, 0), (throw, 0)), lo, hi,
            "walnut", poses(m.rows, "O", "M"))
    m.pin("O", points["O"], 176, hi, radius=19)


def orbit(m):
    p = m.rows[0]["points"]
    hinge_frame(m, -1)
    frame = join(sweep(LIP, (-68, 416), (-46, 150), (48, 47), 35, 24),
                 sweep((-34, 350), (6, 364), (48, 319), p["O"], 24, 32),
                 sweep(p["O"], (199, 200), (203, 72), (325, 44), 31, 25),
                 box(21, 18, 350, 53), fillet=22)
    m.panel("Pendulum upright", "frame", holes(frame, LIP, p["O"]), 161, 179)
    m.panel("Lip bearing", "frame", holes(disc(LIP, 35), LIP), 179, 197, "walnut")
    m.pin("G", LIP, 113, 197, radius=18)
    shoe(m, 1, 29, 316, 179)
    flywheel(m, 198, 216, 144)
    rod(m, "M", "E", 226, 244, eye=28, belly=True)
    for a, lo in [("M", 198), ("E", 131 if m.key == "loop" else 113)]:
        m.pin(a, (0, 0), lo, 244, poses(m.rows, a))


def parallel(m, side):
    """Relay uses one parallelogram X-K-O2-L. Pantograph closes both with a virtual L."""
    s = side
    p = m.rows[0]["points"]
    full = m.key == "pantograph"
    lower, upper = p["O2"], p["O1"] if full else LIP
    x, y = lower
    rear = p["O"] if full else (x+240, y-120)
    # Keep the open bay clear of the K post throughout the working arc.
    upright = sweep(upper, (-26, 385), (-6, 203), (-58, 49), 32, 36)
    foot = box(-87, 18, 416 if full else 318, 54)
    profile = join(upright, foot, disc(lower, 36), disc(upper, 35), fillet=18)
    if full:
        profile = join(profile, sweep(upper, (253, 504), (360, 335), rear, 29, 33),
                       sweep(rear, (380, 158), (375, 74), (382, 43), 37, 27), fillet=22)
    else:
        profile = join(profile, sweep(lower, (2, 69), (55, 49), (212, 45), 34, 25),
                       sweep(rear, (252, 85), (258, 76), (285, 45), 44, 28), fillet=18)
    profile = profile.intersection(box(-300, 18, 600, 650))
    if full and side == 1:
        profile = holes(profile, rear)
    m.panel("Bow frame", "frame", holes(profile, lower, upper), s*206, s*224)
    shoe(m, s, -71, 473 if full else 380, 224)
    if full:
        copy = join(capsule((-110, 0), (174, 0), 15), disc((0, 0), 26),
                    disc((-110, 0), 22), disc((174, 0), 22), fillet=12)
        copy = holes(copy, (-110, 0), (0, 0), (174, 0))
        m.panel("J2 – O1 – J", "link", copy, s*178, s*196, "birch",
                poses(m.rows, "O1", "J"))
        rod(m, "Y", "J2", s*154, s*172)
        m.pin("Y", (0, 0), s*113, s*172, poses(m.rows, "Y"))
        m.pin("J2", (0, 0), s*154, s*196, poses(m.rows, "J2"))
        m.pin("J", (0, 0), s*154, s*196, poses(m.rows, "J"))
        m.pin("O1", upper, s*178, s*224)
    else:
        m.pin("Lip", LIP, 113, 224, radius=18)
    length = math.dist(p["X"], p["K"])
    bar = join(capsule((0, 0), (length, 0), 14), disc((0, 0), 24),
               disc((length, 0), 24), fillet=11)
    if full:
        bar = join(bar, disc((105, 0), 21), fillet=9)
        bar = holes(bar, (105, 0))
    m.panel("X – K", "link", holes(bar, (0, 0), (length, 0)), s*154, s*172,
            "walnut", poses(m.rows, "X", "K"))
    m.pin("X", (0, 0), 113*s, 172*s, poses(m.rows, "X"))
    if full:
        k = polar(174, 8)
        arm = join(capsule((0, 0), k, 15), disc((0, 0), 28), disc(k, 22), fillet=10)
        if side > 0:
            bell = polar(147, 72)
            arm = join(arm, capsule((0, 0), bell, 15), capsule(bell, k, 12),
                       disc(bell, 23), fillet=12)
            arm = holes(arm, bell)
        m.panel("Bell crank" if side > 0 else "Lower rocker", "link", holes(arm, (0, 0), k),
                s*228, s*246, path=[(x, y, 0, r["tilt"]) for r in m.rows])
    else:
        k = polar(174, 8)
        arm = join(capsule((0, 0), k, 19), capsule((0, 0), (25, -159), 27),
                   capsule((25, -159), k, 16), disc((0, 0), 35), disc(k, 26),
                   disc((25, -159), 35), fillet=18)
        m.panel("Lower bell", "link", holes(arm, k, (0, 0)), 228, 246,
                path=[(x, y, 0, r["tilt"]) for r in m.rows])
    m.pin("O2", lower, 206*s, 246*s, radius=18)
    m.pin("K", (0, 0), s*154, s*246, poses(m.rows, "K"))
    if full and s > 0:
        flywheel(m, 254, 272, 117)
        rod(m, "M", "P", 282, 300, belly=True)
        m.pin("M", (0, 0), 254, 300, poses(m.rows, "M"))
        m.pin("P", (0, 0), 228, 300, poses(m.rows, "P"))


def screw(m, origin=LIP):
    """The same 206.8 mm stroke, directly on the tray or on the low input arm."""
    x, y = origin
    ax, ay = x+240, y-120
    low = m.key in LOW
    # Match 18 mm plies at the fork and thrust mount. Keep the old
    # baseline screw plane for Panel only.
    z = 293 if low else (245 if m.key == "panel" else 239)
    gap = 29 if low else 36
    angles = [r["tilt"] for r in m.rows]
    path = [(x, y, 0, a) for a in angles]
    ends = [world((25, -159, 0), t) for t in path]
    bearing = [math.degrees(math.atan2(ay-by, ax-bx)) for bx, by, _ in ends]
    shaft = [(ax, ay, z, a) for a in bearing]
    nut = [(p[0], p[1], z, a) for p, a in zip(ends, bearing, strict=True)]
    m.turned("Acme screw", "drive", "steel", [(-410, 0), (-410, 6.35), (115, 6.35),
             (115, 0)], axis="x", path=shaft)
    for u in (-394, -96):
        m.turned("Travel stop", "drive", "black", [(u, 0), (u, 12), (u+13, 12), (u+13, 0)],
                 axis="x", path=shaft, n=6)
    fork = join(disc((25, -159), 36), box(5, -103, 45, -85)).convex_hull
    for inner, outer in ((246 if low else 149, z-gap), (z+gap, z+gap+18)):
        m.panel("Nut cheek", "drive", holes(fork, (25, -159)), inner, outer,
                "walnut", path)
    m.panel("Bridge", "drive", box(5, -103, 45, -85), z-gap, z+gap, path=path)
    # The swivel and bearing both follow the screw axis. The bore leaves a
    # clear passage even when the nut rotates relative to its fork.
    half = gap - 6
    section = holes(box(-half, -20, half, 20).buffer(3), (0, 0), r=7)
    m.panel("Swivel nut", "drive", section, -27, 27, path=nut, axis="x")
    m.pin("Nut", (25, -159), z+gap, z+gap+18, path)
    for name, p, travel, seat in [("Nut", (25, -159), path, gap), ("Thrust", (ax, ay), None, 33)]:
        m.turned(name+" inner stub", "pivot", "steel",
                 [(z-seat-18, 0), (z-seat-18, 6), (z-half-3, 6), (z-half-3, 0)],
                 (*p, 0), path=travel, n=18)
    block = join(disc((ax, ay), 35), box(ax-16, ay, ax+16, ay+49), fillet=6)
    m.panel("Thrust mount", "drive", block, 224 if low else 188, z-33)
    m.panel("Thrust case", "drive", section, -27, 27, path=shaft, axis="x")
    m.panel("Thrust cap", "drive", holes(block, (ax, ay)), z+33, z+51)
    m.panel("Thrust bridge", "drive", box(ax-16, ay+31, ax+16, ay+49), z-33, z+33)
    m.pin("Thrust", (ax, ay), z-51, z+51)
    for station, r in ((64, 36), (95, 46)):
        disk = holes(disc((0, 0), r), (0, 0))
        m.panel("Handwheel", "drive", disk, station, station+18, "walnut", shaft, "x")
    # Track full turns as well as positions. Linear interpolation of the
    # 81 grip positions alone would alias the screw's 81 revolutions.
    lengths = [math.hypot(ax-u, ay-v) for u, v, _ in ends]
    grip = []
    for t, length in zip(shaft, lengths, strict=True):
        dy, dz = polar(36, (lengths[0]-length)*360/2.54)
        grip.append((*world((0, dy, dz), t), t[3]))
    m.turned("Spinner", "drive", "black", [(113, 0), (113, 7), (118, 10),
             (177, 10), (183, 8), (183, 0)], axis="x", path=grip)
    m.parts[-1]["spin"] = {"axis": [ax, ay, z], "radius": 36,
                           "turns": [(lengths[0]-length)/2.54 for length in lengths]}
    if m.key == "panel":
        for h in (305, 512):
            m.panel("Hood return", "guard", box(-210, h, 300, h+18), 170, 325)
        m.panel("Hood face", "guard", box(-210, 305, 300, 530), 325, 343)
        m.panel("Hood end", "guard", box(-210, 323, -192, 512), 170, 325)
    else:
        # Four pieces fit the 18 x 24 inch transparent guard blank. This is a
        # partial shield, pending the pinch-point and fastening checks.
        y0, y1 = (25, 209) if low else (318, 512)
        left, right = x-190, ax+43
        face = box(left, y0, right, y1).buffer(-12).buffer(12)
        m.panel("Clear hood", "guard", face, z+73, z+75, "clear")
        # Fix the clear screen to two slim lugs on the stationary thrust cap.
        for u in (ax-27, ax+27):
            m.panel("Cover cleat", "guard", box(u-9, ay-12, u+9, ay+12), z+51, z+73)
            m.turned("Screw", "guard", "black", [(0, 0), (0, 4), (3, 4), (3, 0)],
                     (u, ay, z+74), n=16)
        for v in (y0, y1-2):
            inner = (272 if v == y0 else 260) if low else z-44
            m.panel("Clear return", "guard", box(left+2, v, right, v+2), inner, z+73, "clear")
        m.panel("Tail end", "guard", box(left, y0+2, left+2, y1-2), z-44, z+73, "clear")
        for u, v in [(left+14, y0+8), (left+14, y1-8), (right-14, y0+8), (right-14, y1-8)]:
            m.turned("Cover rivet", "guard", "black", [(0, 0), (0, 4), (3, 4), (3, 0)],
                     (u, v, z+74))


def build(key, size="methuselah"):
    if key not in OPTIONS or size not in SIZES:
        raise ValueError((key, size))
    if size != "methuselah" and key not in OPEN:
        raise ValueError("Reference forms have one fixed bottle setting")
    rows = motion.motion("rcm" if key in LOW or key == "pantograph" else "hinge")
    m = Model(key, rows)
    base(m)
    if key in OPEN:
        receiver(m)
        open_sides(m)
        fit_tray(m, size)
    else:
        tray_parts(m)
    if key in WHEEL:
        orbit(m)
    elif key in LOW or key == "pantograph":
        parallel(m, 1)
        if key == "pantograph":
            parallel(m, -1)
        else:
            hinge_frame(m, -1)
            screw(m, rows[0]["points"]["O2"])
    else:
        for side in (-1, 1):
            hinge_frame(m, side)
        screw(m)
    return m


def cost(key, sheet_cents=6292):
    """Sensitivity in US cents on the previous all-in cart basis, not a quote."""
    if key in WHEEL or key == "pantograph":
        return None  # No rotary drive or brake priced
    cart = budget.budget()
    if key == "panel":
        return cart["total_cents"]
    g = cart["groups"]
    # 2 small sheets, 1 cover blank, $8 for mounting/finish. Relay adds
    # three pivots (lower fixed pin and two moving eyes) and washer allowance.
    extra = 3*475 + 200 if key in LOW else 0
    if key in OPEN:
        # Credit the old four seat bolts and spare ten-pack (eight other
        # bolts remain). A set of six keyed closures still needs a price.
        extra -= 4*98 + 457
    taxable = sum(g.values()) - g["Tax"] - g["Travel"] - g["Wood"]
    taxable += sheet_cents + 1998 + 800 + extra
    return g["Travel"] + (taxable*107 + 50)//100


def stability(m):
    """Static tip sensitivity on the modelled plinth. Omit all nonwood parts except glass.

    Check a bare tray and one carrying a full 6 L bottle. The vertical
    projection of their mass must stay inside the support polygon. This
    screen takes no credit for a filled receiver or clamping to a table.
    """
    support = next(p.poly.convex_hull for p in m.panels if p.name == "Plinth")
    masses = []
    for p in m.panels:
        a, b = p.poly.centroid.coords[0]
        z = (p.lo+p.hi)/2
        local = {"z": (a, b, z), "y": (a, z, b), "x": (z, b, a)}[p.axis]
        masses.append((p.litres*0.70, local, p.path))
    run = []
    for load in (0.0, 11.1):
        for i, row in enumerate(m.rows):
            points = [(kg, world(v, path[i]) if path else v) for kg, v, path in masses]
            points.append((load, world((390, 0, 0), (*LIP, 0, row["tilt"]))))
            weight = sum(kg for kg, _ in points)
            cx, cz = [sum(kg*v[j] for kg, v in points)/weight for j in (0, 2)]
            pt = Point(cx, cz)
            margin = pt.distance(support.boundary) * (1 if support.contains(pt) else -1)
            run.append((margin, margin * weight * 9.81 / 530))
    return {"min_edge_mm": round(min(v[0] for v in run), 1),
            "tip_at_530mm_n": round(min(v[1] for v in run), 1)}


def nose_litres(m, reach=100):
    """Net wood in the first 100 mm of the moving cradle, including lip bosses."""
    total = 0.0
    for p in m.panels:
        if p.role != "cradle":
            continue
        if p.axis == "x":
            total += p.poly.area * max(0, min(reach, p.hi) - p.lo) / 1e6
        else:
            profile = p.poly.intersection(box(-1000, -1000, reach, 1000))
            total += profile.area * (p.hi-p.lo) / 1e6
    return total


def comparison_details(key, m, item):
    from spiderpig import cradle_fittings as fit
    from spiderpig import cradle_forms_pack as packer

    packed, report = packer.pack(key, m.parts)
    last_layer = max(1, len(report["layers"])-1)
    for module in report["modules"]:
        for idx in module["part_indices"]:
            packed[idx]["lift"] = round(module["layer"] / last_layer, 5)
    item["packed"] = packed
    dims = report["packed_mm"]
    sizes = " × ".join(str(round(dims[a])) for a in "xzy")
    item["packed_note"] = (f"{sizes} mm · {report['module_count']} groups. "
                           "Glassware removed. Allow for a case and padding.")
    details = {"nose_l": round(nose_litres(m), 3), "packing": report}
    if key in OPEN:
        item["parts"] = [p for p in m.parts if not p.get("fitted")]
        fittings, checks = [], {}
        for size, bottle in SIZES.items():
            assembly = Model(key, m.rows)
            info = fit_tray(assembly, size)
            f = setting(key, size)
            checks[size] = {**info, "straps": f["straps"], "front_lock_v": f["front_peg_v"],
                            "rear_lock_v": f["rear_peg_v"], "front_taper": f["front_taper"],
                            "rear_taper": f["rear_taper"], "first_wood_mm": f["front_u"]-18,
                            "clearance": fit.clearance(OPEN[key], size),
                            "wide_clearance": fit.clearance(OPEN[key], size, wide=True),
                            "wide_drips": drip.assess(f, bottle, wide=True),
                            "drips": drip.assess(f, bottle)}
            fittings.append({**info, "parts": assembly.parts})
        item["fittings"] = fittings
        details["settings"] = checks
        details["price_excludes_locks"] = True
        details["ribs_removed"] = packer.pack(key, m.parts, pinned_ribs=False)[1]
    elif key == "relay":
        details["drips"] = drip.assess()
    return details


def export(models):
    baseline = sum(models["panel"].totals().values())
    data = []
    metrics = {}
    for key, m in models.items():
        name, mechanism, note, price = OPTIONS[key]
        wood = sum(m.totals().values())
        item = {"key": key, "name": name, "mechanism": mechanism, "note": note,
                "budget": price, "wood_l": round(wood, 2), "saving": round(100*(1-wood/baseline)),
                "parts": m.parts}
        cents = cost(key)
        if cents is not None:
            suffix = " + fittings" if key in OPEN else " estimate"
            item["budget"] = f"${cents/100:.0f}{suffix}"
        metrics[key] = {k: v for k, v in item.items() if k != "parts"}
        totals = m.totals()
        core = wood - totals.get("guard", 0)
        ref = baseline - models["panel"].totals()["guard"]
        metrics[key].update({"wood_by_role_l": totals, "estimated_cents": cents,
                             "without_guard_saving_pct": round(100*(1-core/ref), 1),
                             "stability": stability(m)})
        metrics[key].update(comparison_details(key, m, item))
        data.append(item)
        print(f"{name:12} {wood:.2f} L   {item['saving']:2}% less   {len(m.parts)} meshes")
    (OUT / "comparison.json").write_text(json.dumps(metrics, indent=2) + "\n")
    PUBLIC.parent.mkdir(parents=True, exist_ok=True)
    PUBLIC.write_text(json.dumps({"variants": data}, separators=(",", ":"), allow_nan=False))


def solid(panel: Panel, sample: int):
    """Build the panel at the selected pose using the same profile as the viewer."""
    from build123d import Face, Solid, Wire

    def wire(loop):
        v = np.asarray(loop.coords)[:-1]
        xyz = np.c_[v, np.full(len(v), panel.lo)]
        order = {"x": [2, 1, 0], "y": [0, 2, 1], "z": [0, 1, 2]}[panel.axis]
        return Wire.make_polygon(xyz[:, order].tolist(), close=True)

    shape = panel.poly
    face = Face(wire(shape.exterior), [wire(h) for h in shape.interiors])
    direction = [0.0, 0.0, 0.0]
    direction["xyz".index(panel.axis)] = panel.hi - panel.lo
    piece = Solid.extrude(face, direction)
    if panel.path:
        from build123d import Axis

        x, y, z, angle = panel.path[sample]
        piece = piece.rotate(Axis.Z, angle).translate((x, y, z))
    if not piece.is_valid or not math.isclose(piece.volume, panel.litres * 1e6, rel_tol=1e-6):
        raise ValueError(f"Invalid solid or volume mismatch for {panel.name}")
    piece.label = panel.name
    return piece


def step_study(model: Model, tilt: int, out: Path):
    """Assembled wood only. The bores are polygonal study geometry."""
    from build123d import Color, Compound, export_step

    parts = []
    for panel in model.panels:
        piece = solid(panel, tilt+50)
        piece.color = Color("#DAB890" if panel.material == "birch" else "#72472F")
        parts.append(piece)
    out.mkdir(parents=True, exist_ok=True)
    assembly = Compound(children=parts, label=model.key)
    if not export_step(assembly, out / f"{model.key}.step"):
        raise RuntimeError(f"Could not export {model.key}")
    print(f"Checked {len(parts)} wood solids for {model.key} at {tilt} degrees", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--step", action="store_true", help="also export wood-only STEP studies")
    parser.add_argument("--tilt", type=int, choices=range(-50, 31), default=16)
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    models = {k: build(k) for k in OPTIONS}
    export(models)
    if args.step:
        for key, model in models.items():
            if key != "panel":
                step_study(model, args.tilt, OUT / "cad")


if __name__ == "__main__":
    main()
