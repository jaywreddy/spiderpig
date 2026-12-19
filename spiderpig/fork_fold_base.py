"""Fork packing arm B: a lift-off head and a toppling plain wing on one glued base.

The merged Fork (`fork_merged`) packs as two loose halves plus loose bridges and seats
(148.1 L, eleven two-person steps). This arm keeps the merged drive, linkage, journals and
ribs, and regroups the machine into three modules. Nothing is loose:

- **Base** (`base_parts`): one glued ring of two rails and two straight bridges, with two
  feet and the receiver pad. The drive rail is the merged drive runner trimmed at the front
  (`DRIVE_RAIL_X0`), with toe slots. The plain rail is new and carries the cheek of the
  wing's topple bolt (`HINGE`).
- **Head**: the drive tower, its drive and linkage, and the drive rib, all as merged. The
  frame's tabs gain toes (`TOE`) that hook under the drive rail when the head is dropped in
  and pushed 15 mm rearward. The head packs at the drive's own rest stop (`PACK_I`), so
  the rib, link and screw stay timed.
- **Plain wing**: the plain tower, trimmed at the rear (`WING_X_MAX`), carrying the plain
  rib on its lip pin and the **seat rack** on the rib. The rack is the three seats and a
  tie bar (`tie_bar`), butt-hinged as a parallelogram (`RACK`). It folds flat against the
  plain rib's inner face. The wing topples rearward in its own plane about one bolt in
  the cheek and lies along the plain rail (`topple`).

In use, two keyhole bolts and one spring catch fix the tie bar to the drive rib
(`keyhole`, `catch_point`). This closes the loop drive tower, drive rib, tie bar, seats,
plain rib, plain lip, plain tower, base. The parallelogram is at its toggle, so
tray-width loads go straight through the seats.

`states()` gives every piece's world 4x4 in each state (`use`, `folded`, `packed`).
`pack()` searches the head's lying pose over the base and toppled wing on an
exact-geometry voxel heightmap. `loads()` is the ledger of new members: empty tipping
under 50 N, the hinges, keyholes, catch, toes and seats. `hardware()`, `wood()` and
`actions()` give materials, costs, piece counts and hand actions. `python -m
spiderpig.fork_fold_base` writes build/fork/fold/base/ (checks.csv, parts.csv, states.json,
report.json) and build/fork/fold/base.md, and exits 1 on any fault.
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

import numpy as np
import shapely
from shapely import LineString, Point, Polygon, box
from shapely.ops import unary_union

from spiderpig import fork_merged as M
from spiderpig import fork_thin as th
from spiderpig.fork_merged_scene_pack import keys, voxels
from spiderpig.fork_merged_scene_parts import Prism, Solid

OUT = Path("build/fork/fold/base")       # base.md for the council sits one level up
T = 12.0
LIP = np.array([*th.LIP_XY, 0.0])
PACK_I = 0            # the drive's rest stop (tilt -50): the head packs here
LEVEL_I = 50

# ---- modules -----------------------------------------------------------------------------

MERGED_BASE = {"runner-a", "runner-b", "bridge", "bridge-foot", "receiver-pad"}
DROPPED = {"saddle-rear-b"}     # its fold would land in the tie bar's layer (one rear ply)
WING_TOWER = ("frame-a", "frame-a-dbl", "tower-inner")
WING_RIB = ("rib-a", "rib-band-a")
SEATS = {"neck": ("saddle-neck",), "rear": ("saddle-rear-a",), "heel": ("heel-rest",)}
SEAT_OF = {k: s for s, ks in SEATS.items() for k in ks}
ACCESSORY = {"collar"}          # loading accessory: travels with the funnel, as in merged
HEAD_PIN = {"pin-head-lip", "pin-head-X"}      # bolt heads on the drive rib's inner face
WING_PIN = {"pin-head-plain"}                  # the plain lip bolt's head on the plain rib


def module_of(key):
    if key in HEAD_PIN:
        return "head"
    if key in WING_PIN or key in WING_TOWER or key in WING_RIB:
        return "wing"
    if key in SEAT_OF:
        return "seat:" + SEAT_OF[key]
    if key == "fb-tie":
        return "tie"
    if key.startswith("fb-") or key == "receiver-pad":
        return "base"
    if key in ACCESSORY:
        return "accessory"
    return "head"


def rack_module(mod):
    return mod.startswith("seat:") or mod == "tie"


def wing_side(mod):
    """Modules that travel with the plain wing (it carries the rack)."""
    return mod == "wing" or rack_module(mod)


# ---- the seat rack -----------------------------------------------------------------------

# Tray frame: origin at the lip, x along the tray, z across (drive +z). Each seat hinges on
# the plain rib's inner face (z -131) at its -x face, and on the tie bar at its +x face
# 12 mm along: every seat has the same hinge vector D0, so rib, seats and tie bar are a
# parallelogram. Folding turns the seats 90 deg about tray-y, +z toward -x: they lie on the
# plain rib (z -131..-119) under the tie bar (-119..-107). In use the tie bar stands 0.5 mm
# off the drive rib: the 12 mm hinge offset carries it 0.29 mm toward the rib near the
# toggle, and the gap keeps that clear.
RACK = {"hinge_face": -131.0, "tie": (118.5, 130.5), "d0": (T, 249.5),
        "pad_h": 50.0, "strip": 30.0}
# Bolt heads with an SAE washer on the rib faces: (tray x, y, radius, rib face z, toward z).
HEADS = {"pin-head-lip": (0.0, 0.0, 17.0, 131.0, -1),
         "pin-head-X": (*th.mech()["K_loc"], 17.0, 131.0, -1),
         "pin-head-plain": (0.0, 0.0, 17.0, -131.0, 1)}
HEAD_PROJ = 14.0
# Each seat grows a keel below its cradle so the fold's notch round the plain lip head, and
# the tie pad below the drive rib's lip head, leave it whole: sketch (a0, a1, b0, b1),
# a = tray z, b = tray y.
KEEL = {"saddle-neck": [(-112.0, -40.0, -64.0, -10.0), (40.0, 118.5, -82.0, -10.0)]}


def ry_about(deg, x0, z0):
    """4x4 rotation about the tray-y axis through (x0, ., z0); +z turns toward -x."""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    r = np.eye(4)
    r[0, 0], r[0, 2], r[2, 0], r[2, 2] = c, -s, s, c
    t0, t1 = np.eye(4), np.eye(4)
    t0[:3, 3] = (-x0, 0.0, -z0)
    t1[:3, 3] = (x0, 0.0, z0)
    return t1 @ r @ t0


def tie_shift(alpha):
    """Tray-frame (dx, dz) of the tie bar at fold angle alpha (deg): R D0 - D0."""
    a = math.radians(alpha)
    dx, dz = RACK["d0"]
    c, s = math.cos(a), math.sin(a)
    return dx * c - dz * s - dx, dx * s + dz * c - dz


@cache
def merged():
    return M.variant()


def tray(i):
    return M.bodies(i)["tray"]


def _profile(key):
    return next(p.poly for p in merged().profiles if p.key == key)


@cache
def seat_x():
    """Seat hinge x (tray frame): each seat's -x face."""
    out = {}
    for key, _n, m, lo, _hi, _ax, _b in M.pieces(merged(), LEVEL_I):
        if key in SEAT_OF:
            out[SEAT_OF[key]] = round(float((np.linalg.inv(tray(LEVEL_I)) @ m)[0, 3] + lo), 3)
    return out


def head_notch(seat):
    """Sketch region (a, b) the seat gives up to clear the plain lip head over its fold."""
    x0 = seat_x()[seat]
    zf = RACK["hinge_face"]
    hx, hy, r, _face, _s = HEADS["pin-head-plain"]
    head = box(hx - r, zf, hx + r, zf + HEAD_PROJ)
    cuts = []
    for a in np.linspace(0.0, 90.0, 46):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        pts = [(c * (x - x0) + s * (z - zf), -s * (x - x0) + c * (z - zf))
               for x, z in head.exterior.coords]
        hit = Polygon(pts).intersection(box(0.0, 0.0, T, 400.0))
        if not hit.is_empty:
            _, dz0, _, dz1 = hit.bounds
            cuts.append(box(dz0 + zf - 3.0, hy - r - 3.0, dz1 + zf + 3.0, hy + r + 3.0))
    return unary_union(cuts) if cuts else Polygon()


@cache
def seat_poly(key):
    """The seat between the plain rib's face and the tie bar, keeled and notched."""
    poly = th._one(_profile(key).intersection(box(RACK["hinge_face"], -400, RACK["tie"][0],
                                                  400)))
    for a0, a1, b0, b1 in KEEL.get(key, []):
        poly = th._one(poly.union(box(a0, b0, a1, b1)).buffer(6).buffer(-6))
    notch = head_notch(SEAT_OF[key])
    if not notch.is_empty:
        poly = th._one(poly.difference(notch).buffer(th.R_TOOL).buffer(-th.R_TOOL))
    return poly


def _seat_bottom(seat):
    """Tray-y of the seat's lowest edge at its tie end."""
    end = seat_poly(SEATS[seat][0]).intersection(box(RACK["tie"][0] - 40, -400,
                                                     RACK["tie"][0], 400))
    return end.bounds[1]


RIB_WALL = 5.5        # mm of drive rib left round a keyhole


@cache
def keyhole_points():
    """Tray (x, y) of the two keyhole bolts on the rear and heel tie pads: the lowest place
    on the pad that leaves `RIB_WALL` of drive rib round the whole keyhole."""
    rib = _no_stations(_profile("rib-b"))
    out = []
    for s, dx in (("rear", -10.0), ("heel", -8.0)):
        x = seat_x()[s] + T + dx
        y = _seat_bottom(s) + KEY["shank_r"] + 6.0
        while rib.boundary.distance(keyhole(x, y)) < RIB_WALL or not rib.contains(
                keyhole(x, y)):
            y += 0.5
        out.append((x, y))
    return out


def catch_point():
    """The rack's spring catch: through the drive rib and its band into the neck pad."""
    x0 = seat_x()["neck"] + T
    return (x0 + 16.0, -28.0)


@cache
def tie_bar():
    """The tie bar in the tray frame (x, y): a pad at each seat's tie hinge joined by a
    30 mm strip along the seats' bottoms (clear of the bottle, below every cradle)."""
    pads, centres = [], []
    for s, x0 in sorted(seat_x().items(), key=lambda kv: kv[1]):
        xa = x0 + T
        y0 = _seat_bottom(s)
        top = y0 + RACK["pad_h"]
        if s == "neck":
            top = max(top, catch_point()[1] + 12.0)
        else:
            top = max(top, [y for x, y in keyhole_points()][("rear", "heel").index(s)] + 12.0)
        pads.append(box(xa - 26.0, y0, xa + 30.0, top))
        centres.append((xa + 2.0, y0 + RACK["strip"] / 2))
    strip = unary_union([LineString([a, b]).buffer(RACK["strip"] / 2, cap_style="flat")
                         for a, b in pairwise(centres)])
    poly = unary_union([*pads, strip]).buffer(8).buffer(-8)
    for x, y in keyhole_points():
        poly = poly.difference(Point(x, y).buffer(3.6))      # 1/4-20 carriage bolt shank
    cx, cy = catch_point()
    return th._one(poly.difference(Point(cx, cy).buffer(4.0)))


# Keyhole: a 1/4-20 carriage bolt fixed in the tie bar, head outboard of the drive rib.
KEY = {"shank_r": 3.6, "head_r": 8.5, "head_h": 4.5, "play": 1.0}
DRIVE_RIB_Z = (131.0, 143.0)


def keyhole(x, y):
    """The slot the bolt sweeps through the drive rib as the rack closes (alpha 40 -> 0):
    the head passes the rib's thickness through a wide part, then the shank alone runs into
    the narrow end. At the toggle the head sits `play` outboard of the rib."""
    z_in, z_out = DRIVE_RIB_Z
    head_in = z_out + KEY["play"]
    shapes = []
    for a in np.linspace(0.0, 40.0, 321):
        dx, dz = tie_shift(a)
        h0, h1 = head_in + dz, head_in + dz + KEY["head_h"]
        if h0 < z_out and h1 > z_in:
            shapes.append(Point(x + dx, y).buffer(KEY["head_r"] + 0.6))
        s0, s1 = RACK["tie"][1] + dz, head_in + dz
        if s0 < z_out and s1 > z_in:
            shapes.append(Point(x + dx, y).buffer(KEY["shank_r"] + 0.4))
    return unary_union(shapes).buffer(0.5).buffer(-0.5)


def _no_stations(poly):
    """A rib without the merged seat-station slots (the rack does not hang in them)."""
    keep = [r for r in poly.interiors if Polygon(r).area < 300.0]     # lip and X bores
    return Polygon(poly.exterior, keep)


@cache
def plain_rib_poly():
    return _no_stations(_profile("rib-a"))


@cache
def drive_rib_poly():
    poly = _no_stations(_profile("rib-b"))
    for x, y in keyhole_points():
        poly = poly.difference(keyhole(x, y))
    cx, cy = catch_point()
    return th._one(poly.difference(Point(cx, cy).buffer(3.5)))   # plunger shank 1/4-20


# ---- the plain wing ----------------------------------------------------------------------

WING_X_MAX = 80.0      # the plain tower's plies are trimmed behind this x (keeps the park hole)
# The topple bolt. Toppled, the lip lands at x 451, y 110 (x_h + 550 - y_h, y_h + x_h):
# the plain rib, which can only point back along the tower turned over (tray y down), then
# reaches the base's front edge, its folded rack overhangs the lip by 223 mm, and all of it
# stays under the head's lying thickness. The foot has no tabs (a tab under a high pivot
# cannot lift out of a slot). It stands on the rail top, reaches forward with a toe
# (`FOOT_TOE`) to bear the forward lip load, and has the corner behind the bolt cut away
# (`HEEL_CUT`) so nothing dips into the rail as it topples. Its weight sits behind the bolt,
# so a spring catch through the cheek (`WING_CATCH`) holds it upright until the rack closes.
HINGE = {"x": 5.5, "y": 104.5, "bore": 13.0, "cheek_z": (-210.0, -198.0)}
HEEL_CUT = (3.0, 70.0)            # foot plies: nothing behind x 3 below y 70
FOOT_TOE = (-66.0, -20.0, 62.0)   # frame-a: x0, x1, top (its corner clears the front bridge)
WING_CATCH = (-16.5, 74.5)        # plunger through the cheek into frame-a-dbl


@cache
def wing_poly(key):
    poly = _profile(key)
    poly = poly.intersection(box(-1000, T, WING_X_MAX, 1000))
    poly = poly.difference(box(HEEL_CUT[0], -10, 1000, HEEL_CUT[1]))
    if key == "frame-a":
        x0, x1, top = FOOT_TOE
        poly = poly.union(box(x0, T, x1, top))
    poly = poly.buffer(th.R_TOOL).buffer(-th.R_TOOL)
    if key == "frame-a-dbl":
        poly = poly.difference(Point(*WING_CATCH).buffer(4.0))
    if key in ("frame-a", "frame-a-dbl"):
        poly = poly.difference(Point(HINGE["x"], HINGE["y"]).buffer(HINGE["bore"] / 2))
    return th._one(poly)


def topple(deg=-90.0):
    """4x4 about the cheek bolt (z axis): the wing's top toward +x at -90."""
    m = np.eye(4)
    m[:3, :3] = M.rz(deg)
    t0, t1 = np.eye(4), np.eye(4)
    t0[:3, 3] = (-HINGE["x"], -HINGE["y"], 0.0)
    t1[:3, 3] = (HINGE["x"], HINGE["y"], 0.0)
    return t1 @ m @ t0


# ---- the base ----------------------------------------------------------------------------

BASE = {"bridge_x": ((-150.0, -86.0), (408.0, 472.0)), "z": (-215.0, 455.0),
        "rail": (-150.0, 492.0, -220.0, -135.0), "foot": 17.0}
DRIVE_RAIL_X0 = -150.0
# Toe on each drive-frame tab: hooks under a 6 mm channel routed from the rail's underside.
# The gap above the toe (6.5 mm) takes the rail's 6 mm floor with 0.5 mm to spare and is
# wide enough for the 1/4 in cutter.
TOE = {"slide": 15.0, "h": 5.0, "floor": 6.0}
TOE_ROOT = 3.5        # the slot runs this far behind the tab, past the toe root's fillet


def _rr(x0, y0, x1, y1, r=10.0):
    return box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, quad_segs=8)


def _tabs(poly, below=12.0):
    """x intervals of a ply's tabs below y `below`."""
    cut = poly.intersection(box(-1000, -1, 1000, below))
    geoms = [g for g in getattr(cut, "geoms", [cut]) if g.area > 1.0]
    return sorted((g.bounds[0], g.bounds[2]) for g in geoms)


def _xy(poly, m):
    return shapely.affinity.affine_transform(
        poly, [m[0, 0], m[0, 1], m[1, 0], m[1, 1], m[0, 3], m[1, 3]])


CHEEK = {"x": (-48.0, 32.0), "tenons": ((-40.0, -16.0), (0.0, 24.0))}   # from HINGE x


def cheek():
    """The cheek (x, y) at z HINGE['cheek_z']: two tenons through the rail, the bolt at the
    hinge with 18 mm of wood round it, reliefs at the tenon roots."""
    hx, hy = HINGE["x"], HINGE["y"]
    x0, x1 = (hx + d for d in CHEEK["x"])
    body = _rr(x0, T, x1, hy + 25.0, 8.0).union(box(x0, T, x1, 30.0))
    r = th.R_TOOL
    d = r / math.sqrt(2)
    for a, b in CHEEK["tenons"]:
        body = body.union(box(hx + a, 0.0, hx + b, T + 0.5))
        body = body.difference(unary_union([Point(hx + a - d, T + d).buffer(r),
                                            Point(hx + b + d, T + d).buffer(r)]))
    body = body.difference(Point(*WING_CATCH).buffer(3.5))      # 1/4-20 plunger shank
    return th._one(body.difference(Point(hx, hy).buffer(HINGE["bore"] / 2)))


@cache
def drive_rail():
    """The merged drive runner trimmed at `DRIVE_RAIL_X0`; each tab slot lengthened
    `TOE['slide']` forward (the tab drops in there and slides back over its toe)."""
    rail = _profile("runner-b").intersection(box(DRIVE_RAIL_X0, -1000, 1000, 1000))
    rail = rail.buffer(-12).buffer(12)
    zf = M.Z["frame"]
    slots = [th.dog_rect((a - TOE["slide"] + b + TOE_ROOT) / 2, sum(zf) / 2,
                         b + TOE_ROOT - a + TOE["slide"] + 0.25, zf[1] - zf[0] + 0.5)
             for a, b in M.FRAME_TABS]
    return th._one(rail.difference(unary_union(slots)))


def toe_channels():
    """Underside pockets (x, z), `TOE['h']` + 0.5 mm deep, in the drive rail."""
    zf = M.Z["frame"]
    return [box(b - 0.5, zf[0] - 0.5, b + TOE["slide"] + 1.0, zf[1] + 0.5)
            for _a, b in M.FRAME_TABS]      # the toe's front face stops on the channel end


@cache
def frame_b_poly():
    """The merged frame with a toe at the rear of each tab, `TOE['h']` tall at the bottom."""
    r = 3.3
    d = r / math.sqrt(2)
    y0 = _profile("frame-b").bounds[1]
    top = y0 + TOE["h"]
    toes = [box(b - 1.0, y0, b + TOE["slide"], top) for _a, b in M.FRAME_TABS]
    # the toe's root is filleted (r 3.3, wood added); the rail's slot ends `TOE_ROOT` behind
    # the tab so its floor clears the fillet
    fillets = [box(b, top, b + r, top + r).difference(Point(b + r, top + r).buffer(r))
               for _a, b in M.FRAME_TABS]
    del d
    return th._one(_profile("frame-b").union(unary_union(toes + fillets)))


@cache
def base_parts():
    """[(key, qty, poly, axis, lo, hi, pre-4x4)]: every base profile."""
    x0, x1, z0, z1 = BASE["rail"]
    rail = _rr(x0, z0, x1, z1, 20.0)
    hx = HINGE["x"]
    cz0, cz1 = HINGE["cheek_z"]
    for a, b in CHEEK["tenons"]:
        rail = rail.difference(th.dog_rect(hx + (a + b) / 2, (cz0 + cz1) / 2, b - a + 0.5,
                                           cz1 - cz0 + 0.5))
    bz0, bz1 = BASE["z"]
    parts: list[tuple] = [("fb-plain-rail", 1, th._one(rail), "y", 0.0, T, None),
             ("fb-drive-rail", 1, drive_rail(), "y", 0.0, T, None)]
    for n, (bx0, bx1) in enumerate(BASE["bridge_x"], 1):
        parts.append((f"fb-bridge-{n}", 1, _rr(bx0, bz0, bx1, bz1, 12.0), "y", T, 2 * T, None))
        parts.append((f"fb-foot-{n}", 1, _rr(bx0, bz1 - BASE["foot"], bx1, bz1, 6.0), "y", 0.0,
                      T, None))
    parts.append(("fb-cheek", 1, cheek(), "z", cz0, cz1, None))
    parts.append(("receiver-pad", 1, _profile("receiver-pad"), "y", 2 * T, 3 * T,
                  M.mat4(None, (M.BASE["bridge_x"][0], 0, 0))))
    return parts


def _cheek_tenons_ok():
    return [(HINGE["x"] + a, HINGE["x"] + b) for a, b in CHEEK["tenons"]]


# ---- pieces in each state ----------------------------------------------------------------

@dataclass
class Pc:
    key: str
    n: int
    poly: Polygon
    lo: float
    hi: float
    W: np.ndarray
    module: str
    ax: str = "z"
    notes: list = field(default_factory=list)


def _replace_poly(key, poly):
    if key in SEAT_OF:
        return seat_poly(key)
    if key in WING_TOWER:
        return wing_poly(key)
    if key == "rib-b":
        return drive_rib_poly()
    if key == "rib-a":
        return plain_rib_poly()
    if key == "frame-b":
        return frame_b_poly()
    return poly


def _pin_heads(i):
    B = tray(i)
    out = []
    for key, (x, y, r, face, sgn) in HEADS.items():
        lo, hi = sorted((face, face + sgn * HEAD_PROJ))
        out.append(Pc(key, 1, Point(x, y).buffer(r), lo, hi, B, module_of(key)))
    return out


@cache
def use_pieces(i=LEVEL_I):
    """Every piece assembled at tilt index i: merged pieces with the base replaced, the rack
    and tie bar added, and the bolt heads on the rib faces as solids."""
    v = merged()
    prof = {p.key: p.poly for p in v.profiles}
    out = []
    for key, n, m, lo, hi, ax, _body in M.pieces(v, i):
        if key in MERGED_BASE or key in DROPPED:
            continue
        out.append(Pc(key, n, _replace_poly(key, prof[key]), lo, hi, m, module_of(key), ax))
    B = tray(i)
    t0, t1 = RACK["tie"]
    out.append(Pc("fb-tie", 1, tie_bar(), t0, t1, B, "tie", "z"))
    for key, qty, poly, ax, lo, hi, pre in base_parts():
        m = M.mat4(M.AXES[ax])
        if pre is not None:
            m = pre @ m
        out.extend(Pc(key, k, poly, lo, hi, m, "base", ax) for k in range(1, qty + 1))
    return out + _pin_heads(i)


def fold(pieces, i, alpha):
    """The rack folded to alpha (deg) at tilt i: seats turned about their hinges on the
    plain rib, the tie bar translated; everything else as given."""
    B = tray(i)
    Bi = np.linalg.inv(B)
    dx, dz = tie_shift(alpha)
    out = []
    for p in pieces:
        if p.module.startswith("seat:"):
            x0 = seat_x()[p.module[5:]]
            W = B @ ry_about(alpha, x0, RACK["hinge_face"]) @ Bi @ p.W
            out.append(Pc(p.key, p.n, p.poly, p.lo, p.hi, W, p.module, p.ax))
        elif p.module == "tie":
            t = np.eye(4)
            t[:3, 3] = (dx, 0.0, dz)
            out.append(Pc(p.key, p.n, p.poly, p.lo, p.hi, B @ t @ Bi @ p.W, p.module, p.ax))
        else:
            out.append(p)
    return out


def wing_packed(pieces, i, rib_deg, deg=-90.0):
    """The wing toppled `deg` about its cheek bolt, the plain rib (and the rack on it) turned
    about the lip pin to tray tilt `rib_deg` relative to the tower."""
    m = topple(deg)
    tilt = float(th.mech()["tilt"][i])
    r = np.eye(4)
    r[:3, :3] = M.rz(rib_deg - tilt)
    spin = M.mat4(None, LIP) @ r @ M.mat4(None, -LIP)
    out = []
    for p in pieces:
        if not wing_side(p.module):
            out.append(p)
            continue
        W = p.W if p.key in WING_TOWER else spin @ p.W
        out.append(Pc(p.key, p.n, p.poly, p.lo, p.hi, m @ W, p.module, p.ax))
    return out


def head_lying(face_up="shield"):
    """Head frame -> lying: z vertical. 'shield' puts the outer (+z) side up."""
    r = np.eye(4)
    if face_up == "shield":
        r[:3, :3] = np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]])     # z -> y
    else:
        r[:3, :3] = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])     # -z -> y
    return r


# ---- voxels ------------------------------------------------------------------------------

def solid(p: Pc, W=None):
    return Solid(id=f"{p.key}#{p.n}", name=p.key, label=p.key, kind="wood", key=p.key,
                 group=p.module, body="", material="birch", finish="", role="",
                 prisms=[Prism(p.poly, p.lo, p.hi)], place=p.W if W is None else W)


def vox(p: Pc, pitch, erode=0.25, W=None):
    return voxels(solid(p, W), np.eye(4), pitch, erode)


def _hits(a, b):
    return int(np.intersect1d(a, b).size)


# ---- packing -----------------------------------------------------------------------------

PACK_PITCH = 5.0
GAP = 3.0             # mm between the head and whatever it lies on


def _columns(pts, pitch):
    """Dense (ix, iz) column arrays of min and max height over the plan bbox of voxels."""
    ij = pts[:, [0, 2]]
    lo = ij.min(0)
    sh = ij.max(0) - lo + 1
    ymin = np.full(sh, np.inf)
    ymax = np.full(sh, -np.inf)
    np.minimum.at(ymin, (ij[:, 0] - lo[0], ij[:, 1] - lo[1]), pts[:, 1] * pitch)
    np.maximum.at(ymax, (ij[:, 0] - lo[0], ij[:, 1] - lo[1]), pts[:, 1] * pitch + pitch)
    return lo, ymin, ymax


WING_H_MAX = 256.0     # the head's lying thickness: the wing should not stand above it


@cache
def wing_pose(pitch=PACK_PITCH):
    """The plain rib's angle in the pack: above the table, clear of the base, lowest."""
    folded = fold(use_pieces(PACK_I), PACK_I, 90.0)
    base_k = np.concatenate([keys(vox(p, pitch)) for p in folded if p.module == "base"])
    best = None
    for deg in range(0, 360, 5):
        w = [p for p in wing_packed(folded, PACK_I, float(deg)) if wing_side(p.module)]
        pts = [vox(p, pitch) for p in w]
        allp = np.vstack(pts)
        if allp[:, 1].min() < 0:
            continue
        if _hits(np.concatenate([keys(q) for q in pts]), base_k):
            continue
        over = max(0, int(allp[:, 1].max() + 1) * pitch - WING_H_MAX)
        x0_ = min(allp[:, 0].min() * pitch, BASE["rail"][0])
        x1_ = max((allp[:, 0].max() + 1) * pitch, BASE["rail"][1])
        score = (over, x1_ - x0_, int(allp[:, 1].max()))
        if best is None or score < best[0]:
            best = (score, float(deg))
    assert best is not None, "no plain rib angle keeps the wing clear"
    return best[1]


@cache
def pack(pitch=PACK_PITCH):
    """The bundle: base fixed, wing toppled, head lying (either face up, four plan turns)
    dropped onto the heightmap at every 10 mm offset; the smallest box wins. Dimensions and
    volume are re-measured on 2 mm voxels of the placed parts."""
    rib_deg = wing_pose(pitch)
    staged = wing_packed(fold(use_pieces(PACK_I), PACK_I, 90.0), PACK_I, rib_deg)
    static = [p for p in staged if p.module == "base" or wing_side(p.module)]
    head = [p for p in staged if p.module == "head"]
    s_pts = np.vstack([vox(p, pitch) for p in static])
    s_lo, _s_min, s_top = _columns(s_pts, pitch)
    best = None
    for face in ("shield", "rack"):
        lie = head_lying(face)
        h_pts = np.vstack([vox(p, pitch, W=lie @ p.W) for p in head])
        for quarter in range(4):
            c, s = (1, 0, -1, 0)[quarter], (0, 1, 0, -1)[quarter]
            p = h_pts.copy()
            p[:, 0] = c * h_pts[:, 0] + s * h_pts[:, 2]
            p[:, 2] = -s * h_pts[:, 0] + c * h_pts[:, 2]
            h_lo, h_min, h_max = _columns(p, pitch)
            y0 = p[:, 1].min() * pitch
            res = _drop(s_lo, s_top, h_min - y0, h_max - y0, s_pts, pitch)
            if res and (best is None or res[0] < best[0]):
                best = (res[0], face, quarter, h_lo, res, (c, s), y0)
    assert best is not None
    _vol, face, quarter, h_lo, (_v, off, lift, _bb), (c, s), y0 = best
    r = np.eye(4)
    r[0, 0], r[0, 2], r[2, 0], r[2, 2] = c, s, -s, c
    t = np.eye(4)
    t[0, 3] = (off[0] - h_lo[0]) * pitch
    t[2, 3] = (off[1] - h_lo[1]) * pitch
    t[1, 3] = lift - y0
    place = t @ r @ head_lying(face)
    pieces = static + [Pc(p.key, p.n, p.poly, p.lo, p.hi, place @ p.W, p.module, p.ax)
                       for p in head]
    allp = np.vstack([vox(p, 2.0) for p in pieces if p.module != "accessory"])
    dims = (allp.max(0) - allp.min(0) + 1) * 2.0
    ks = {id(p): keys(vox(p, 3.0)) for p in pieces}
    clash = []
    for a_ in pieces:
        for b_ in pieces:
            if id(a_) >= id(b_):
                continue
            ga = "head" if a_.module == "head" else ("base" if a_.module == "base" else "wing")
            gb = "head" if b_.module == "head" else ("base" if b_.module == "base" else "wing")
            if ga == gb:
                continue
            n = _hits(ks[id(a_)], ks[id(b_)])
            if n:
                clash.append((round(n * 27.0), f"{a_.key}#{a_.n}", f"{b_.key}#{b_.n}"))
    return {"pieces": pieces, "face_up": face, "quarter": quarter, "rib_deg": rib_deg,
            "head_place": place, "dims": tuple(round(float(d), 1) for d in dims),
            "litres": round(float(np.prod(dims)) / 1e6, 1), "clash": sorted(clash, reverse=True)}


def _drop(s_lo, s_top, h_min, h_max, s_pts, pitch, step=2):
    """Best offset of the head's columns over the static heightmap: least bbox volume."""
    S = np.where(np.isfinite(s_top), s_top, 0.0)
    sx, sz = S.shape
    hx, hz = h_min.shape
    occ = np.isfinite(h_min)
    sx0, sz0 = (int(v_) for v_ in s_lo)
    s_x1, s_z1 = sx0 + sx, sz0 + sz
    s_hmax = float(s_pts[:, 1].max() + 1) * pitch
    h_top = float(np.max(np.where(occ, h_max, -np.inf)))
    best = None
    for ox in range(sx0 - hx + 1, s_x1, step):
        x0_, x1_ = min(sx0, ox), max(s_x1, ox + hx)
        for oz in range(sz0 - hz + 1, s_z1, step):
            z0_, z1_ = min(sz0, oz), max(s_z1, oz + hz)
            plan = (x1_ - x0_) * (z1_ - z0_) * pitch * pitch
            if best is not None and plan * max(s_hmax, h_top) / 1e6 >= best[0]:
                continue
            a0, a1 = max(ox, sx0), min(ox + hx, s_x1)
            b0, b1 = max(oz, sz0), min(oz + hz, s_z1)
            lift = 0.0
            if a0 < a1 and b0 < b1:
                sw = S[a0 - sx0:a1 - sx0, b0 - sz0:b1 - sz0]
                hw = h_min[a0 - ox:a1 - ox, b0 - oz:b1 - oz]
                m = occ[a0 - ox:a1 - ox, b0 - oz:b1 - oz] & (sw > 0)
                if m.any():
                    lift = max(0.0, float((sw[m] - hw[m]).max()) + GAP)
            vol = plan * max(s_hmax, lift + h_top) / 1e6
            if best is None or vol < best[0]:
                best = (vol, (ox, oz), lift, (x1_ - x0_, z1_ - z0_))
    return best


# ---- sweeps ------------------------------------------------------------------------------

def rack_sweep(i=LEVEL_I, step=5.0, pitch=3.0):
    """The rack folding 0..90 deg in the assembled machine: seats and tie bar against
    every other piece (the plain rib they hinge on is checked too) and each other."""
    ps = use_pieces(i)
    fixed = [p for p in ps if not rack_module(p.module) and p.module != "accessory"]
    fk = np.concatenate([keys(vox(p, pitch)) for p in fixed])
    out = []
    for a in np.arange(0.0, 90.0 + 1e-9, step):
        moving = [p for p in fold(ps, i, float(a)) if rack_module(p.module)]
        mk = [keys(vox(p, pitch)) for p in moving]
        for p, k in zip(moving, mk, strict=True):
            n = _hits(k, fk)
            if n:
                out.append((float(a), p.key, round(n * pitch ** 3)))
        for j in range(len(mk)):
            for k in range(j + 1, len(mk)):
                n = _hits(mk[j], mk[k])
                if n:
                    out.append((float(a), f"{moving[j].key}/{moving[k].key}",
                                round(n * pitch ** 3)))
    return out


def wing_sweep(step=5.0, pitch=3.0):
    """The wing toppling 0..-90 deg, rack folded, the plain rib turning on its pin from the
    rest angle to its pack angle in step: against the base."""
    rib_end = wing_pose()
    tilt0 = float(th.mech()["tilt"][PACK_I])
    ps = fold(use_pieces(PACK_I), PACK_I, 90.0)
    bk = np.concatenate([keys(vox(p, pitch)) for p in ps if p.module == "base"])
    out = []
    for a in np.arange(0.0, -90.0 - 1e-9, -step):
        rib = tilt0 + (rib_end - tilt0) * (a / -90.0)
        for p in wing_packed(ps, PACK_I, rib, float(a)):
            if not wing_side(p.module):
                continue
            n = _hits(keys(vox(p, pitch)), bk)
            if n:
                out.append((float(a), p.key, round(n * pitch ** 3)))
    return out


CHANGED = {"fb-tie", "rib-b", "rib-a", *SEAT_OF, *WING_TOWER, "frame-b", *HEADS}


def use_clashes(i_list=(0, 50, 80), pitch=3.0):
    """New or changed pieces, and the base, against everything else, assembled."""
    out = []
    for i in i_list:
        ps = [p for p in use_pieces(i) if p.module != "accessory"]
        ks = [(p, keys(vox(p, pitch))) for p in ps]
        for j, (a, ka) in enumerate(ks):
            for b, kb in ks[j + 1:]:
                if not ({a.key, b.key} & CHANGED or "base" in (a.module, b.module)):
                    continue
                if {a.key, b.key} == {"frame-b", "fb-drive-rail"}:
                    continue          # the toes run in underside pockets (`toe_channels`)
                if {a.key, b.key} & set(HEADS) and {a.key, b.key} & {"rib-b", "rib-a",
                                                                     "rib-band", "rib-band-a",
                                                                     "frame-a", "frame-b",
                                                                     "post-inner",
                                                                     "tower-inner", "link"}:
                    continue          # a head bears on its own rib; the bolt runs through
                n = _hits(ka, kb)
                if n:
                    out.append((i, f"{a.key}#{a.n}", f"{b.key}#{b.n}", round(n * pitch ** 3)))
    return out


# ---- mass, stability ---------------------------------------------------------------------

RHO = M.RHO_PLY
# Hardware lumps this arm removes from or adds to `fork_merged.STEEL` (kg, where).
STEEL_DROP = {"seat thumb screws, nuts, washers (both sides)",
              "base elevator bolts, wing nuts, washers"}
STEEL_ADD = [("rack butt hinges, screws and nuts", 0.30, "rack"),
             ("topple bolt, keyhole bolts, catch", 0.18, "wing"),
             ("base joint carriage bolts", 0.06, "base")]


def _mass(pieces, i):
    m_tot, mom = 0.0, np.zeros(3)
    for p in pieces:
        if p.module == "accessory" or p.key in HEADS:
            continue
        kg = p.poly.area * (p.hi - p.lo) * RHO
        c = p.poly.centroid
        w = p.W[:3, :3] @ np.array([c.x, c.y, (p.lo + p.hi) / 2]) + p.W[:3, 3]
        m_tot += kg
        mom += kg * w
    for what, kg, where in M.STEEL:
        if what not in STEEL_DROP:
            m_tot += kg
            mom += kg * np.array(M._steel_at(where, i))
    for _what, kg, where in STEEL_ADD:
        at = {"rack": tray(i)[:3, :3] @ np.array([300.0, -60.0, 0.0]) + tray(i)[:3, 3],
              "wing": np.array([HINGE["x"], 200.0, -180.0]),
              "base": np.array([160.0, 12.0, 120.0])}[where]
        m_tot += kg
        mom += kg * at
    return m_tot, mom / m_tot


def floor_contacts(pieces):
    """Plan polygons (x, z) of base pieces resting on the table (horizontal, lo 0)."""
    return [p.poly for p in pieces if p.module == "base" and p.ax == "y" and p.lo == 0.0]


def tipping(i=LEVEL_I, lateral=th.LATERAL):
    """Empty machine, 50 N sideways at the lip either way: SF = W * arm / (F * h)."""
    ps = use_pieces(i)
    kg, cg = _mass(ps, i)
    hull = unary_union(floor_contacts(ps)).convex_hull
    cut = hull.intersection(LineString([(cg[0], -3000), (cg[0], 3000)]))
    z0, z1 = cut.bounds[1], cut.bounds[3]
    w = kg * 9.81
    arms = {"plain": cg[2] - z0, "drive": z1 - cg[2]}
    h = th.LIP_XY[1]
    return {"empty_N": round(w, 1), "cg": tuple(round(float(x), 1) for x in cg),
            "floor_z": (round(z0, 1), round(z1, 1)),
            "arms_mm": {k: round(float(a), 1) for k, a in arms.items()},
            "sf": {k: round(float(w * a / (lateral * h)), 3) for k, a in arms.items()}}


def module_mass():
    """kg of each module, wood plus its steel (lumps as in `_mass`)."""
    ps = use_pieces(PACK_I)
    out = {}
    for mod in ("head", "wing", "base"):
        sel = [p for p in ps if p.key not in HEADS and (
            p.module == mod or (mod == "wing" and rack_module(p.module)))]
        out[mod] = sum(p.poly.area * (p.hi - p.lo) * RHO for p in sel)
    st = {"head": sum(kg for w, kg, at in M.STEEL if w not in STEEL_DROP and at != "LIP-"),
          "wing": 0.16 + 0.30 + 0.18, "base": 0.06}
    return {k: round(out[k] + st[k], 2) for k in out}


# ---- loads -------------------------------------------------------------------------------

@dataclass
class Row:
    part: str
    check: str
    case: str
    demand: float
    capacity: float
    unit: str
    note: str = ""

    @property
    def sf(self):
        return self.capacity / self.demand if self.demand > 0 else math.inf


STEEL_ALLOW = 0.66 * 250.0          # MPa: zinc bolts and hinge steel at 0.66 of 250 MPa
# A 2 in zinc butt hinge with removable or fixed pin (planning sizes, verify on the part).
HINGE_2IN = {"pin_d": 4.0, "leaf_t": 1.5, "screw_d": 4.83, "leaf_len": 50.8}
POCKET = 1.6                        # mm the leaf sits in a routed pocket


def p_peak(case):
    st = th.statics(case)
    return float(np.linalg.norm(st["P"], axis=-1).max())


def seat_depth(key):
    """Least vertical depth (mm) of the seat between its hinge lines."""
    poly = seat_poly(key)
    d = math.inf
    for a in np.linspace(RACK["hinge_face"] + 2.0, RACK["tie"][0] - 2.0, 126):
        cut = poly.intersection(LineString([(a, -500), (a, 500)]))
        if not cut.is_empty:
            d = min(d, cut.length)
    return d


def seat_shares(case):
    """Share of P on each seat: P at `fork_thin.U_LOAD` from the lip, lever rule between the
    two seats either side (all on the last seat beyond it)."""
    u = th.U_LOAD[case]
    xs = sorted(seat_x().items(), key=lambda kv: kv[1])
    for (s0, x0), (s1, x1) in pairwise(xs):
        if x0 <= u <= x1:
            f1 = (u - x0) / (x1 - x0)
            return {s0: 1 - f1, s1: f1}
    return {xs[-1][0]: 1.0} if u > xs[-1][1] else {xs[0][0]: 1.0}


def loads():
    """Ledger rows for every member and joint this arm adds or changes; the merged drive,
    linkage, journals and ribs are unchanged and keep `fork_merged_checks`."""
    rows = []
    h = th.LIP_XY[1]
    for i in (PACK_I, LEVEL_I, 80):
        t = tipping(i)
        for side, sf in t["sf"].items():
            rows.append(Row("Machine", f"tipping toward the {side} side, empty, 50 N at the lip,"
                            f" tilt index {i} (N mm)", "lateral", th.LATERAL * h,
                            sf * th.LATERAL * h, "N mm",
                            f"W {t['empty_N']} N, arm {t['arms_mm'][side]} mm"))
    span = RACK["d0"][1]
    for case, bend in (("work", 15.0), ("jam", 30.0)):
        p = p_peak(case)
        for s, fr in seat_shares(case).items():
            if fr <= 0:
                continue
            key = SEATS[s][0]
            m = fr * p * span / 4
            rows.append(Row(f"Seat ({s})", "simply supported on its hinges, its share of P at "
                            "midspan, least depth (MPa)", case,
                            6 * m / (T * seat_depth(key) ** 2), bend, "MPa",
                            f"share {fr:.2f} of P {p:.0f} N, depth {seat_depth(key):.1f} mm"))
        f_h = p                     # the frame is indeterminate: whole P through one hinge
        hg = HINGE_2IN
        rows.append(Row("Rack hinge", "pin in double shear, all of P (N)", case, f_h,
                        2 * math.pi * hg["pin_d"] ** 2 / 4 * STEEL_ALLOW, "N"))
        rows.append(Row("Rack hinge", "leaf on its screw and its pocket wall, wood bearing "
                        "(N)", case, f_h, (hg["screw_d"] * T + hg["leaf_len"] * POCKET) * 40.0,
                        "N", "one #10-24 screw per leaf, leaf in a 1.6 mm routed pocket"))
        rows.append(Row("Rack hinge", "screw hole bearing in the steel leaf (N)", case, f_h,
                        hg["screw_d"] * hg["leaf_t"] * 2 * STEEL_ALLOW, "N"))
        rows.append(Row("Keyhole bolt", "shank bearing on the drive rib, P/2 on one bolt (MPa)",
                        case, p / 2 / (6.35 * T), 40.0, "MPa"))
        rows.append(Row("Keyhole bolt", "head on the drive rib, a quarter of P across the tray "
                        "on one bolt (N)", case, 0.25 * p,
                        math.pi * (KEY["head_r"] ** 2 - 3.6 ** 2) * 5.0, "N",
                        "5 MPa clamped face under the head"))
        neck = seat_shares(case).get("neck", 0.0) * p / 2
        lever = seat_x()["rear"] - seat_x()["neck"]
        if neck > 0:
            rows.append(Row("Tie bar", "the neck seat's end cantilevered to the rear keyhole "
                            "(MPa)", case, 6 * neck * lever / (T * RACK["strip"] ** 2), bend,
                            "MPa"))
        axial = 108.6 * math.sin(math.radians(50))
        rows.append(Row("Rack catch", "1/4-20 plunger nose in shear, the bottle along the tray "
                        "(N)", case, axial, 20.0 * 0.6 * STEEL_ALLOW, "N"))
        rows.append(Row("Rack catch", "plunger bearing in the 12 mm tie bar (MPa)", case,
                        axial / (6.35 * T), 40.0, "MPa"))
        f_lip = p / 2 + 30.0
        rows.append(Row("Topple bolt", "1/2 in bolt bearing in the 12 mm cheek, all of the "
                        "plain lip load (MPa)", case, f_lip / (12.7 * T), 40.0, "MPa"))
        ten = sum(b - a for a, b in _cheek_tenons_ok())
        rows.append(Row("Cheek", "tenons in the rail, edge bearing (MPa)", case,
                        f_lip / (ten * T), 40.0, "MPa"))
        # the plain lip's along-tray load turns the wing about its bolt: forward it bears on
        # the foot's front edge, rearward the rack's loop holds the lip
        f_x = p / 2 * math.sin(math.radians(50))
        x0_, x1_, _ = FOOT_TOE
        lever_t = HINGE["x"] - (x0_ + x1_) / 2
        rows.append(Row("Plain foot", "along-tray lip load, forward: the foot's toe bearing on "
                        "the rail's face (MPa)", case,
                        f_x * (h - HINGE["y"]) / lever_t / ((x1_ - x0_) * T), 5.0, "MPa",
                        "5 MPa clamped-face rating; the rack's loop also holds the lip"))
        n_toe = len(M.FRAME_TABS)
        rows.append(Row("Drive toe", "rail floor shear-out round each toe, P/2 shared "
                        "(MPa)", case, p / 2 / n_toe / ((2 * TOE["slide"] + T) * TOE["floor"]),
                        th.ALLOW["jam"]["shear"], "MPa"))
        rows.append(Row("Drive toe", "toe root bending on the frame ply (MPa)", case,
                        6 * (p / 2 / n_toe) * (TOE["slide"] / 2) / (T * TOE["h"] ** 2), bend,
                        "MPa",
                        f"toe as a {TOE['slide']:.0f} mm cantilever, {TOE['h']:.0f} mm deep"))
    # sway: 50 N at the lip across the tower; the foot has no tabs, so the bolt and cheek
    # carry the moment: the cheek's tenons as a couple in the rail, the bolt as a couple
    # between the cheek and the foot plies
    arm = h - HINGE["y"]
    m = th.LATERAL * arm
    rows.append(Row("Plain foot", "sway: 50 N at the lip, bolt couple between the cheek and the "
                    "24 mm foot, bearing (MPa)", "lateral", m / 24.0 / (12.7 * T), 40.0, "MPa",
                    "the bolt is a snug fit in both; plus the foot's own bearing on the rail"))
    ten = _cheek_tenons_ok()
    lever = abs((ten[1][0] + ten[1][1]) / 2 - (ten[0][0] + ten[0][1]) / 2)
    width = CHEEK["x"][1] - CHEEK["x"][0]
    rows.append(Row("Cheek", "sway: 50 N at the lip as bending of the cheek's full root across "
                    "its thickness (MPa)", "lateral",
                    6 * th.LATERAL * (h - T) / (width * T ** 2), 30.0, "MPa",
                    "glued tenons through the rail; the rack's loop to the drive side is extra"))
    del lever
    return rows


# ---- hardware, counts, actions -----------------------------------------------------------

MERGED_HW = Path("docs/agentlib/pourer/forms/merged/hardware.csv")
# Changes to the merged basket: (item, pieces, usd per piece, source, use). New prices are
# planning values from typical hardware-store listings, not quotes.
HW_DELTA = [
    ("1/4-20 x 2 in zinc spade thumb screw", -6, 0.22, "merged", "seat locks gone"),
    ("1/4-20 zinc square nut", -6, 0.07, "merged", "seat T slots gone"),
    ("1/4-20 x 1-1/2 in zinc elevator bolt", -4, 0.27, "merged", "bridges are glued"),
    ("1/4-20 zinc wing nut", -4, 0.09, "merged", "bridges are glued"),
    ("2 in zinc butt hinge", 6, 2.25, "planning", "rack: 3 on the plain rib, 3 on the tie bar"),
    ("#10-24 x 1 in zinc machine screw", 12, 0.10, "planning", "one per leaf, leaf pocketed"),
    ("#10-24 zinc nylon lock nut", 12, 0.08, "planning", "hinge screws"),
    ("1/4-20 x 1-1/2 in zinc carriage bolt", 6, 0.14, "merged", "4 base joints, 2 keyholes"),
    ("1/4-20 nylon lock nut", 6, 0.08, "merged", "same"),
    ("1/2-13 x 2-1/2 in Grade 5 hex bolt", 1, 1.10, "planning", "topple bolt"),
    ("1/2-13 zinc nylon lock nut", 1, 0.31, "merged", "topple bolt"),
    ("1/2 in SAE flat washer", 2, 0.135, "merged", "topple bolt"),
    ("1/4-20 x 2 in zinc hex bolt", 2, 0.25, "planning", "rack and wing catch plungers, "
     "springs from the assortment"),
]


def hardware():
    rows = list(csv.DictReader(MERGED_HW.open()))
    installed = [r for r in rows if r["category"] == "installed"]
    usd0 = sum(float(r["usd_extended"]) for r in installed)
    pcs0 = sum(int(r["pieces_used"]) for r in installed)
    have = {r["item"]: int(r["pieces_used"]) for r in installed}
    d_usd = sum(n * u for _i, n, u, _s, _ in HW_DELTA)
    left = dict(have)
    for item, n, *_ in HW_DELTA:
        left[item] = left.get(item, 0) + n
    total0 = sum(float(r["usd_extended"]) for r in rows)
    return {"merged_installed_usd": round(usd0, 2), "installed_usd": round(usd0 + d_usd, 2),
            "delta_usd": round(d_usd, 2), "merged_pieces": pcs0,
            "pieces": pcs0 + sum(n for _i, n, *_ in HW_DELTA),
            "merged_skus": len(installed), "skus": sum(1 for v_ in left.values() if v_ > 0),
            "new_skus": [i for i, n, *_ in HW_DELTA if n > 0 and i not in have],
            "gone_skus": [i for i, v_ in left.items() if v_ <= 0],
            "merged_basket_usd": round(total0, 2), "basket_usd": round(total0 + d_usd, 2)}


def new_profiles():
    """(key, qty, poly) of every profile this arm cuts that merged does not, or cuts
    differently."""
    out = [(k, q, p) for k, q, p, *_ in base_parts() if k != "receiver-pad"]
    out.append(("fb-tie", 1, tie_bar()))
    out += [(k, 1, _replace_poly(k, None)) for k in [*SEAT_OF, *WING_TOWER, "rib-b", "rib-a",
                                                     "frame-b"]]
    return out


def wood():
    """Wood pieces, profiles and area against the merged machine."""
    v = merged()
    m_area = M.area_m2(v)
    gone = [p for p in v.profiles if p.key in MERGED_BASE - {"receiver-pad"} | DROPPED]
    area = m_area - sum(p.poly.area * p.qty for p in gone) / 1e6
    for k, q, poly in new_profiles():
        old = next((p for p in v.profiles if p.key == k), None)
        area += (poly.area * q - (old.poly.area * old.qty if old else 0.0)) / 1e6
    added = [(k, q, poly) for k, q, poly in new_profiles()
             if not any(p.key == k for p in v.profiles)]
    shapes = {shapely.normalize(shapely.set_precision(shapely.affinity.translate(
        poly, -poly.bounds[0], -poly.bounds[1]), 0.1)).wkb for _k, _q, poly in added}
    m_pieces = sum(p.qty for p in v.profiles)
    return {"merged_pieces": m_pieces,
            "pieces": m_pieces - sum(p.qty for p in gone) + sum(q for _k, q, _p in added),
            "merged_profiles": len(v.profiles),
            "profiles": len(v.profiles) - len(gone) + len(shapes),
            "merged_area_m2": round(m_area, 3), "area_m2": round(area, 3),
            "glue_ups": 17 + 1 - 2,
            "glue_note": "the base ring is one glue-up (+1); the two post-to-runner joints are "
                         "now dry tabs (-2); the tie bar is a single ply"}


SETUP = [
    ("Head", "Slip the strap, lift the head off the bundle by its post and shield, lower its "
     "three frame tabs into the drive rail and push it 15 mm rearward until the toes stop.", 1),
    ("Plain tower", "Stand the plain wing up about its cheek bolt until its toe lands on the "
     "rail and the cheek's catch clicks; the plain rib hangs on the lip pin.", 1),
    ("Seats", "Lift the plain rib's tail to the drive rib's angle and swing the seat rack "
     "off it until the keyhole bolts run home in the drive rib and the catch clicks.", 1),
]
PACK_STEPS = [
    ("Seats", "Pull the catch knob and swing the rack flat against the plain rib.", 1),
    ("Plain tower", "Pull the cheek's catch and lay the plain wing down rearward about its "
     "bolt.", 1),
    ("Head", "Push the head 15 mm forward, lift it out, lay it on the base and strap it.", 1),
]


def actions():
    """Hand actions (one motion each, catches automatic) and what they need."""
    return {"setup": sum(n for *_x, n in SETUP), "pack": sum(n for *_x, n in PACK_STEPS),
            "people": 1, "user_tools": 0, "loose_parts": 0, "head_kg": module_mass()["head"]}


# ---- interface ---------------------------------------------------------------------------

def states(i_use=LEVEL_I):
    """{state: [Pc]}: 'use' (assembled at i_use), 'folded' (head in the base, rack folded and
    the wing laid down), 'packed' (the bundle, `pack()`'s best pose). Each Pc has the
    profile, its extrusion lo..hi and the world 4x4 of its sketch frame."""
    folded = wing_packed(fold(use_pieces(PACK_I), PACK_I, 90.0), PACK_I, wing_pose())
    return {"use": use_pieces(i_use), "folded": folded, "packed": pack()["pieces"]}


def report():
    pk = pack()
    rows = loads()
    gov = min(rows, key=lambda r: r.sf)
    return {"arm": "B: lift-off head, toppling plain wing, one glued base",
            "pack": {"dims_mm": pk["dims"], "litres": pk["litres"], "face_up": pk["face_up"],
                     "plan_quarter": pk["quarter"], "plain_rib_deg": pk["rib_deg"],
                     "clashes": pk["clash"]},
            "tipping": tipping(LEVEL_I), "mass_kg": module_mass(),
            "min_sf": round(gov.sf, 3), "governing": {**gov.__dict__, "sf": round(gov.sf, 3)},
            "hardware": hardware(), "wood": wood(), "actions": actions(),
            "rack_sweep": rack_sweep(PACK_I) + rack_sweep(LEVEL_I),
            "wing_sweep": wing_sweep(),
            "use_clashes": use_clashes(), "seat_x": seat_x(),
            "tie_shift_90": tuple(round(x, 1) for x in tie_shift(90.0)),
            "seat_depth": {k: round(seat_depth(k), 1) for k in SEAT_OF}}


def router(out=None):
    """Router faults on every new or changed profile."""
    out = {} if out is None else out
    for key, _q, poly in new_profiles():
        bad = th.router_faults(poly)
        if bad:
            out[key] = bad
    return out


def faults(rep=None):
    rep = rep or report()
    out = []
    if rep["pack"]["litres"] > 150.0:
        out.append(f"pack {rep['pack']['litres']} L over 150 L")
    if rep["pack"]["clashes"]:
        out.append(f"pack clashes {rep['pack']['clashes'][:3]}")
    if rep["actions"]["setup"] > 4 or rep["actions"]["pack"] > 4:
        out.append(f"hand actions {rep['actions']}")
    if rep["min_sf"] < 1.4:
        out.append(f"SF {rep['min_sf']} under 1.4 ({rep['governing']['part']})")
    out += [f"{name}: {rep[name][:3]}" for name in ("rack_sweep", "wing_sweep", "use_clashes")
            if rep[name]]
    for key, bad in router().items():
        out.append(f"router {key}: {bad[:2]}")
    return out


def write(folder=OUT):
    folder.mkdir(parents=True, exist_ok=True)
    rep = report()
    with (folder / "checks.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["part", "check", "case", "demand", "capacity", "unit", "sf", "note"])
        for r in loads():
            w.writerow([r.part, r.check, r.case, f"{r.demand:.3f}", f"{r.capacity:.3f}",
                        r.unit, f"{r.sf:.3f}", r.note])
    with (folder / "parts.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["key", "qty", "area_mm2", "bbox_mm", "module"])
        for key, qty, poly in new_profiles():
            x0, y0, x1, y1 = poly.bounds
            w.writerow([key, qty, round(poly.area), f"{x1 - x0:.0f} x {y1 - y0:.0f}",
                        module_of(key)])
    st = {name: [{"key": p.key, "n": p.n, "module": p.module, "lo": p.lo, "hi": p.hi,
                  "W": np.round(p.W, 4).tolist()} for p in ps]
          for name, ps in states().items()}
    (folder / "states.json").write_text(json.dumps(st))
    (folder / "profiles.json").write_text(json.dumps(
        {k: {"qty": q, "wkt": poly.wkt} for k, q, poly in new_profiles()}))
    (folder / "report.json").write_text(json.dumps(rep, indent=1, default=str))
    (folder.parent / "base.md").write_text(council_md(rep))
    return rep


MERGED_PACK = {"dims": (833.0, 640.0, 277.8), "litres": 148.1, "setup": 11, "people": 2,
               "loose": "two halves, two bridges, three seats, six thumb screws"}


def council_md(rep):
    """The council's page for this arm, every number from `report()` and `loads()`."""
    pk, tip, hw, wd, ac = (rep[k] for k in ("pack", "tipping", "hardware", "wood", "actions"))
    mass = rep["mass_kg"]
    rows = loads()
    L = []
    a = L.append
    a("# Fork packing arm B: lift-off head, toppling plain wing, one glued base\n")
    dims = " x ".join(f"{d:.0f}" for d in pk["dims_mm"])
    a(f"Packed **{pk['litres']} L** ({dims} mm, x y z). "
      f"Setup **{ac['setup']} hand actions**, packing {ac['pack']}, one person, no tools, "
      f"nothing loose. Lowest factor on the new members **{rep['min_sf']}** "
      f"({rep['governing']['part']}). Empty tipping against 50 N at the lip: "
      f"**{min(tip['sf'].values())}**. The merged drive, linkage, journals and ribs are "
      "unchanged. Their ledger (`fork_merged_checks`) still applies, at the 2 kN it was "
      "sized for. This is a study: no part has been built or tested.\n")
    a("## Architecture\n")
    a("Three modules, each one rigid assembly that stays assembled:\n")
    a(f"- **Base**, {mass['base']} kg. One glued ring: the merged drive runner (trimmed at the "
      f"front to x {DRIVE_RAIL_X0:.0f}, tab slots lengthened {TOE['slide']:.0f} mm, toe channels "
      "routed from below), a new plain rail, two straight bridges (z "
      f"{BASE['z'][0]:.0f} to {BASE['z'][1]:.0f}) on two feet, the receiver pad and the "
      "wing's cheek. Four 1/4-20 carriage bolts back the four lap joints.")
    a(f"- **Head**, {mass['head']} kg. The merged drive tower, drive, linkage and drive rib. "
      "The frame's three tabs gain 5 mm toes that hook under the drive rail when the head is "
      "dropped in and pushed 15 mm rearward. It packs at the drive's rest stop, timed.")
    a(f"- **Plain wing**, {mass['wing']} kg. The plain tower (trimmed behind x "
      f"{WING_X_MAX:.0f}, no foot tabs, a forward toe), the plain rib on its lip pin, and the "
      "**seat rack**: neck, rear and heel seats butt-hinged between the plain rib and a tie "
      "bar as a parallelogram. The rack folds flat on the plain rib. The wing topples "
      f"rearward in its own plane about one 1/2 in bolt in the cheek at "
      f"({HINGE['x']}, {HINGE['y']}).\n")
    a("In use the tie bar's two keyhole bolts and a spring catch fix it to the drive rib. That "
      "closes the loop drive tower, drive rib, tie bar, seats, plain rib, plain lip, plain "
      "tower, base. The seats stand at the parallelogram's toggle, so tray-width loads pass "
      "straight through them. The tie bar stands 0.5 mm off the drive rib, because the 12 mm "
      "offset between a seat's two hinges carries it 0.29 mm toward the rib near the "
      "toggle.\n")
    a("## States (`states()`, world 4x4 per piece)\n")
    a("| State | Transform |\n|---|---|")
    a(f"| use | the merged placements at tilt index i; the tie bar at z {RACK['tie']} |")
    a(f"| rack folded | each seat `ry_about(alpha, x_seat, {RACK['hinge_face']})` in the tray "
      f"frame; the tie bar translated by `tie_shift(alpha)` = R D0 - D0, D0 {RACK['d0']}; at 90 "
      f"deg {rep['tie_shift_90']} |")
    a(f"| wing toppled | `topple(-90)` about the cheek bolt (z axis); the plain rib and rack "
      f"turned on the lip pin to tray tilt {pk['plain_rib_deg']:.0f} deg relative to the tower |")
    a(f"| head lying | `head_lying('{pk['face_up']}')`, quarter turn {pk['plan_quarter']}, "
      "dropped on the heightmap of the base and the toppled wing (`pack()`) |\n")
    a("## Hand actions\n")
    a("| | Setup | | Pack |\n|---:|---|---|---|")
    for n, ((s1, t1, _), (s2, t2, _)) in enumerate(zip(SETUP, PACK_STEPS, strict=True), 1):
        a(f"| {n} | **{s1}.** {t1} | | **{s2}.** {t2} |")
    a("\nThe catches fall in by themselves, so each action is one motion. The head is the "
      f"heaviest lift ({mass['head']} kg).\n")
    a("## Metrics against the merged machine\n")
    a("| Measure | Merged | Arm B |\n|---|---:|---:|")
    md = MERGED_PACK["dims"]
    a(f"| Packed, L | {MERGED_PACK['litres']} | {pk['litres']} |")
    a(f"| Bundle L x W x H, mm | {' x '.join(f'{d:.0f}' for d in md)} | "
      f"{' x '.join(f'{d:.0f}' for d in sorted(pk['dims_mm'], reverse=True))} |")
    a(f"| Setup actions / people | {MERGED_PACK['setup']} / {MERGED_PACK['people']} | "
      f"{ac['setup']} / {ac['people']} |")
    a(f"| Loose items | {MERGED_PACK['loose']} | none |")
    a(f"| Wood pieces / profiles | {wd['merged_pieces']} / {wd['merged_profiles']} | "
      f"{wd['pieces']} / {wd['profiles']} |")
    a(f"| Wood area, m2 | {wd['merged_area_m2']} | {wd['area_m2']} |")
    a(f"| Glue-ups | 17 | {wd['glue_ups']} |")
    a(f"| Installed SKUs / pieces | {hw['merged_skus']} / {hw['merged_pieces']} | "
      f"{hw['skus']} / {hw['pieces']} |")
    a(f"| Basket, USD | {hw['merged_basket_usd']} | {hw['basket_usd']} |")
    a(f"| Empty tipping, 50 N, SF | 1.448 | {min(tip['sf'].values())} |\n")
    a(f"New SKUs: {', '.join(hw['new_skus'])}. Gone: {', '.join(hw['gone_skus'])}. New "
      "prices are planning values, not quotes. Glue-ups: " + wd["glue_note"] + ".\n")
    a("## Loads (`loads()`, new and changed members only)\n")
    a(f"P is the tray reaction from `fork_thin.statics`: work {p_peak('work'):.0f} N, jam "
      f"{p_peak('jam'):.0f} N. Empty weight {tip['empty_N']} N, centre of mass z "
      f"{tip['cg'][2]}, floor z {tip['floor_z']}.\n")
    a("| Member | Check | Case | SF |\n|---|---|---|---:|")
    seen = set()
    for r in sorted(rows, key=lambda r: r.sf):
        k = (r.part, r.check.split(",")[0], r.case)
        if k in seen or r.sf > 50:
            continue
        seen.add(k)
        a(f"| {r.part} | {r.check} | {r.case} | {r.sf:.2f} |")
    a("\nThe rack is statically indeterminate, so every hinge row puts all of P through one "
      "hinge. Steel is rated at 0.66 of 250 MPa. Wood uses `fork_thin` ratings: 15/30 MPa "
      "bending, 40 bearing, 5 on a clamped face, 7 shear. The along-tray load on the plain "
      "lip is P/2 sin 50.\n")
    a("## Open items and risks\n")
    st = th.lean_stations()
    a("1. **Bottle stations: the main open item.** The rack's seats are fixed at the "
      "methuselah stations (rear x 428, heel x 573). Merged hangs the rear and heel seats at "
      f"five stations each: rear x {', '.join(f'{u:.0f}' for u, _ in st[1])}, heel x "
      f"{', '.join(f'{u:.0f}' for u, _ in st[2])}, and the rear height varies by 56 mm. The "
      "rack needs a way to move those two seats. Two candidates. Lift-off hinge halves at "
      "every station on the plain rib and the tie bar: about 16 extra leaves and 32 screws, "
      "and re-hanging two seats per bottle change. Or carriage-bolt shoes in slots along "
      "both members: 4 knobs per change. Either costs actions and hardware this proposal has "
      "not counted.")
    a("2. Hardware rises from 138 to " + str(hw["pieces"]) + " pieces and the basket by $"
      f"{hw['delta_usd']:.2f}, mostly the six butt hinges and their screws. The council "
      "targets are 140 pieces and $125, and merged already misses the basket.")
    a("3. The rear seat drops its second ply (`saddle-rear-b`): folded, that ply would land "
      f"in the tie bar's layer. Least depth is {rep['seat_depth']['saddle-rear-a']} mm. The "
      f"neck seat is {rep['seat_depth']['saddle-neck']} mm deep under the neck, as in merged, "
      "and gains two keels so the fold's notch round the plain lip bolt head leaves it whole.")
    a("4. The plain tower changes most. No foot tabs, the heel behind the bolt cut away, a "
      "forward toe, one bolt in a cheek, and a spring catch to stand until the rack closes. "
      "Its forward bearing governs at "
      f"{rep['min_sf']} on the 5 MPa clamped-face rating, with the rack's loop also holding "
      "the lip. Recheck the plain tower's own ply checks, especially the merged plain-lip "
      "journal pair, with the trimmed outline.")
    a("5. Tipping is "
      f"{min(tip['sf'].values())} on mesh mass and the merged steel lumps. Weigh the built "
      "machine. Widening the bridges toward the drive side adds margin and bundle width.")
    a("6. The ribs lose their seat-station slots. The drive rib gains two keyholes, a catch "
      "hole and hinge-leaf pockets (1.6 mm, not modelled in the 3D check). Its arm checks in "
      "`fork_merged_checks` are untouched: the keyholes sit in the tail, past X.")
    a("7. Geometry checks are voxel sweeps at 3 mm with 0.25 mm erosion: the rack's fold "
      "(every 5 deg), the wing's topple, the assembled machine at three tilts and the pack. "
      "The bolt heads on both ribs are solids. Hinge knuckles, nuts and the toe channels "
      "(underside pockets) are not.")
    a("8. The collar and funnel travel loose, as in merged. They are loading accessories, "
      "not structure.\n")
    a("## Interface for integration\n")
    a("- `states(i)`: {'use', 'folded', 'packed'} to [Pc(key, n, poly, lo, hi, W, module)], "
      "with W the world 4x4 of the sketch frame. Use the same AXES convention as "
      "`fork_merged.pieces`.")
    a("- `module_of(key)`: head, wing, base, seat:<name>, tie or accessory. `use_pieces(i)` "
      "and `fold(pieces, i, alpha)` give the rack's motion, `topple(deg)` and "
      "`wing_packed(...)` the wing's, `head_lying(face)` and `pack()['head_place']` the "
      "head's.")
    a("- `new_profiles()`: every new or changed outline, for the nest and DXF owners. "
      "build/fork/fold/base/profiles.json has the WKT, parts.csv the list.")
    a("- `loads()`, `tipping(i)`, `hardware()`, `wood()`, `actions()`, `faults()`.")
    a("- The drive is `fork_merged`'s. When the limiter team resizes it at 1.0 kN, `p_peak` "
      "and the merged ledger follow `fork_thin.statics`.\n")
    a("## Reproduce\n")
    a("```sh\nuv run python -m spiderpig.fork_fold_base       # writes build/fork/fold/base/, "
      "this page\n~/tools/offload.sh -- uv run pytest tests/test_fork_fold_base.py\n```")
    return "\n".join(L) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    rep = write(a.out)
    print(json.dumps({k: rep[k] for k in ("pack", "tipping", "mass_kg", "min_sf", "governing",
                                          "actions", "hardware", "wood", "seat_depth")},
                     indent=1, default=str))
    bad = faults(rep)
    for b in bad:
        print("FAULT", b)
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
