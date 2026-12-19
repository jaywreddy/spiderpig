"""Fork One tool: T12L with every drive feature routed from flat 12 mm sheet.

Keep T12L's planar linkage and five mounting stations. Changes include the following.

- **Linkage.** Three 12 mm plies carry X to K. Matching bands reinforce the arms
  from the lip to X and O2 to K. Move the drive post 12 mm toward the tray and put
  its partial doubler on the inside.
- **Drive blocks.** The swivel nut and the thrust case are each two identical plates that
  lie *along* the screw and mate on the plane holding the screw axis and the trunnion axis
  (z). Each plate carries 7 mm deep face pockets: a 13.2 mm rod channel the whole length and
  a 13.1 mm channel for each 1/2 in trunnion pin, so the pair makes square channels with
  no drilled edge hole. The swivel's two 1/2-13 nuts sit in a window cut through both
  plates, flats toward the pins. Two 1/4-20 bolts clamp each pair; no glue.
  Turned this way the screw force puts the pins on the channels' side walls, ply edges in
  bearing (`ALLOW` "bear"). With the plates across the screw (T12L's stacking) it would
  press them into a pocket floor, a ply face rated at 5 MPa: SF about 1.0 at the jam
  (`face_stack_sf`), which is why the plates turn.
- **Trunnion pins.** Headless 1/2 in steel dowel pins (`PINS`), captive without fasteners:
  each between a solid face or a blind pocket on the lever side and a wood wall or the nut
  flat inside the block, about 1 mm end play.
- **Thrust mounts.** Four mount plates and the cap are one closed-bore profile; the
  frame and the drive plate are left solid at A as the pins' outer stops; the thrust
  bridge runs from the mount top (z 254) to the cap (z 326).
- **Seats.** 7 mm T-slots and dog-boned pockets that hold a 7/16 in square nut (T12L's
  11 mm slot let it pull through), 1/4-20 x 2 in thumb screws.
- **Base.** 1/4-20 elevator bolts, square necks held between two flats, washers
  and wing nuts above (no tee nuts).
- **Plain tower.** 22 mm further out (tab slots z -186..-174) for the thumb screws and
  fingers, with a 27 mm window to pass a screw at the neck station, post grown to suit.
- **Lower bell.** Solid at N (the inner pin's outer stop). A bonded bridge ties the fork.

`python -m spiderpig.fork_onetool` writes build/fork/onetool/parts/: one DXF per profile
(layer `CUT` through cuts, `POCKET_<depth>MM_<face>` pockets), parts.csv, checks.json and
onetool.json.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, cast

import numpy as np
from shapely import Point, Polygon, box
from shapely.affinity import rotate, translate
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_onetool_layout as layout
from spiderpig import fork_thin as th

OUT = Path("build/fork/onetool/parts")

# Planes (mm) across the frame, drive side; the screw plane is z 293.
Z: dict[str, tuple[float, float]] = {
    "frame": (194.0, 206.0), "mount": (206.0, 254.0), "bell": (234.0, 246.0),
    "cheek": (246.0, 258.0), "outer_bell": (322.0, 334.0), "cap": (326.0, 338.0),
    "plate": (338.0, 350.0), "tower": (-186.0, -174.0)}
SCREW = th.SCREW_Z
POCKET = 7.0                 # every face pocket: 12 mm sheet leaves a 5 mm floor
CHANNEL = {"rod": 13.2, "pin": 13.1}      # pocket widths (two halves make the square)
NUT = {"af": 19.05, "t": 11.13, "n": 2}   # 1/2-13 finished hex nut, max across flats
WINDOW = (NUT["n"] * NUT["t"] + 0.6, NUT["af"] + 0.65)   # (s, z), dog-boned
R_BONE = 3.3                 # dog-bones and reliefs, just over the 1/4 in bit's radius
PIN_D = 12.7
END_PLAY = 1.0

# Block plates in their own (s, z) frame: s along the screw from the block centre, z from
# the screw plane. `stop`: what ends each pin channel inside the block, a wood wall
# (placed by `pin_stack` for the pin's length and end play) or the nut, the pin on its
# flat; `holes`: the clamp bolts (all four cut, two bolts fitted diagonally).
BLOCKS: dict[str, dict[str, Any]] = {
    "swivel": {"s": 36.0, "z": (-33.0, 28.0), "window": True,
               "stop": {"in": "wall", "out": "nut"}, "holes": (26.0, 18.0)},
    "thrust": {"s": 25.0, "z": (-36.0, 32.0), "window": False,
               "stop": {"in": "wall", "out": "wall"}, "holes": (16.35, 18.0)},
}
CLAMP_HOLE = 7.0

# The four pins: (block, side, length in, outer stop z, what stops it, bearing plate).
PINS: dict[str, tuple[str, str, float, float, str]] = {
    "swivel-in": ("swivel", "in", 1.0, Z["bell"][1], "lower bell face (solid at N)"),
    "swivel-out": ("swivel", "out", 1.0, Z["outer_bell"][0] + POCKET,
                   "7 mm blind pocket in the outer bell plate"),
    "thrust-in": ("thrust", "in", 2.5, Z["frame"][1],
                  "frame face (solid at A), through the four mount bores"),
    "thrust-out": ("thrust", "out", 1.25, Z["plate"][0],
                   "drive plate face (solid at A), through the cap bore"),
}

DIMS: dict[str, Any] = dict(th.LEAN_DIMS,
            slot=7.0,                 # 1/4-20 shank 6.35; the square nut keeps 2 mm shoulders
            slot_end=88.5,            # clear the square end of a full 2 in thumb screw
            nut=(11.8, 7.0),          # 7/16 in square nut (11.13 x 6.43 max) pocket (v, z)
            nut_z=103.0,              # pocket's inner face: the bearing face stays at z 110
            tower_shift=22.0,         # plain tower outboard of T12L's z -164..-152
            tower_window=((58.0, 528.0), (58.0, 538.0), 13.5),
            post_x=(-30.0, 80.0), post_top=559.0,
            head_pocket=(26.2, 3.0),  # elevator head up to 25.61 mm OD x 2.49 mm
            base_hole=7.5)
SEAT_SCREW = {"head_w": 21.1, "head_h": 13.21, "washer_od": 25.4, "length": 50.8}
FINGER_PRELOAD = {"seat": 400.0, "base": 400.0}   # N: thumb screw / wing nut by hand

ASSUMPTIONS = [
    *th.ASSUMPTIONS,
    "Block plates mate on the screw-trunnion plane: nut and pins straddle it, so each "
    "plate carries half of every load and the clamp bolts carry none (no glue).",
    "Pin bearing on the channel side walls is a dowel's embedment in the ply edges (40 / "
    "26.7 MPa); a blind pocket counts its depth only.",
    "Swivel end beam: the nut's end wall spans between the pins, bending at the rod "
    "channel on the two 5 mm floors alone (the deep-beam arching is not counted).",
    "Lever rule for the pins between their bearing plates; on the thrust side the inner "
    "pin's reaction is taken anywhere in the 48 mm mount stack, the worse for each check.",
    "Steel dowels checked at 250 MPa. Distribute end moments to equal peak bore stress.",
    "Long journals assume equal rotational restraint. Bond continuity is essential.",
    "Finger preload: 400 N from a thumb screw, 400 N from a wing nut (about 0.5 N m, "
    "K 0.2). Require at least half the elevator head footprint to bear on the recess.",
]


@dataclass
class Pocket:
    poly: Any                    # shapely region in the part's frame (may run past the edge)
    depth: float
    face: str                    # which face it is cut from
    label: str


@dataclass
class OnetoolVariant(th.Variant):
    arm: str = "onetool"
    pockets: dict = field(default_factory=dict)     # profile key -> [Pocket]


def finish(poly):
    """`fork_thin.finish_corners` for a 1/4 in bit throughout: the outline's inside
    corners at the bit's radius too (T12L's r4.8, for Upstate's main cutter, would close
    the 7 mm open T-slots)."""
    saved = dict(th.ROUTER)
    th.ROUTER["outer_r"] = R_BONE
    try:
        return th.finish_corners(poly)
    finally:
        th.ROUTER.clear()
        th.ROUTER.update(saved)


# ---- drive blocks ------------------------------------------------------------------------

def pin_stack(name):
    """A pin's z span (lo, hi), where its block channel must stop and its engagements."""
    block, side, inches, stop_z, _ = PINS[name]
    length = inches * 25.4
    play = 0.45 if name == "thrust-out" else END_PLAY
    b = BLOCKS[block]
    edge = SCREW + (b["z"][0] if side == "in" else b["z"][1])
    if side == "in":
        lo, hi = stop_z, stop_z + length
        engage = hi - edge
        stop = SCREW - (hi + END_PLAY)
    else:
        lo, hi = stop_z - length, stop_z
        engage = edge - lo
        stop = (lo - play) - SCREW
    return {"lo": lo, "hi": hi, "length": length, "engage": engage, "stop": stop}


def _channel(stop, edge, sign, bones=True):
    """A pin channel from `stop` (|z|) out past the block edge, dog-boned at the stop
    (none where it opens into the nut window)."""
    w = CHANNEL["pin"]
    a, b = sorted((sign * stop, sign * (abs(edge) + 3)))
    d = R_BONE / math.sqrt(2)
    ends = [Point(sx * (w / 2 - d), sign * (stop + d)).buffer(R_BONE)
            for sx in (-1, 1)] if bones else []
    return unary_union([box(-w / 2, a, w / 2, b), *ends])


def block_plate(kind):
    """(through-cut profile, [Pocket]) of one block plate in its (s, z) frame."""
    b = BLOCKS[kind]
    s, (z0, z1) = b["s"], b["z"]
    blank = box(-s, z0, s, z1)
    through: list[Any] = [f.disc((sx * b["holes"][0], sz * b["holes"][1]), CLAMP_HOLE / 2)
               for sx in (-1, 1) for sz in (-1, 1)]
    nut_flat = NUT["af"] / 2
    if b["window"]:
        through.append(th.dog_rect(0.0, 0.0, *WINDOW, r=R_BONE))
    pockets = [Pocket(box(-s - 3, -CHANNEL["rod"] / 2, s + 3, CHANNEL["rod"] / 2), POCKET,
                      "mating", "rod channel")]
    for side, edge, sign in (("in", z0, -1), ("out", z1, 1)):
        into = b["stop"][side] == "nut"  # into the nut window: the pin stops on the flat
        stop = nut_flat - 1.0 if into else pin_stack(f"{kind}-{side}")["stop"]
        pockets.append(Pocket(_channel(stop, edge, sign,
                                       bones=not into), POCKET, "mating",
                              f"trunnion pin channel, {side}"))
    poly = finish(f.orient_polygons(blank.difference(unary_union(through))))
    return poly, pockets


def block_envelope(kind):
    """The block in the lever's plane (s, y'): two plates, the clamp bolts' washers,
    head (6 mm) and nylon-insert nut and tail (16 mm), the thrust collars if any."""
    b = BLOCKS[kind]
    s = b["s"]
    hs = b["holes"][0]
    parts = [box(-s, -12, s, 12)]
    parts += [box(sx * hs - 9.5, -18.0, sx * hs + 9.5, 28.0) for sx in (-1, 1)]
    if kind == "thrust":                 # fender washer, nylon washer, jam pair each end
        for sx in (-1, 1):
            w0, w1 = sorted((sx * s, sx * (s + 4.5)))
            n0, n1 = sorted((sx * (s + 4.5), sx * (s + 27.0)))
            parts += [box(w0, -25.4, w1, 25.4), box(n0, -11.0, n1, 11.0)]
    return unary_union(parts)


def face_stack_sf():
    """T12L's stacking (plates across the screw) with the same channels: the pin presses
    its pocket floor, a ply face (5 MPa). Least jam SF over the four pins."""
    out = {}
    for name, (block, side, *_) in PINS.items():
        b = BLOCKS[block]
        half = -b["z"][0] if side == "in" else b["z"][1]
        reach = half - (NUT["af"] / 2 + 1.4 if block == "swivel" else 7.0 + 5.0)
        out[name] = round(5.0 / (pin_force(name, "jam") / (PIN_D * reach)), 2)
    return out


def shares():
    """Lever-rule shares of the screw force on each pin (worst placement each)."""
    sw_in = (Z["outer_bell"][0] + POCKET / 2 - SCREW) / (
        Z["outer_bell"][0] + POCKET / 2 - sum(Z["cheek"]) / 2)
    cap = sum(Z["cap"]) / 2
    lo, hi = Z["mount"]
    th_in = max((cap - SCREW) / (cap - z) for z in (lo + 6, hi - 6))
    th_out = max((SCREW - z) / (cap - z) for z in (lo + 6, hi - 6))
    return {"swivel-in": sw_in, "swivel-out": 1 - sw_in, "thrust-in": th_in,
            "thrust-out": th_out}


def pin_fit(name):
    """Does the pin fit as drawn? Its span, the plates it passes, what stops each end."""
    block, side, _, stop_z, _ = PINS[name]
    st = pin_stack(name)
    b = BLOCKS[block]
    rod_wall = st["stop"] - CHANNEL["rod"] / 2 - R_BONE * (1 - 1 / math.sqrt(2))
    on_nut = b["stop"][side] == "nut"
    lever = {"swivel-in": Z["cheek"], "swivel-out": (Z["outer_bell"][0], stop_z),
             "thrust-in": Z["mount"], "thrust-out": Z["cap"]}[name]
    held = lever[1] - lever[0] if side == "in" else stop_z - lever[0]
    return {"length_mm": st["length"], "engage_block_mm": round(st["engage"], 2),
            "engage_lever_mm": round(held, 2),
            "end_play_mm": round(st["stop"] + END_PLAY - NUT["af"] / 2 if on_nut
                                 else (0.45 if name == "thrust-out" else END_PLAY), 2),
            "inner_stop": "nut flat" if on_nut else
            f"wood wall at {st['stop']:.1f} mm ({rod_wall:.1f} mm to the rod channel)",
            "wall_ok": on_nut or rod_wall >= th.ROUTER["min_wall"] - 1e-6}


def pin_force(name, case):
    return shares()[name] * th.F_CASE[case]


# ---- other parts -------------------------------------------------------------------------

def tenoned(poly, v, z_end=131.0, d=DIMS):
    """`fork_thin.tenoned` with a 7 mm screw slot and a dog-boned square-nut pocket."""
    hh, ln = d["tenon_h"] / 2, d["tenon_len"]
    add, cut = [], []
    for s in (-1, 1):
        a, b = sorted((s * z_end, s * (z_end + ln)))
        add.append(box(a, v - hh, b, v + hh))
        cut.extend(Point(s * (z_end - th.R_TOOL / math.sqrt(2)),
                         v + sv * (hh + th.R_TOOL / math.sqrt(2))).buffer(th.R_TOOL)
                   for sv in (-1, 1))
        cut.append(f.capsule((s * (d["slot_end"] + d["slot"] / 2), v),
                             (s * (z_end + ln + d["slot"]), v), d["slot"] / 2))
        nv, nz = d["nut"]
        cut.append(th.dog_rect(s * (d["nut_z"] + nz / 2), v, nz, nv, r=R_BONE))
    return th._one(unary_union([poly, *add]).difference(unary_union(cut)))


def tower(v):
    """`fork_thin.post_tower` grown right and up round a 27 mm window that passes a seat
    thumb screw and its washer at the neck station (the rib stands level)."""
    tw = cast(Polygon, th.extend_down(th.poly_of("Hinge tower"), v.frame_drop))
    x0, x1 = DIMS["post_x"]
    foot = th.LEAN_DIMS["post_foot"]
    bottom = tw.bounds[1]
    body = f.join(box(x0, bottom, x1, DIMS["post_top"]), f.disc(th.LIP_XY, 35),
                  Polygon([(x0, bottom), (foot, bottom), (foot, bottom + 30),
                           (x1, bottom + 190), (x0, bottom + 190)]), fillet=12)
    body = cast(Polygon, body.intersection(box(-1e4, bottom, 1e4, 1e4)))
    keep = [r for r in tw.interiors if Polygon(r).area < 3000]
    out = th.park_holes(Polygon(body.exterior, keep))
    a, b, r = DIMS["tower_window"]
    return f.orient_polygons(out.difference(f.capsule(a, b, r)))


def frame(v):
    """T12L's drive frame without the A bore: its face stops the inner thrust pin."""
    src = cast(Polygon, th.extend_down(th.poly_of("Bow frame"), v.frame_drop))
    lo, hi = th.LEAN_DIMS["frame_x"]
    poly = th._one(src.intersection(box(lo, -1e4, hi, 1e4)).buffer(3).buffer(-3))
    return th.park_holes(Polygon(poly.exterior, list(src.interiors)))


def runner(member, v):
    """Capture square necks in straight-sided slots with room for the bit at each end.
    The round recess locates the head. The two flats resist rotation."""
    z0, z1, zc = (-212, -106, -130) if member == "tower" else (120, 230, 151)
    rail = box(-172, z0, 492, z1).buffer(-24).buffer(24)
    at = ((-72.0, float(zc)), (440.0, float(zc)))
    for x, z in at:
        rail = rail.difference(f.capsule((x - 4, z), (x + 4, z), DIMS["base_hole"] / 2))
    zf = Z["tower"] if member == "tower" else Z["frame"]
    slots = [th.dog_rect((x0 + x1) / 2, sum(zf) / 2, x1 - x0 + 0.5, zf[1] - zf[0] + 0.5)
             for x0, x1 in th.LEAN_DIMS["frame_tabs"][member]]
    dia, depth = DIMS["head_pocket"]
    pockets = [Pocket(f.disc(c, dia / 2), depth, "underside",
                      "1/4-20 elevator head, bolt dropped from below") for c in at]
    return rail.difference(unary_union(slots)), pockets


def bell():
    """The lower bell: window closed, solid at N (no head pocket)."""
    b = th.poly_of("Lower bell")
    return Polygon(b.exterior, [r for r in b.interiors if Polygon(r).area < 1000])


def outer_bell():
    """The outer bell plate: O2 bore; N a blind pocket (the outer pin)."""
    cheek = th.poly_of("Nut cheek")
    arm = f.join(Polygon(cheek.exterior), f.capsule((0, 0), (25, -159), 27),
                 f.disc((0, 0), 35), fillet=18)
    poly = f.holes(arm, (0, 0))
    pocket = Pocket(f.disc(tuple(th.mech()["N_loc"]), CHANNEL["pin"] / 2), POCKET,
                    "toward the swivel", "outer swivel pin, blind")
    return poly, [pocket]


def drive_plate():
    """`fork_thin.drive_plate` solid at A: its face stops the outer thrust pin."""
    g = th.mech()
    (ox, oy), (ax, ay) = g["O2"], g["A"]
    hull = unary_union([f.disc((ox, oy), 34), f.disc((ax, ay), 35),
                        box(ax - 16, ay, ax + 16, ay + 49)]).convex_hull
    return f.holes(hull.buffer(-8).buffer(8), (ox, oy))


# ---- the variant -------------------------------------------------------------------------

def variant() -> OnetoolVariant:
    """The One tool list as a `fork_thin.Variant` named T12L (so `fork_thin.checks` takes
    its lean paths), with the pockets beside the through-cut profiles."""
    plies = dict(th.BASE_PLIES, frame=1, tower=1, outer_bell=1, swivel=2, thrust_case=2,
                 plate=1, cleat=0, land=0, key=0, lip_bearing=0, blade=1, ear=0, sole=0,
                 haunch=0, rear_v=2, heel=1, bridge=1, mount=4, cap=1, xk=3)
    v = OnetoolVariant("T12L", 12.0, plies,
                       {"bell": (228.0, 328.0),
                        "swivel": (sum(Z["cheek"]) / 2, Z["outer_bell"][0] + POCKET / 2),
                        "frame": (sum(Z["frame"]) / 2, sum(Z["plate"]) / 2),
                        "mount_top": Z["mount"][1]},
                       (48.0, 30.0), 12.0, 6.0, True)
    v.dims = dict(DIMS)
    cheek = cast(Polygon, f.join(th.poly_of("Nut cheek"), box(5, -110, 45, -78),
                                 fillet=4))
    ob, ob_pockets = outer_bell()
    ra, ra_p = runner("tower", v)
    rb, rb_p = runner("frame", v)
    v.shapes = {"rib": th.lean_rib(), "frame": frame(v), "tower": tower(v),
                "bell": bell(), "bell_outer": ob,
                "cheek": f.holes(Polygon(cheek.exterior), (25, -159)),
                "Idle runner": ra, "Drive runner": rb}
    rib, crank = layout.bands()
    v.shapes["rib"] = f.orient_polygons(v.shapes["rib"].union(Polygon(rib.exterior).difference(
        unary_union([Polygon(r) for r in v.shapes["rib"].interiors]))))
    v.shapes["bell"] = f.orient_polygons(v.shapes["bell"].union(crank))
    v.ply2 = {m: th.second_ply(m, v.shapes[m]) for m in ("frame", "tower")}
    v.profiles = profiles(v)
    v.pockets = {"runner-a": ra_p, "runner-b": rb_p, "bell-outer": ob_pockets}
    for kind in BLOCKS:
        v.pockets[f"{kind}-plate"] = block_plate(kind)[1]
    v.profiles.extend(layout.shield())
    layout.joints(v)
    layout.index_holes(v)
    layout.wheel(v)
    v.extra, v.steps = hardware()
    return v


def profiles(v):
    p, q = v.plies, []

    def add(key, part, poly, qty, note=""):
        if qty:
            q.append(th.Profile(key, part, finish(f.orient_polygons(poly)), qty, note))

    add("runner-a", "Plain-side runner, tab slots 22 mm out, elevator head pockets underneath",
        v.shapes["Idle runner"], 1)
    add("runner-b", "Drive-side runner, tab slots, elevator head pockets underneath",
        v.shapes["Drive runner"], 1)
    add("bridge", "Base bridge (landing and stretcher alike)", th.lean_bridge(), 2)
    add("receiver-pad", "Receiver pad glued on the landing bridge (keeps its height)",
        f.disc((0.0, 0.0), 78), 1)
    add("rib-b", "Tray rib, drive side (tenon mortises, X bore)", v.shapes["rib"], 1)
    k = tuple(th.mech()["K_loc"])
    add("rib-a", "Tray rib, plain side (no X bore)",
        Polygon(v.shapes["rib"].exterior, [r for r in v.shapes["rib"].interiors
                                           if Polygon(r).distance(Point(k)) > 1]), 1)
    front, rear, heel = th.lean_stations()
    rear_v = th.deepen(th.poly_of("Rear V"), v.rear_deepen)
    add("saddle-rear-a", "Rear saddle (V), tenon ply, 7 mm T-slots",
        tenoned(rear_v, rear[-1][1]), 1)
    add("saddle-rear-b", "Rear saddle (V), plain ply (lip side)", rear_v, p["rear_v"] - 1)
    add("heel-rest", "Heel rest, tenons, 7 mm T-slots, 28 mm webbing slots",
        tenoned(th.heel_rest(), heel[-1][1]), p["heel"])
    blade = th.poly_of("Neck blade")
    top = blade.bounds[3]
    ears = [box(z0, top - 1, z1, top + th.UPSTATE_MIN[0] + 0.5 - (top - blade.bounds[1]))
            for z0, z1 in ((-131, -89), (89, 131))]
    add("saddle-neck", "Neck blade, tenons, 7 mm T-slots, end ears",
        tenoned(f.join(blade, *ears), front[-1][1]), 1)
    add("saddle-neck-b", "Neck blade second ply (plain)", blade, p["blade"] - 1)
    for key, part, member in (("frame-b", "Drive-side frame, solid at A", "frame"),
                              ("frame-a", "Plain-side tower, screw window", "tower")):
        add(key, part + ", tabs into the runner", th.frame_tabs(v.shapes[member], member), 1)
        if not v.ply2[member].is_empty:
            add(key + "-dbl", part.split(",")[0] + ", partial doubler", v.ply2[member], 1)
    add("link", "X-K link", th.xk_link(*v.xk), p["xk"])
    add("bell", "Lower bell (inner plate), window closed, solid at N",
        v.shapes["bell"], 1)
    add("bell-outer", "Outer bell plate, blind N pin pocket",
        v.shapes["bell_outer"], 1)
    add("cheek", "Nut cheek with bridge land (N pin bore)", v.shapes["cheek"], 1)
    add("swivel-plate", "Swivel nut block plate (pair, mirror-identical): nut window, "
        "rod and pin channels", block_plate("swivel")[0], 2)
    add("thrust-plate", "Thrust case plate (pair, mirror-identical): rod and pin channels",
        block_plate("thrust")[0], 2)
    add("thrust-mount", "Thrust mount and cap, one closed-bore profile (4 mounts + cap)",
        th.mount_layer(True), p["mount"] + p["cap"])
    add("thrust-bridge", "Thrust bridge (mount top z 254 to the cap z 326)",
        box(0, 0, th.LEAN_DIMS["tab"], Z["cap"][0] - Z["mount"][1]), 1)
    add("drive-plate", "Outer drive plate on the thrust cap (O2 bearing), solid at A",
        drive_plate(), p["plate"])
    add("wheel-small", "Handwheel hub, 90 mm", f.holes(f.disc((0, 0), 45.0), (0, 0)), 1)
    add("wheel-large", "Handwheel 92 mm", th.poly_of("Handwheel", 1)
        if th.poly_of("Handwheel", 0).bounds[2] < 40 else th.poly_of("Handwheel", 0), 1)
    return q


def hardware():
    """What the drive, seats and base take (see hardware.csv for prices)."""
    pins = {}
    for name, (_, _, inches, _, stop) in PINS.items():
        pins.setdefault(inches, []).append(f"{name} ({stop})")
    extra = [(f"1/2 in x {k:g} in steel dowel pin x{len(w)}: " + "; ".join(w), 0.0)
             for k, w in sorted(pins.items())]
    extra += [
        ("1/4-20 x 1-1/2 in hex bolt x4: four block clamps (washers, nylon-insert nut) and "
         "four elevator bolts (head in the runner's pocket, washer and wing nut above)", 0.0),
        ("Two 1/2-13 hex nuts in the swivel window (as T12L)", 0.0),
        ("Six 1/4-20 x 2 in thumb screws, six 7/16 in square nuts, six 1 in OD fender "
         "washers at the seats", 0.0),
        ("Five 1/2-13 Grade 8 bolts, nylon locks and stock spacers. See hardware.csv", 0.0),
        ("Plain lip and park bolts both 4-1/2 in long, spacer in the 31 mm rib-tower gap", 0.0),
    ]
    steps = ["+ clamp each block pair round its nuts with two bolts (no glue-up)",
             "+ drop the four pins in as the bell and thrust sandwiches close",
             "- laminate the swivel and thrust case (two glue-ups)",
             "- drill the trunnion holes into block edges",
             "- tee nuts: bolt heads drop into cut pockets",
             "+ glue three full bearing laminations, one lip ring, the fork bridge and guard"]
    return extra, steps


# ---- checks ------------------------------------------------------------------------------

DROP = {("Fork tie", ""), ("Outer bell plate", "N stub bore"), ("Swivel nut", ""),
        ("Thrust case", ""),
        ("Thrust cap", ""), ("Thrust mount", ""), ("Thrust bridge", "")}


def _nut_bearing_area():
    """The nut's bearing circle on the window's end walls of both plates, less the rod
    channel (a square over the mating plane): (area mm2, centroid |z| of one half)."""
    face = f.disc((0, 0), NUT["af"] / 2).intersection(box(-WINDOW[1] / 2, -12,
                                                          WINDOW[1] / 2, 12))
    rod = CHANNEL["rod"] / 2
    face = face.difference(box(-rod, -POCKET, rod, POCKET))
    half = face.intersection(box(0, -20, 20, 20))
    return face.area, half.centroid.x


def _collar_area():
    """A 1/2 x 2 in fender washer on a thrust plate pair's end face (24 mm of ply edge)."""
    ring = f.disc((0, 0), 25.4).difference(f.disc((0, 0), 6.75))
    rod = CHANNEL["rod"] / 2
    return ring.intersection(box(-30, -12, 30, 12)).difference(
        box(-rod, -POCKET, rod, POCKET)).area


def onetool_checks(v):
    """The block, pin, seat-nut and base checks (`fork_thin.checks` keeps the rest)."""
    out = []
    g = th.mech()

    def add(part, check, case, demand, kind):
        out.append(th.Check(part, check, case, float(demand), th.ALLOW[case][kind]))

    nut_area, nut_z = _nut_bearing_area()
    sh = shares()
    for case, F in th.F_CASE.items():
        # Pins: in the block channels (side walls, ply edges), in the lever plates.
        for name in PINS:
            st = pin_stack(name)
            rf = pin_force(name, case)
            part = "Swivel nut" if name.startswith("swivel") else "Thrust case"
            add(part, f"{name} pin on the channel walls ({st['engage']:.1f} mm)", case,
                rf / (PIN_D * st["engage"]), "bear")
            plate_len = {"swivel-in": 12.0, "swivel-out": POCKET, "thrust-in": 12.0,
                         "thrust-out": 12.0}[name]
            gap = {"swivel-in": SCREW + BLOCKS["swivel"]["z"][0] - Z["cheek"][1],
                   "swivel-out": Z["outer_bell"][0] - SCREW - BLOCKS["swivel"]["z"][1],
                   "thrust-in": SCREW + BLOCKS["thrust"]["z"][0] - Z["mount"][1],
                   "thrust-out": Z["cap"][0] - SCREW - BLOCKS["thrust"]["z"][1]}[name]
            # Both seats resist the free couple F*span. Use a linear bearing pressure
            # across each seat, and apportion the couple to equal peak edge stress.
            # The direct check above discounts all but one ply of the mount.
            t = v.th("mount") if name == "thrust-in" else plate_len
            b = st["engage"]
            span = (t + b) / 2 + gap
            pressure = rf * (6 * span + t + b) / (PIN_D * (t**2 + b**2))
            add(part, f"{name} edge bearing with couple", case, pressure, "bear")
            moment = max((pressure * PIN_D * w**2 - rf * w) / 6 for w in (t, b))
            out.append(th.Check("Trunnion pins", f"{name} peak end bending (MPa)",
                                case, moment / (math.pi * PIN_D**3 / 32), 250.0))
        f_in, f_out = pin_force("thrust-in", case), pin_force("thrust-out", case)
        add("Thrust mount", "inner pin bearing, the top mount plate alone", case,
            f_in / (PIN_D * v.t), "bear")
        add("Thrust cap", "outer pin bearing in the cap bore", case,
            f_out / (PIN_D * v.th("cap")), "bear")
        span = Z["cap"][0] - Z["mount"][1]
        add("Thrust bridge", f"carries the cap's share, {span:g} mm, "
            f"{th.LEAN_DIMS['tab']:g} mm deep", case,
            f_out * span / 2 / (v.t * th.LEAN_DIMS["tab"]**2 / 6), "bend")
        lever = sum(th.LEAN_DIMS["bridge_y"]) / 2 - g["A"][1] - 35
        add("Thrust cap", f"neck bending, the cap's share through the bridge ({lever:.0f} "
            "mm)", case, f_out * lever / (v.t * th.LEAN_DIMS["tab_neck"]**2 / 6), "bend")
        add("Thrust case", "fender washer on the plate pair's end face (ply edges)", case,
            F / _collar_area(), "bend")
        out.append(th.Check("Thrust bridge", "normal stress on end bonds (MPa)", case,
                            f_out * span / 2 / (v.t * th.LEAN_DIMS["tab"]**2 / 6), 5.0))
        # Swivel: the nuts on the window's end walls, the end beam, its shear.
        add("Swivel nut", f"nuts on the window end walls ({nut_area:.0f} mm2 of edge)",
            case, F / nut_area, "bear")
        sw = BLOCKS["swivel"]
        depth = sw["s"] - WINDOW[0] / 2
        moment = 0.0
        for name in ("swivel-in", "swivel-out"):
            st = pin_stack(name)
            b = sw["z"][0] if name.endswith("in") else sw["z"][1]
            inner = st["stop"] + END_PLAY if name.endswith("in") else NUT["af"] / 2
            centre = (abs(b) + inner) / 2
            moment = max(moment, sh[name] * F * centre - F / 2 * nut_z)
        floors = 2 * (v.t - POCKET)
        add("Swivel nut", f"end wall bending at the rod channel ({floors:g} mm of floors, "
            f"{depth:.1f} deep)", case, 6 * moment / (floors * depth**2), "bend")
        add("Swivel nut", "end wall shear-out beside the window (two plates)", case,
            F / (2 * depth * 2 * v.t), "shear")
        # The outer swivel pin's blind pocket in the outer bell plate.
        n_loc = tuple(g["N_loc"])
        ob = v.shapes["bell_outer"]
        pocketed = f.holes(ob, n_loc, r=CHANNEL["pin"] / 2)
        st = th.statics(case)
        fN = th.to_local(st["fN"], g["tilt"])
        b_, s_, _ = th.bore(pocketed, n_loc, fN * sh["swivel-out"], POCKET, POCKET)
        add("Outer bell plate", "N pin in its 7 mm blind pocket, bearing", case,
            th._peak(b_), "bear")
        add("Outer bell plate", "N pin pocket shear-out (pocket depth only)", case,
            th._peak(s_), "shear")
        # Seats: the square nut on the T-slot's shoulders; the washer beside the mortise.
        d = v.dims
        shoulder = (min(d["nut"][0], 11.13) - d["slot"]) / 2
        if case == "jam":
            pre = FINGER_PRELOAD["seat"]
            add("Seat tenon", f"square nut on the 7 mm slot's shoulders ({shoulder:.2f} mm "
                "each, finger preload)", case, pre / (2 * shoulder * 11.13), "bear")
            r = SEAT_SCREW["washer_od"] / 2
            half = d["mortise_w"] / 2
            seg = r * r * math.acos(half / r) - half * math.sqrt(r * r - half * half)
            add("Seat tenon", "1 in washer on the rib beside the mortise (5 MPa face)",
                case, pre / (2 * seg) * th.ALLOW[case]["bend"] / 5, "bend")
            # B18.5 smallest head flat less a rectangle enclosing the slot.
            # Allow for the shallow cone by requiring 50% contact on the bench.
            w = DIMS["base_hole"]
            ring = math.pi * (0.938 * 25.4 / 2)**2 - w * (w + 8)
            pre = FINGER_PRELOAD["base"]
            out.append(th.Check("Runner", "elevator head on pocket floor, half contact (MPa)",
                                case, pre / (ring / 2), 5))
            out.append(th.Check("Base bridge", "wing washer beside open slot (MPa)",
                                case, pre / (math.pi * r**2 - 11 * 2 * r), 5))
    return out


def checks(v):
    """`fork_thin.checks` without the T12L drive-block lines, plus `onetool_checks`."""
    base = [c for c in th.checks(v)
            if not any(c.part == p and c.check.startswith(k) for p, k in DROP)]
    return (base + onetool_checks(v) + layout.bearing_checks(v) + layout.pin_checks()
            + layout.host_checks(v, base) + [layout.wheel_check()])


def min_sf(v, case="jam"):
    out: dict[str, float] = {}
    for c in checks(v):
        if c.case == case:
            out[c.part] = min(out.get(c.part, 99.0), c.sf)
    return out


# ---- clearances and fabrication rules ----------------------------------------------------

def rod_clearance(g):
    """End stop pairs fit the full uncut 24 inch screw. Check its overhang at both ends."""
    unit = (g["A"] - g["N"]) / np.linalg.norm(g["A"] - g["N"], axis=1)[:, None]
    ends = [g["A"] + dist * unit for dist in (-410, 199.6)]
    reach = np.linalg.norm(g["A"] - g["N"], axis=1)
    pair = 2 * NUT["t"]
    half = BLOCKS["swivel"]["s"]
    collar = BLOCKS["thrust"]["s"] + 27
    return {
        "far_stop_pair_to_rod_end": 410 - max(reach) - half - pair,
        "near_stop_pair_to_collar": min(reach) - half - pair - collar,
        "uncut_rod_to_table": min(min(end[:, 1]) for end in ends) - PIN_D / 2,
    }


def screw_points(v):
    """The seat screws' axes at the plain tower with the rib level (world x, y)."""
    front, _, _ = th.lean_stations()
    return [(th.LIP_XY[0] + u, th.LIP_XY[1] + vv) for u, vv in front]


def clearances(v):
    """Least gaps (mm) over the sweep for what changed."""
    g = th.mech()
    o2, a_pt, tilt = g["O2"], g["A"], g["tilt"]
    rod = np.degrees(np.arctan2(a_pt[1] - g["N"][:, 1], a_pt[0] - g["N"][:, 0]))
    sw, tc = block_envelope("swivel"), block_envelope("thrust")
    swivel = unary_union([translate(rotate(sw, a - t, origin=(0, 0)), *g["N_loc"])
                          for a, t in zip(rod, tilt, strict=True)])
    # Extend the swept stop-nut envelope beyond both ends of the rod.
    rod_env = box(-610, -11.1, 610, 11.1)
    stops = unary_union([translate(rotate(rod_env, a - t, origin=(0, 0)), *g["N_loc"])
                         for a, t in zip(rod, tilt, strict=True)])
    fork = layout.pad(box(-layout.PAD_W / 2, -layout.PAD_T / 2,
                          layout.PAD_W / 2, layout.PAD_T / 2))
    case = unary_union([translate(rotate(tc, a, origin=(0, 0)), *a_pt) for a in rod])
    y0, y1 = th.LEAN_DIMS["bridge_y"]
    half, dx = th.LEAN_DIMS["tab"] / 2, th.LEAN_DIMS["tab_dx"]
    bridge = box(a_pt[0] - half + dx, y0, a_pt[0] + half + dx, y1)
    mount = th.mount_layer(True)
    bells = unary_union([translate(rotate(v.shapes["bell"], t, origin=(0, 0)), *o2)
                         for t in tilt])
    r = 45.0
    hub = unary_union([translate(rotate(box(64, -r, 82, r), a, origin=(0, 0)), *a_pt)
                       for a in rod])
    karc = unary_union([Point(k).buffer(30.0) for k in g["K"]])
    na = np.linalg.norm(a_pt - g["N"], axis=1)
    along = float(na.min()) - BLOCKS["swivel"]["s"] - BLOCKS["thrust"]["s"] - 27.0
    a, b, rw = DIMS["tower_window"]
    window = f.capsule(a, b, rw)
    lim = min(window.exterior.distance(Point(p)) for p in screw_points(v)
              if window.contains(Point(p))) if screw_points(v) else 0.0
    inside = all(window.contains(Point(p)) for p in screw_points(v))
    return {k: round(float(x), 1) for k, x in {
        **rod_clearance(g),
        "swivel_to_fork_bridge": swivel.distance(fork),
        "screw_and_stops_to_fork_bridge": stops.distance(fork),
        "thrust_case_and_collars_to_thrust_bridge": case.distance(bridge),
        "swivel_to_thrust_collar_along_screw": along,
        "bell_to_thrust_mount": bells.distance(mount),
        "hub_wheel_to_thrust_mount": hub.distance(mount),
        "k_eye_to_drive_frame": karc.distance(v.shapes["frame"]),
        "seat_washer_in_tower_window": (lim - SEAT_SCREW["washer_od"] / 2) if inside
        else -1.0,
        "rib_to_plain_tower_gap": -Z["tower"][1] - (131.0 + v.th("rib")),
    }.items()}


def pocket_faults(poly, pockets, t=12.0):
    """Pocket rules: floor >= 5 mm, every pocket >= 6.5 mm wide, inside corners the bit's
    radius or more, and >= 5 mm from any through cut or edge it does not run into."""
    out = []
    holes = [Polygon(r) for r in poly.interiors]
    outer = Polygon(poly.exterior)
    for p in pockets:
        if t - p.depth < th.ROUTER["min_wall"] - 1e-6:
            out.append(f"{p.label}: floor {t - p.depth:.1f} mm")
        if p.poly.buffer(-th.ROUTER["min_slot"] / 2 + 0.05).is_empty:
            out.append(f"{p.label}: under {th.ROUTER['min_slot']} mm wide")
        r = th.ROUTER["bit_r"] - 0.05
        gone = p.poly.difference(p.poly.buffer(-r, quad_segs=16).buffer(r, quad_segs=16))
        gone = gone.intersection(poly.buffer(-0.5))     # corners the cutter leaves by
        if sum(g.area for g in getattr(gone, "geoms", [gone]) if g.area > 1.0) > 1.0:
            out.append(f"{p.label}: corner tighter than r{th.ROUTER['bit_r']}")
        cut = p.poly.intersection(outer)
        if cut.is_empty:
            out.append(f"{p.label}: off the part")
            continue
        for h in holes:
            gap = cut.distance(h)
            if 1e-6 < gap < th.ROUTER["min_wall"] - 0.05:
                out.append(f"{p.label}: {gap:.1f} mm from a through cut")
        edge = cut.distance(poly.exterior)
        if 1e-6 < edge < th.ROUTER["min_wall"] - 0.05:
            out.append(f"{p.label}: {edge:.1f} mm from the edge")
    for i, a in enumerate(pockets):
        for b in pockets[i + 1:]:
            gap = a.poly.intersection(poly).distance(b.poly.intersection(poly))
            if 1e-6 < gap < th.ROUTER["min_wall"] - 0.05:
                out.append(f"{a.label} / {b.label}: wall {gap:.1f} mm")
    return out


def fabrication_faults(v):
    """{profile key: faults} from the router rules and the pocket rules."""
    out = {}
    for p in v.profiles:
        faults = th.router_faults(p.poly) + pocket_faults(p.poly, v.pockets.get(p.key, []))
        if faults:
            out[p.key] = faults
    return out


# ---- output ------------------------------------------------------------------------------

def layer_name(p):
    face = "".join(c if c.isalnum() else "_" for c in p.face.upper()).strip("_")
    # Preserve the quarter-inch (6.35 mm) pocket instead of rounding it to 6.3.
    depth = str(float(p.depth))
    return f"POCKET_{depth}MM_{face}".replace(".", "_")


def dxf(poly, pockets, path):
    """One part in mm: through cuts on layer CUT, each pocket's outline (clipped to the
    part) on its own POCKET_<depth>MM_<face> layer, the same origin for both."""
    from ezdxf.filemanagement import new
    doc = new("R2010", units=4)
    space = doc.modelspace()
    x, y, *_ = poly.bounds
    doc.layers.add("CUT", color=7)
    for ring in (poly.exterior, *poly.interiors):
        space.add_lwpolyline([(a - x, b - y) for a, b in list(ring.coords)[:-1]],
                             close=True, dxfattribs={"layer": "CUT"})
    outer = Polygon(poly.exterior)
    for p in pockets:
        name = layer_name(p)
        if name not in doc.layers:
            doc.layers.add(name, color=1)
        region = p.poly.intersection(outer)
        for g in getattr(region, "geoms", [region]):
            if g.geom_type != "Polygon" or g.area < 1:
                continue
            for ring in (g.exterior, *g.interiors):
                space.add_lwpolyline([(a - x, b - y) for a, b in list(ring.coords)[:-1]],
                                     close=True, dxfattribs={"layer": name})
    doc.saveas(path)


def write(v, folder):
    """DXFs (as drawn, not turned), parts.csv, checks.json; returns the csv rows."""
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for p in v.profiles:
        path = folder / f"{p.key}.dxf"
        pockets = v.pockets.get(p.key, [])
        dxf(p.poly, pockets, path)
        w_, h_ = th.bbox_wh(p.poly)
        cut = sum(r.length for r in (p.poly.exterior, *p.poly.interiors))
        rows.append([path.name, p.part, p.qty, round(w_, 1), round(h_, 1),
                     round(p.poly.area / 100, 1), round(cut / 10, 1),
                     len(p.poly.interiors),
                     "; ".join(f"{q.label} {q.depth:g} mm ({q.face})" for q in pockets),
                     round(th.upstate_piece(th.rot_min(p.poly)), 2)])
    with (folder / "parts.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["file", "part", "qty", "bbox_w_mm", "bbox_h_mm", "area_cm2",
                    "cut_length_cm", "holes", "pockets", "upstate_law_usd_each"])
        w.writerows(rows)
    (folder / "checks.json").write_text(json.dumps(
        [c.__dict__ | {"sf": round(c.sf, 3)} for c in checks(v)], indent=1))
    layout.previews(v, folder)
    return rows


def report(v):
    sf = min_sf(v, "jam")
    return {"pieces": sum(p.qty for p in v.profiles), "profiles": len(v.profiles),
            "pocketed_profiles": sorted(v.pockets),
            "min_jam_sf": round(min(sf.values()), 2),
            "weakest": sorted((round(x, 2), k) for k, x in sf.items())[:6],
            "pins": {k: {kk: round(x, 2) for kk, x in pin_stack(k).items()} | pin_fit(k)
                     for k in PINS},
            "shares": {k: round(x, 3) for k, x in shares().items()},
            "face_stack_sf_rejected": face_stack_sf(),
            "clearances_mm": clearances(v),
            "fabrication_faults": fabrication_faults(v),
            "upstate_law_usd": th.upstate_usd(v),
            "upstate_tool_law_usd": th.upstate_usd(v, "tools"),
            "hardware": v.extra, "steps": v.steps, "assumptions": ASSUMPTIONS}


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    v = variant()
    write(v, a.out)
    rep = report(v)
    (a.out / "onetool.json").write_text(json.dumps(rep, indent=1, default=float))
    print(json.dumps({k: rep[k] for k in ("pieces", "profiles", "min_jam_sf", "weakest",
                                          "clearances_mm", "fabrication_faults",
                                          "upstate_law_usd")}, indent=1, default=float))


if __name__ == "__main__":
    main()
